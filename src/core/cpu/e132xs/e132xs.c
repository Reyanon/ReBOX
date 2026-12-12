/*  Hyperstone E1 CPU core, ported to C from MAME 0.289 src/devices/cpu/e132xs: e132xs.cpp, e132xsop.hxx, e1defs.h
    (BSD-3-Clause, copyright-holders: Pierpaolo Prazzoli). See e132xs.h for what is covered.
    The opcode handlers keep MAME's order of operations (immediates read before check_delay_pc, the register
    wrapping, the flag formulas and the cycle counts, quirks included). MAME's templates (register banks, immediate
    sizes, conditions) are inline functions called with constants from the dispatch switch.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "e132xs.h"
#include "../../cheat_cpu.h"

#ifdef E132XS_PCPROF
#include <stdio.h>
#endif
#include <stdlib.h>
#include <string.h>
#if defined(__arm__) && !defined(E132XS_PCPROF)
#include "../../rbx_prof.h"
#endif
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
#include <arm_neon.h>
#endif

#define FI static inline __attribute__((always_inline))
#define UNLIKELY(x) __builtin_expect(!!(x), 0)

enum {
	PC_REGISTER = 0, SR_REGISTER = 1, FER_REGISTER = 2, SP_REGISTER = 18, UB_REGISTER = 19, BCR_REGISTER = 20,
	TPR_REGISTER = 21, TCR_REGISTER = 22, TR_REGISTER = 23, WCR_REGISTER = 24, ISR_REGISTER = 25, FCR_REGISTER = 26,
	MCR_REGISTER = 27
};

enum {
	TRAPNO_IO2 = 48, TRAPNO_IO1 = 49, TRAPNO_INT4 = 50, TRAPNO_INT3 = 51, TRAPNO_INT2 = 52, TRAPNO_INT1 = 53,
	TRAPNO_IO3 = 54, TRAPNO_TIMER = 55, TRAPNO_TRACE_EXCEPTION = 57, TRAPNO_RANGE_ERROR = 60,
	TRAPNO_POINTER_ERROR = 60, TRAPNO_PRIVILEGE_ERROR = 60, TRAPNO_FRAME_ERROR = 60, TRAPNO_RESET = 62
};

// extended DSP instructions
#define EHMAC    0x02a
#define EHMACD   0x02e
#define EHCMULD  0x046
#define EHCMACD  0x04e
#define EHCSUMD  0x086
#define EHCFFTD  0x096
#define EMUL_N   0x100
#define EMUL     0x102
#define EMULU    0x104
#define EMULS    0x106
#define EMAC     0x10a
#define EMACD    0x10e
#define EMSUB    0x11a
#define EMSUBD   0x11e
#define EHCFFTSD 0x296

#define C_MASK   0x00000001u
#define Z_MASK   0x00000002u
#define N_MASK   0x00000004u
#define V_MASK   0x00000008u
#define M_MASK   0x00000010u
#define H_MASK   0x00000020u
#define I_MASK   0x00000080u
#define L_MASK   0x00008000u
#define T_MASK   0x00010000u
#define P_MASK   0x00020000u
#define S_MASK   0x00040000u
#define ILC_MASK 0x00180000u
#define S_SHIFT  18
#define ILC_SHIFT 19

#define OP  (c->op)
#define PC  (c->g[0])
#define SR  (c->g[1])
#define SP  (c->g[18])
#define UB  (c->g[19])
#define TPR (c->g[21])
#define TCR (c->g[22])
#define ISR (c->g[25])
#define FCR (c->g[26])

#define GET_C   (SR & C_MASK)
#define GET_V   ((SR & V_MASK) >> 3)
#define GET_L   ((SR & L_MASK) >> 15)
#define GET_T   ((SR & T_MASK) >> 16)
#define GET_P   ((SR & P_MASK) >> 17)
#define GET_S   ((SR & S_MASK) >> 18)
#define GET_FL  (((((SR >> 21) & 0xf) - 1) & 0xf) + 1)   // (FL 0 means 16: MAME fl_lut)
#define GET_FP  (SR >> 25)
#define SET_M(v)   (SR = (SR & ~M_MASK) | ((uint32_t)(v) << 4))
#define SET_L(v)   (SR = (SR & ~L_MASK) | ((uint32_t)(v) << 15))
#define SET_T(v)   (SR = (SR & ~T_MASK) | ((uint32_t)(v) << 16))
#define SET_P(v)   (SR = (SR & ~P_MASK) | ((uint32_t)(v) << 17))
#define SET_S(v)   (SR = (SR & ~S_MASK) | ((uint32_t)(v) << 18))
#define SET_ILC(v) (SR = (SR & 0xffe7ffffu) | (uint32_t)(v))
#define SET_FL(v)  (SR = (SR & ~0x01e00000u) | ((uint32_t)(v) << 21))
#define SET_FP(v)  (SR = (SR & ~0xfe000000u) | ((uint32_t)(v) << 25))
#define SET_LOW_SR(v) (SR = (SR & 0xffff0000u) | ((v) & 0x0000ffffu))

#define DST_CODE   ((OP & 0xf0) >> 4)
#define SRC_CODE   (OP & 0x0f)
#define N_VALUE    (((OP & 0x100) >> 4) | (OP & 0x0f))
#define HI_N_VALUE (0x10 | (OP & 0x0f))
#define LO_N_VALUE (OP & 0x0f)
#define N_OP_MASK  (OP & 0x10f)
#define SIGN_TO_N(v)   (((uint32_t)(v) & 0x80000000u) >> 29)
#define SIGN64_TO_N(v) ((uint32_t)(((uint64_t)(v) & 0x8000000000000000ull) >> 61))

#define REGS(gl) ((gl) ? c->g : c->l)
#define CC1 (c->cc1)
#define CC2 (c->cc2)
#define ICOUNT (c->icount)

static const uint32_t s_trap_entries[8] = { 0x00000000, 0x40000000, 0x80000000, 0xc0000000, 0, 0, 0, 0xffffff00 };
static const int32_t s_immediate_values[16] = {
	16, 0, 0, 0, 32, 64, 128, (int32_t)0x80000000, -8, -7, -6, -5, -4, -3, -2, -1
};
#define WRITE_ONLY_REGMASK ((1u << BCR_REGISTER) | (1u << TPR_REGISTER) | (1u << FCR_REGISTER) | (1u << MCR_REGISTER))

static inline int32_t sext7(uint32_t v) { return (int32_t)(v << 25) >> 25; }

// ---------------------------------------------------------------- memory

static inline uint8_t rd8(e132xs_t *c, uint32_t a)
{
	const e132xs_page *p = &c->rd[a >> E132XS_PAGE_SHIFT];
	if (p->base)
		return p->base[(a & p->mask) ^ 3];
	return c->read8 ? c->read8(c->user, a) : 0;
}
static inline uint16_t rd16(e132xs_t *c, uint32_t a)
{
	a &= ~1u;
	const e132xs_page *p = &c->rd[a >> E132XS_PAGE_SHIFT];
	if (p->base)
		return *(const uint16_t *)(p->base + ((a & p->mask) ^ 2));
	return c->read16 ? c->read16(c->user, a) : 0;
}
static inline uint32_t rd32(e132xs_t *c, uint32_t a)
{
	a &= ~3u;
	const e132xs_page *p = &c->rd[a >> E132XS_PAGE_SHIFT];
	if (p->base)
		return *(const uint32_t *)(p->base + (a & p->mask));
	return c->read32 ? c->read32(c->user, a) : 0;
}
// a write in page a's counted (the JIT's blocks there tested again before they run)
#define PGW(c, a) do { if ((c)->pgw) (c)->pgw[(uint32_t)(a) >> E132XS_PAGE_SHIFT]++; } while (0)
// a single write: its 4 KB line's count (the stack and the data near the code no longer test the code's blocks)
#define LGW(c, a) do { if ((c)->lgw) (c)->lgw[E132XS_LINE(a)]++; } while (0)
static inline void wr8(e132xs_t *c, uint32_t a, uint8_t v)
{
	LGW(c, a);
	const e132xs_page *p = &c->wr[a >> E132XS_PAGE_SHIFT];
	if (p->base)
		p->base[(a & p->mask) ^ 3] = v;
	else if (c->write8)
		c->write8(c->user, a, v);
}
// a page of e132xs_map_skip15 (wq): the 16-bit halves with bit 15 clear stored, the others dropped
static inline void wq16(const e132xs_page *q, uint32_t a, uint16_t v)
{
	if (!(v & 0x8000))
		*(uint16_t *)(q->base + ((a & q->mask) ^ 2)) = v;
}
static inline void wr16(e132xs_t *c, uint32_t a, uint16_t v)
{
	a &= ~1u;
	LGW(c, a);
	const e132xs_page *p = &c->wr[a >> E132XS_PAGE_SHIFT];
	if (p->base)
		*(uint16_t *)(p->base + ((a & p->mask) ^ 2)) = v;
	else if (c->wq && c->wq[a >> E132XS_PAGE_SHIFT].base)
		wq16(&c->wq[a >> E132XS_PAGE_SHIFT], a, v);
	else if (c->write16)
		c->write16(c->user, a, v);
}
static inline void wr32(e132xs_t *c, uint32_t a, uint32_t v)
{
	a &= ~3u;
	LGW(c, a);
	const e132xs_page *p = &c->wr[a >> E132XS_PAGE_SHIFT];
	if (p->base)
		*(uint32_t *)(p->base + (a & p->mask)) = v;
	else if (c->wq && c->wq[a >> E132XS_PAGE_SHIFT].base) {
		const e132xs_page *q = &c->wq[a >> E132XS_PAGE_SHIFT];
		wq16(q, a, (uint16_t)(v >> 16));
		wq16(q, a + 2, (uint16_t)v);
	} else if (c->write32)
		c->write32(c->user, a, v);
}

uint8_t e132xs_read8(e132xs_t *c, uint32_t a) { return rd8(c, a); }
uint16_t e132xs_read16(e132xs_t *c, uint32_t a) { return rd16(c, a); }
uint32_t e132xs_read32(e132xs_t *c, uint32_t a) { return rd32(c, a); }
void e132xs_write8(e132xs_t *c, uint32_t a, uint8_t v) { wr8(c, a, v); }
void e132xs_write16(e132xs_t *c, uint32_t a, uint16_t v) { wr16(c, a, v); }
void e132xs_write32(e132xs_t *c, uint32_t a, uint32_t v) { wr32(c, a, v); }

static uint16_t fetch_slow(e132xs_t *c, uint32_t a)
{
	const uint32_t page = a >> E132XS_PAGE_SHIFT;
	const e132xs_page *p = &c->rd[page];
	if (p->base) {
		c->fetch_page = page;
		c->fetch_base = p->base;
		c->fetch_mask = p->mask & ~1u;
		return *(const uint16_t *)(c->fetch_base + ((a & c->fetch_mask) ^ 2));
	}
	return c->read16 ? c->read16(c->user, a & ~1u) : 0;
}
// MAME m_pr16 (the opcode cache)
static inline uint16_t pr16(e132xs_t *c, uint32_t a)
{
	if ((a >> E132XS_PAGE_SHIFT) != c->fetch_page)
		return fetch_slow(c, a);
	return *(const uint16_t *)(c->fetch_base + ((a & c->fetch_mask) ^ 2));
}

#define READ_B(a)      rd8(c, (a))
#define READ_HW(a)     rd16(c, (a))
#define READ_W(a)      rd32(c, (a))
#define WRITE_B(a, v)  wr8(c, (a), (v))
#define WRITE_HW(a, v) wr16(c, (a), (v))
#define WRITE_W(a, v)  wr32(c, (a), (v))

static uint32_t io_read(e132xs_t *c, uint32_t addr)
{
	if (c->type != E132XS_E1 && ((addr >> 27) & 1))
		return 0;   // (the E1-X internal I/O space has no readable registers)
	return c->io_read ? c->io_read(c->user, (addr >> 13) & (c->bus16 ? 0x1ffu : 0x1fffu)) : 0;
}
static void io_write(e132xs_t *c, uint32_t addr, uint32_t data)
{
	if (c->type != E132XS_E1 && ((addr >> 27) & 1)) {
		const uint32_t off = (addr >> 13) & 0x1fff;
		if (off >= 0x1c00 && off <= 0x1dff)
			c->powerdown = 1;   // hyperstone_x_device::power_down_w (sleep_w is not emulated)
		return;
	}
	if (c->io_write)
		c->io_write(c->user, (addr >> 13) & (c->bus16 ? 0x1ffu : 0x1fffu), data);
}
#define IO_READ_W(a)     io_read(c, (a))
#define IO_WRITE_W(a, v) io_write(c, (a), (v))

void e132xs_map(e132xs_t *c, uint32_t start, uint32_t end, void *mem, uint32_t size, int readable, int writable)
{
	if (c->pgw)   // (the pages' memory changes: the JIT's blocks there tested again)
		for (uint32_t pg = start >> E132XS_PAGE_SHIFT; pg <= end >> E132XS_PAGE_SHIFT; pg++)
			c->pgw[pg]++;
	const uint32_t psize = 1u << E132XS_PAGE_SHIFT;
	for (uint64_t a = start & ~(uint64_t)(psize - 1); a <= end; a += psize) {
		const uint32_t page = (uint32_t)(a >> E132XS_PAGE_SHIFT);
		e132xs_page e = { NULL, 0 };
		if (mem) {
			if (size >= psize) {
				const uint32_t off = (uint32_t)(a - start) & (size - 1);
				e.base = (uint8_t *)mem + off;
				e.mask = psize - 1;
			} else {
				e.base = (uint8_t *)mem;
				e.mask = size - 1;
			}
		}
		if (readable || !mem) {
			c->rd[page] = e;
			if (c->rdj)
				c->rdj[page] = e;
		}
		if (writable || !mem)
			c->wr[page] = e;
		if (c->wq && (writable || !mem))
			c->wq[page].base = NULL;
	}
	c->fetch_page = ~0u;
}

int e132xs_map_jitread(e132xs_t *c, uint32_t start, uint32_t end, void *mem, uint32_t size, const uint32_t *pcs, int npcs)
{
	if (npcs < 0 || c->jr_npc + npcs > 8)
		return -1;   // (a speedup pc not kept: the JIT would read past its handler)
	if (!c->rdj) {
		if (!(c->rdj = (e132xs_page *)malloc(E132XS_PAGES * sizeof(e132xs_page))))
			return -1;
		memcpy(c->rdj, c->rd, E132XS_PAGES * sizeof(e132xs_page));
	}
	if (c->pgw)
		for (uint32_t pg = start >> E132XS_PAGE_SHIFT; pg <= end >> E132XS_PAGE_SHIFT; pg++)
			c->pgw[pg]++;
	const uint32_t psize = 1u << E132XS_PAGE_SHIFT;
	for (uint64_t a = start & ~(uint64_t)(psize - 1); a <= end; a += psize) {
		e132xs_page e = { (uint8_t *)mem, size - 1 };
		if (size >= psize) {
			e.base = (uint8_t *)mem + ((uint32_t)(a - start) & (size - 1));
			e.mask = psize - 1;
		}
		c->rdj[a >> E132XS_PAGE_SHIFT] = e;
	}
	for (int i = 0; i < npcs; i++)
		c->jr_pc[c->jr_npc++] = pcs[i];
	return 0;
}

int e132xs_map_skip15(e132xs_t *c, uint32_t start, uint32_t end, void *mem, uint32_t size)
{
	if (c->pgw)   // (the pages' memory changes: the JIT's blocks there tested again)
		for (uint32_t pg = start >> E132XS_PAGE_SHIFT; pg <= end >> E132XS_PAGE_SHIFT; pg++)
			c->pgw[pg]++;
	if (!c->wq && !(c->wq = (e132xs_page *)calloc(E132XS_PAGES, sizeof(e132xs_page))))
		return -1;
	const uint32_t psize = 1u << E132XS_PAGE_SHIFT;
	for (uint64_t a = start & ~(uint64_t)(psize - 1); a <= end; a += psize) {
		const uint32_t page = (uint32_t)(a >> E132XS_PAGE_SHIFT);
		e132xs_page e = { (uint8_t *)mem, size - 1 };
		if (size >= psize) {
			e.base = (uint8_t *)mem + ((uint32_t)(a - start) & (size - 1));
			e.mask = psize - 1;
		}
		c->wr[page].base = NULL;
		c->wr[page].mask = 0;
		c->wq[page] = e;
	}
	return 0;
}

void e132xs_swap32(void *p, uint32_t size)
{
	uint8_t *b = (uint8_t *)p;
	for (uint32_t i = 0; i + 3 < size; i += 4) {
		const uint8_t t0 = b[i], t1 = b[i + 1];
		b[i] = b[i + 3];
		b[i + 1] = b[i + 2];
		b[i + 2] = t1;
		b[i + 3] = t0;
	}
}

// ---------------------------------------------------------------- time and the on-chip timer

static inline int64_t now(const e132xs_t *c) { return c->running ? c->seg_end - c->icount : c->clock; }
int64_t e132xs_total_cycles(const e132xs_t *c) { return now(c); }

// floor(x / tr_clocks_per_tick) (2..257) without a division when x fits 32 bits (the ARM has none)
static uint32_t tr_div(const e132xs_t *c, uint64_t x)
{
	const uint32_t d = c->tr_clocks_per_tick;
	if (x >> 32)
		return (uint32_t)(x / d);
	const uint32_t xx = (uint32_t)x;
	uint32_t q = (uint32_t)(((uint64_t)xx * (0xffffffffu / d)) >> 32);
	uint32_t r = xx - q * d;
	while (r >= d) {
		q++;
		r -= d;
	}
	return q;
}

// (the base moved forward by whole ticks when far behind: the results are the same, the division stays 32-bit)
static void tr_rebase(e132xs_t *c, int64_t t)
{
	const uint64_t clocks = (uint64_t)(t - c->tr_base_cycles) >> c->clck_scale;
	if (clocks >= 0x80000000u) {
		const uint64_t q = clocks / c->tr_clocks_per_tick;
		c->tr_base_value += (uint32_t)q;
		c->tr_base_cycles += (int64_t)((q * c->tr_clocks_per_tick) << c->clck_scale);
	}
}

static void compute_tr(e132xs_t *c)
{
	const int64_t t = now(c);
	tr_rebase(c, t);
	const uint64_t clocks_since_base = (uint64_t)(t - c->tr_base_cycles) >> c->clck_scale;
	c->tr_result = c->tr_base_value + tr_div(c, clocks_since_base);
}

static void update_timer_prescale(e132xs_t *c)
{
	TPR &= ~0x80000000u;
	c->clck_scale = (TPR >> 26) & c->clock_scale_mask;
	c->cc1 = 1u << c->clck_scale;
	c->cc2 = 2u << c->clck_scale;
	c->cc3 = 3u << c->clck_scale;
	c->cc4 = 4u << c->clck_scale;
	c->cc6 = 6u << c->clck_scale;
	c->cc36 = 36u << c->clck_scale;
	c->tr_clocks_per_tick = ((TPR >> 16) & 0xff) + 2;
	c->tr_base_value = c->tr_result;
	c->tr_base_cycles = now(c);
}

// MAME m_timer->adjust: a cycle stamp; a running segment ends at it
static void timer_set(e132xs_t *c, int64_t at, uint32_t param)
{
	c->timer_at = at;
	c->timer_param = param;
	if (c->running && at < c->seg_end) {
		const int64_t t = now(c);
		if (at < t)
			at = t;
		c->icount -= (int32_t)(c->seg_end - at);
		c->seg_end = at;
	}
}

static void adjust_timer_interrupt(e132xs_t *c)
{
	const int64_t t = now(c);
	tr_rebase(c, t);
	const uint64_t cycles_since_base = (uint64_t)(t - c->tr_base_cycles);
	const uint64_t clocks_since_base = cycles_since_base >> c->clck_scale;
	uint64_t cycles_until_next_clock = cycles_since_base - (clocks_since_base << c->clck_scale);
	if (cycles_until_next_clock == 0)
		cycles_until_next_clock = (uint64_t)1 << c->clck_scale;

	if (TPR & 0x80000000u) {
		// special case: if we have a change pending, set a timer to fire then
		const uint64_t q = tr_div(c, clocks_since_base);
		const uint64_t clocks_until_int = c->tr_clocks_per_tick - (clocks_since_base - q * c->tr_clocks_per_tick);
		const uint64_t cycles_until_int = (clocks_until_int << c->clck_scale) + cycles_until_next_clock;
		timer_set(c, t + (int64_t)cycles_until_int + 1, 1);
	} else if (!(FCR & 0x00800000u)) {
		// else if the timer interrupt is enabled, configure it to fire at the appropriate time
		const uint32_t curtr = c->tr_base_value + tr_div(c, clocks_since_base);
		const uint32_t delta = TCR - curtr;
		if (delta > 0x80000000u) {
			if (!c->timer_int_pending)
				timer_set(c, t, 0);
		} else {
			const uint64_t clocks_until_int = (uint64_t)delta * c->tr_clocks_per_tick;
			const uint64_t cycles_until_int = (clocks_until_int << c->clck_scale) + cycles_until_next_clock;
			timer_set(c, t + (int64_t)cycles_until_int, 0);
		}
	} else {
		// otherwise, disable the timer
		timer_set(c, E132XS_NEVER, 0);
	}
}

// MAME timer_callback
static void timer_fire(e132xs_t *c)
{
	const uint32_t update = c->timer_param;
	c->timer_at = E132XS_NEVER;
	c->timer_param = 0;
	if (update)
		update_timer_prescale(c);
	compute_tr(c);
	if (!((c->tr_result - TCR) & 0x80000000u)) {
		c->timer_int_pending = 1;
		if (!((FCR >> 23) & 1))
			c->powerdown = 0;
	} else {
		adjust_timer_interrupt(c);
	}
}

// ---------------------------------------------------------------- control registers

static void update_memory_control(e132xs_t *c)
{
	const uint32_t val = c->g[MCR_REGISTER];
	// bits 14..12 EntryTableMap
	c->trap_entry = s_trap_entries[(val & 0x7000) >> 12];
	if (c->type == E132XS_E1XS)
		return;   // (hyperstone_xs_device: no power down request bit; the SDRAM handlers are not emulated)
	const uint32_t power_down_req = (val >> 22) & 1;
	if (!power_down_req && c->power_down_req)
		c->powerdown = 1;
	c->power_down_req = power_down_req;
}

static uint32_t get_trap_addr(e132xs_t *c, uint32_t trapno)
{
	uint32_t addr;
	if (c->trap_entry == 0xffffff00)   // @ MEM3
		addr = trapno * 4;
	else
		addr = (63 - trapno) * 4;
	return addr | c->trap_entry;
}

static uint32_t get_emu_code_addr(e132xs_t *c, uint32_t num)
{
	if (c->trap_entry == 0xffffff00)
		return (c->trap_entry - 0x100) | ((num & 0xf) << 4);
	return c->trap_entry | (0x10c | ((0xcf - num) << 4));
}

static void execute_exception(e132xs_t *c, uint32_t trapno);

static uint32_t get_global_register(e132xs_t *c, uint32_t code)
{
	if (code == TR_REGISTER) {
		// it is common to poll this in a loop
		if ((uint32_t)c->icount > c->tr_clocks_per_tick / 2)   // (MAME's signed / unsigned compare kept)
			c->icount -= (int32_t)(c->tr_clocks_per_tick / 2);
		if (c->tr_hook) {
			const int32_t k = c->tr_hook(c);
			if (k > 0 && k < c->icount)
				c->icount -= k;
		}
		compute_tr(c);
		return c->tr_result;
	}
	return c->g[code & 0x1f];
}

static void set_global_register(e132xs_t *c, uint32_t code, uint32_t val)
{
	code &= 0x1f;
	switch (code) {
	case PC_REGISTER:
		PC = val & 0xfffffffeu;
		return;
	case SR_REGISTER: {
		const int privilege_error = !GET_S && !GET_L && (val & L_MASK);
		SET_LOW_SR(val);   // only a RET instruction can change the full content of SR
		SR &= ~0x40u;      // reserved bit 6 always zero
		if (privilege_error)
			execute_exception(c, TRAPNO_PRIVILEGE_ERROR);
		return;
	}
	case SP_REGISTER:
	case UB_REGISTER:
		c->g[code] = val & ~3u;
		return;
	case BCR_REGISTER:
		c->g[code] = val;   // (update_bus_control: timing only logged)
		return;
	case TPR_REGISTER:
		c->g[code] = val;
		if (!(val & 0x80000000u)) {   // change immediately
			compute_tr(c);
			update_timer_prescale(c);
		}
		adjust_timer_interrupt(c);
		return;
	case TCR_REGISTER:
		if (c->g[code] != val) {
			c->g[code] = val;
			adjust_timer_interrupt(c);
		}
		return;
	case TR_REGISTER:
		c->g[code] = val;
		c->tr_base_value = val;
		c->tr_base_cycles = now(c);
		adjust_timer_interrupt(c);
		return;
	case ISR_REGISTER:
		return;
	case FCR_REGISTER:
		if ((c->g[code] ^ val) & 0x00800000u)
			adjust_timer_interrupt(c);
		c->g[code] = val;
		return;
	case MCR_REGISTER:
		c->g[code] = val;
		update_memory_control(c);
		return;
	default:   // 2-17, WCR, 28-31
		c->g[code] = val;
		return;
	}
}

// ---------------------------------------------------------------- decoding helpers

FI void check_delay_pc(e132xs_t *c)
{
	// if PC is used in a delay instruction, the delayed PC should be used
	if (!c->delay_slot) {
		c->delay_slot_taken = 0;
	} else {
		const uint32_t t = PC;
		PC = c->delay_pc;
		c->delay_pc = t;
		c->delay_slot = 0;
		c->delay_slot_taken = 1;
	}
}

static void ignore_immediate_s(e132xs_t *c)
{
	static const uint32_t lengths[16] = {
		1 << ILC_SHIFT, 3 << ILC_SHIFT, 2 << ILC_SHIFT, 2 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT,
		1 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT, 1 << ILC_SHIFT,
		1 << ILC_SHIFT, 1 << ILC_SHIFT };
	static const uint32_t offsets[16] = { 0, 4, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 };
	const uint32_t nybble = OP & 0x0f;
	c->instruction_length = (int32_t)lengths[nybble];
	PC += offsets[nybble];
}

FI uint32_t decode_immediate_s(e132xs_t *c)
{
	const uint32_t nybble = OP & 0x0f;
	switch (nybble) {
	case 0:
		return 16;
	case 1: {
		c->instruction_length = 3 << ILC_SHIFT;
		const uint32_t extra_u = ((uint32_t)pr16(c, PC) << 16) | pr16(c, PC + 2);
		PC += 4;
		return extra_u;
	}
	case 2: {
		c->instruction_length = 2 << ILC_SHIFT;
		const uint32_t extra_u = pr16(c, PC);
		PC += 2;
		return extra_u;
	}
	case 3: {
		c->instruction_length = 2 << ILC_SHIFT;
		const uint32_t extra_u = 0xffff0000u | pr16(c, PC);
		PC += 2;
		return extra_u;
	}
	default:
		return (uint32_t)s_immediate_values[nybble];
	}
}

FI uint32_t decode_const(e132xs_t *c)
{
	const uint16_t imm_1 = pr16(c, PC);
	PC += 2;
	if (imm_1 & 0x8000) {
		const uint16_t imm_2 = pr16(c, PC);
		PC += 2;
		c->instruction_length = 3 << ILC_SHIFT;
		uint32_t imm = imm_2;
		imm |= ((uint32_t)(imm_1 & 0x3fff) << 16);
		if (imm_1 & 0x4000)
			imm |= 0xc0000000u;
		return imm;
	} else {
		c->instruction_length = 2 << ILC_SHIFT;
		uint32_t imm = imm_1 & 0x3fff;
		if (imm_1 & 0x4000)
			imm |= 0xffffc000u;
		return imm;
	}
}

FI int32_t decode_pcrel(e132xs_t *c)
{
	if (OP & 0x80) {
		const uint16_t next = pr16(c, PC);
		PC += 2;
		c->instruction_length = 2 << ILC_SHIFT;
		uint32_t offset = (OP & 0x7f) << 16;
		offset |= (next & 0xfffe);
		if (next & 1)
			offset |= 0xff800000u;
		return (int32_t)offset;
	} else {
		uint32_t offset = OP & 0x7e;
		if (OP & 1)
			offset |= 0xffffff80u;
		return (int32_t)offset;
	}
}

FI void ignore_pcrel(e132xs_t *c)
{
	if (OP & 0x80) {
		PC += 2;
		c->instruction_length = 2 << ILC_SHIFT;
	}
}

static uint32_t imm_length(uint32_t op)
{
	switch (op & 0x0f) {
	case 1: return 3;
	case 2: case 3: return 2;
	default: return 1;
	}
}

static int32_t get_instruction_length(e132xs_t *c, uint32_t op)
{
	switch (op >> 8) {
	case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17:
	case 0x18: case 0x19: case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x1f:
	case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97:
	case 0x98: case 0x99: case 0x9a: case 0x9b: case 0x9c: case 0x9d: case 0x9e: case 0x9f:
	case 0xee: case 0xef:
		c->instruction_length = ((pr16(c, PC + 2) & 0x8000) ? 3 : 2) << ILC_SHIFT;
		break;
	case 0x61: case 0x63: case 0x65: case 0x67: case 0x69: case 0x6b: case 0x6d: case 0x6f:
	case 0x71: case 0x73: case 0x75: case 0x77: case 0x79: case 0x7b: case 0x7d: case 0x7f:
		c->instruction_length = (int32_t)(imm_length(op) << ILC_SHIFT);
		break;
	case 0xb0: case 0xb1: case 0xb2: case 0xb3: case 0xb4: case 0xb5: case 0xb6: case 0xb7:
	case 0xb8: case 0xb9: case 0xba: case 0xbb: case 0xbc:
		c->instruction_length = ((op & 0x80) ? 2 : 1) << ILC_SHIFT;
		break;
	case 0xce:
		c->instruction_length = 2 << ILC_SHIFT;
		break;
	default:
		c->instruction_length = 1 << ILC_SHIFT;
		break;
	}
	c->instruction_length_valid = 1;
	return c->instruction_length;
}

// ---------------------------------------------------------------- traps, exceptions, interrupts

static void execute_trap(e132xs_t *c, uint32_t trapno)
{
	const uint32_t addr = get_trap_addr(c, trapno);
	const uint32_t reg = GET_FP + GET_FL;
	SET_ILC(c->instruction_length);
	const uint32_t oldSR = SR;
	SET_FL(6);
	SET_FP(reg);
	c->l[(0 + reg) & 0x3f] = (PC & ~1u) | GET_S;
	c->l[(1 + reg) & 0x3f] = oldSR;
	SR &= ~(M_MASK | T_MASK);
	SR |= (L_MASK | S_MASK);
	PC = addr;
	ICOUNT -= (int32_t)CC2;
}

static void execute_int(e132xs_t *c, uint32_t addr)
{
	const uint32_t reg = GET_FP + GET_FL;
	const uint32_t oldSR = SR;
	SET_FL(2);
	SET_FP(reg);
	c->l[(0 + reg) & 0x3f] = (PC & ~1u) | GET_S;
	c->l[(1 + reg) & 0x3f] = oldSR;
	SR &= ~(M_MASK | T_MASK);
	SR |= (L_MASK | S_MASK | I_MASK);
	PC = addr;
	ICOUNT -= (int32_t)CC2;
}

static void execute_exception(e132xs_t *c, uint32_t trapno)
{
	const uint32_t addr = get_trap_addr(c, trapno);
	const uint32_t reg = GET_FP + GET_FL;
	if (!c->delay_slot_taken)
		SET_ILC(c->instruction_length);
	else
		PC = c->delay_pc - ((uint32_t)c->instruction_length >> ILC_SHIFT);
	// RET does not automatically set P
	if (((OP & 0xfef0) != 0x0400) || !(OP & 0x010e))
		SET_P(1);
	const uint32_t oldSR = SR;
	SET_FL(2);
	SET_FP(reg);
	c->l[(0 + reg) & 0x3f] = (PC & ~1u) | GET_S;
	c->l[(1 + reg) & 0x3f] = oldSR;
	SR &= ~(M_MASK | T_MASK);
	SR |= (L_MASK | S_MASK);
	PC = addr;
	ICOUNT -= (int32_t)CC2;
}

// ---- the Hyperstone C library's double add / subtract / multiply trap routines (FADDD, FSUBD, FMULD) in C ----
// (fort2b: 600 a frame when many missiles fly, a third of such a frame. Done as the routine does it: the registers it
// leaves (its frame's 16 locals, the result through its LDW.S / STW.S of the caller's Ld), FER, the delay state, the
// cycles and its RET; its words found by their sum at the trap vector's target (looked at again each frame). An Inf /
// NaN operand, a 0 / denormal destination or a denormal source to a multiply, a destination under 2^-54 of the source
// in a sum, a denormal result, a
// rounding mode other than nearest, an under / overflow, an inexact trap, the result's register in the routine's
// frame, a FRAME spill or a RET fill, FDIVD and the others: the routine, as before. Only with no interrupt pending and
// the cycles in the run segment (nothing can come between, as for the JIT's blocks). E1_NOSWFAST=1: not.
// E1_SWVERIFY=1 in the e1prof build: the two compared at each RET)
typedef struct {
	uint32_t L[16];     // the routine's frame (at entry L0 the caller's Ld's stack address, L1:L2 Ls, L3 PC, L4 SR)
	uint32_t fer, dpc;  // FER, delay_pc
	uint32_t st[2], si[2];   // the result's words and their l[] places (Ld, Ldf)
	int nst;                 // (0: no STW.S, the destination as it was)
	unsigned n;         // cycles in cc1
} sw_t;
#define SW_SUM_ADD 0xd2a92035e0702830ull   // (b5e-d24 in fort2b: FSUBD's entry, FADDD's 10 bytes on)
#define SW_SUM_MUL 0x4f3af962c2a54bf7ull   // (e7c-f76)
static uint32_t s_sw_epoch = 1;            // (frames: the routines' words summed again in each one)
static struct { uint32_t at, epoch; int ok; } s_swv[3];
static int s_sw_off = -1;
#define SW_SHRD(h, l, k) do { const uint64_t v_ = ((uint64_t)(h) << 32 | (l)) >> (k); (h) = (uint32_t)(v_ >> 32); (l) = (uint32_t)v_; } while (0)
#define SW_SHLD(h, l, k) do { const uint64_t v_ = ((uint64_t)(h) << 32 | (l)) << (k); (h) = (uint32_t)(v_ >> 32); (l) = (uint32_t)v_; } while (0)
#define SW_SARD(h, l, k) do { const uint64_t v_ = (uint64_t)((int64_t)((uint64_t)(h) << 32 | (l)) >> (k)); (h) = (uint32_t)(v_ >> 32); (l) = (uint32_t)v_; } while (0)
#define SW_MULC(s, d) ((s) <= 0xffffu && (d) <= 0xffffu ? 4u : 6u)   // (MULU's cycles)
#define SWA(x) (A0 + ((x) - base))

static uint64_t sw_sum(e132xs_t *c, uint32_t a, uint32_t words)
{
	uint64_t h = 0xcbf29ce484222325ull;
	for (uint32_t i = 0; i < words; i++) {
		h ^= pr16(c, a + 2 * i);
		h *= 0x100000001b3ull;
	}
	return h;
}

// LDW.S L0, Ld, 4 / 0 (the caller's register: the stack address above SP); 0: below it
static int sw_lds(e132xs_t *c, sw_t *s)
{
	if (s->L[0] < SP || s->L[0] + 4 < SP)
		return 0;
	s->L[5] = c->l[(s->L[0] & 0xfc) >> 2];
	s->L[0] += 4;
	s->L[6] = c->l[(s->L[0] & 0xfc) >> 2];
	s->n += 6;
	return 1;
}
// STW.S L0, hi's, -4 / lo's (Ldf), STW.S L0, hi, 0 (Ld) and the RET
static void sw_sts(sw_t *s, uint32_t lo, uint32_t hi)
{
	s->si[1] = (s->L[0] & 0xfc) >> 2;
	s->st[1] = lo;
	s->L[0] -= 4;
	s->si[0] = (s->L[0] & 0xfc) >> 2;
	s->st[0] = hi;
	s->nst = 1;
	s->n += 3 + 3 + 2;
}

// FADDD at b68, FSUBD at b5e (A0: b5e's place)
static int sw_add(e132xs_t *c, sw_t *s, const uint32_t A0, const int sub)
{
	const uint32_t base = 0xb5e;
	uint32_t *const L = s->L;
	uint32_t cy, t;
	uint64_t v;
	s->n = 2;   // ADDI PC (the vector), FRAME L0, 0
	if (sub) {   // MOVI L15, 0x15; DBR b6e / XORI L1, 0x80000000
		L[15] = 0x15;
		L[1] ^= 0x80000000u;
		s->dpc = SWA(0xb68);
		s->n += 1 + 2 + 1;
	} else {     // MOVI L15, 0x11
		L[15] = 0x11;
		s->n += 1;
	}
	// b6e CMPBI L4, 0x8000; DBNE b7a / MOVD L13, L1; ANDNI SR, 0x8000 (L as the caller's); ANDNI FER, 0x1f00; MOVD L11, L3
	if (L[4] & L_MASK) {
		s->dpc = SWA(0xb76);
		s->n += 1 + 2 + 2;
	} else
		s->n += 1 + 1 + 2 + 1;
	L[13] = L[1];
	L[14] = L[2];
	s->fer &= ~0x1f00u;
	L[11] = L[3];
	L[12] = L[4];
	s->n += 1 + 2;
	if (!sw_lds(c, s))
		return 0;
	// b88 ADD L2, L2; ADDC L1, L1; SET L3, 10; MOV L9, L3; ADD L6, L6; ADDC L5, L5; SET L7, 10; ADD L9, L7 (signs)
	cy = L[2] >> 31;
	L[2] <<= 1;
	t = L[1];
	L[1] = t << 1 | cy;
	L[3] = t >> 31;
	L[9] = L[3];
	cy = L[6] >> 31;
	L[6] <<= 1;
	t = L[5];
	L[5] = t << 1 | cy;
	L[7] = t >> 31;
	L[9] += L[7];
	s->n += 8;
	// b98 CMPI L5, 0xffe00000; BNC da0; CMPI L1, 0xffe00000; BNC dd4 (an Inf / NaN)
	if (L[5] >= 0xffe00000u || L[1] >= 0xffe00000u)
		return 0;
	s->n += 4;
	// bac MOV L8, L5; SHRI L8, 21; BE bba / SHRDI L5, 1; SHLI L5, 11; ORI L5, 0x80000000; SHRI L5, 11
	L[8] = L[5] >> 21;
	if (!L[8])
		s->n += 2 + 2;
	else {
		SW_SHRD(L[5], L[6], 1);
		L[5] = (L[5] << 11 | 0x80000000u) >> 11;
		s->n += 2 + 1 + 2 + 3;
	}
	// bba CMPI L7, 0; DBE bc8 / MOV L4, L1; NOT L6; NOT L5; ADDI L6, 1; ADDC L5, SR (negative: negated)
	L[4] = L[1];
	if (!L[7]) {
		s->dpc = SWA(0xbc0);
		s->n += 1 + 2 + 1;
	} else {
		L[6] = ~L[6] + 1;
		L[5] = ~L[5] + (L[6] == 0);
		s->n += 1 + 1 + 1 + 4;
	}
	// bc8 SHRI L4, 21; BE bd4 / SHRDI L1, 1; SHLI L1, 11; ORI L1, 0x80000000; SHRI L1, 11
	L[4] >>= 21;
	if (!L[4])
		s->n += 1 + 2;
	else {
		SW_SHRD(L[1], L[2], 1);
		L[1] = (L[1] << 11 | 0x80000000u) >> 11;
		s->n += 1 + 1 + 2 + 3;
	}
	// bd4 CMPI L3, 0; DBE be2 / MOV L10, L8; NOT L2; NOT L1; ADDI L2, 1; ADDC L1, SR
	L[10] = L[8];
	if (!L[3]) {
		s->dpc = SWA(0xbda);
		s->n += 1 + 2 + 1;
	} else {
		L[2] = ~L[2] + 1;
		L[1] = ~L[1] + (L[2] == 0);
		s->n += 1 + 1 + 1 + 4;
	}
	// be2 SUB L10, L4; BN c2e
	L[10] -= L[4];
	if ((int32_t)L[10] < 0) {
		s->n += 1 + 2;
		// c2e NEG L10, L10; CMPI L10, 0x36; DBLE c4c / MOVD L7, SR (a gap over 54: the routine)
		L[10] = -L[10];
		if ((int32_t)L[10] > 0x36)
			return 0;
		s->dpc = SWA(0xc38);
		L[7] = L[8] = 0;
		s->n += 1 + 1 + 2 + 2;
		// c4c CMPI L10, 32; BN c5a / MOV L7, L6; MOV L6, L5; SETH L5, 6; ADDI L10, -32
		if ((int32_t)L[10] < 32)
			s->n += 1 + 2;
		else {
			L[7] = L[6];
			L[6] = L[5];
			L[5] = (int32_t)L[6] < 0 ? 0xffffffffu : 0;
			L[10] -= 32;
			s->n += 1 + 1 + 4;
		}
		// c5a SHRD L7, L10; SHL L7, L10; SHRD L6, L10; SHL L6, L10; SARD L5, L10; MOV L10, L4; MOVD L3, SR
		const uint32_t k = L[10] & 31;
		SW_SHRD(L[7], L[8], k);
		L[7] <<= k;
		SW_SHRD(L[6], L[7], k);
		L[6] <<= k;
		SW_SARD(L[5], L[6], k);
		L[10] = L[4];
		L[3] = L[4] = 0;
		s->n += 2 + 1 + 2 + 1 + 2 + 1 + 2;
	} else {
		// be6 DBE c28 / MOVD L3, SR; CMPI L10, 0x36; BLE c10 (a gap over 54: the routine)
		s->n += 1 + 1;
		L[3] = L[4] = 0;
		if (!L[10]) {
			s->dpc = SWA(0xbea);
			s->n += 2 + 2;
		} else {
			if ((int32_t)L[10] > 0x36) {
				// bf0 CMPBI SR, 0x6000; BNE d46 (rounding: the routine); MOVD L1, L1; BE c0e / ORI FER, 0x100; CMPBI SR,
				// 0x100; BNE 137a (an inexact trap: the routine); ANDNI FER, 0x1f00; ORI FER, 1; c0e RET PC, L11 (the
				// source too small to change the destination, which stays)
				if (SR & 0x6000u)
					return 0;
				s->n += 1 + 2 + 1 + 1 + 1 + 1 + 2;
				if (L[1] | L[2]) {
					if (SR & 0x100)
						return 0;
					s->fer = (s->fer & ~0x1f00u) | 1;
					s->n += 1 + 1 + 1 + 1 + 1 + 1;
				} else
					s->n += 2;
				s->n += 2;
				return 1;
			}
			s->n += 1 + 2 + 1 + 2;
			// c10 CMPI L10, 32; BN c1e / MOV L3, L2; MOV L2, L1; SETH L1, 6; ADDI L10, -32
			if ((int32_t)L[10] < 32)
				s->n += 1 + 2;
			else {
				L[3] = L[2];
				L[2] = L[1];
				L[1] = (int32_t)L[2] < 0 ? 0xffffffffu : 0;
				L[10] -= 32;
				s->n += 1 + 1 + 4;
			}
			// c1e SHRD L3, L10; SHL L3, L10; SHRD L2, L10; SHL L2, L10; SARD L1, L10
			const uint32_t k = L[10] & 31;
			SW_SHRD(L[3], L[4], k);
			L[3] <<= k;
			SW_SHRD(L[2], L[3], k);
			L[2] <<= k;
			SW_SARD(L[1], L[2], k);
			s->n += 2 + 1 + 2 + 1 + 2;
		}
		// c28 MOV L10, L8; DBR c68 / MOVD L7, SR
		L[10] = L[8];
		s->dpc = SWA(0xc2e);
		L[7] = L[8] = 0;
		s->n += 1 + 2 + 2;
	}
	// c68 ADD L8, L4; ADDC L7, L3; ADDC L6, L2; ADDC L5, L1 (Z: all 0); BE d0c
	v = (uint64_t)L[8] + L[4];
	L[8] = (uint32_t)v;
	int z = !L[8];
	v = (uint64_t)L[7] + L[3] + (v >> 32);
	L[7] = (uint32_t)v;
	z &= !L[7];
	v = (uint64_t)L[6] + L[2] + (v >> 32);
	L[6] = (uint32_t)v;
	z &= !L[6];
	v = (uint64_t)L[5] + L[1] + (v >> 32);
	L[5] = (uint32_t)v;
	z &= !L[5];
	s->n += 4;
	if (z) {
		// d0c SET L10, 3 (0); SHRI L9, 1; BNC d18 / MOV L9, SR; SHRI L9, 14; BC d1a; d18 SHRDI L9, 1; d1a STW.S L0, SR
		// (0), -4; STW.S L0, L10, 0; RET PC, L11
		L[10] = 0;
		cy = L[9] & 1;
		L[9] >>= 1;
		s->n += 2 + 1 + 1;
		if (cy) {   // (opposite signs: SR from bit 14 at the MOV: FP, FL 0, ILC 1 (BNC), S, P, L the caller's, FRM)
			s->n += 1;
			const uint32_t sr = (SR & (0xfe000000u | S_MASK | 0x6000u)) | (1u << ILC_SHIFT) | P_MASK | (L[12] & L_MASK);
			L[9] = sr >> 14;
			s->n += 1 + 1;
			if (sr & 0x2000u) {
				s->n += 2;
				sw_sts(s, 0, L[10]);
				return 1;
			}
			s->n += 1;
		} else
			s->n += 2;
		SW_SHRD(L[9], L[10], 1);
		s->n += 2;
		sw_sts(s, 0, L[10]);
		return 1;
	}
	s->n += 1;
	// c74 DBNN c88 / SET L9, 6; NOT L8 .. L5; ADDI L8, 1; ADDC L7, SR; ADDC L6, SR; ADDC L5, SR (negative: negated)
	if (!(L[5] >> 31)) {
		s->dpc = SWA(0xc78);
		L[9] = 0;
		s->n += 2 + 1;
	} else {
		L[9] = 1;
		L[8] = ~L[8] + 1;
		v = (uint64_t)(uint32_t)~L[7] + (L[8] == 0);
		L[7] = (uint32_t)v;
		v = (uint64_t)(uint32_t)~L[6] + (v >> 32);
		L[6] = (uint32_t)v;
		L[5] = ~L[5] + (uint32_t)(v >> 32);
		s->n += 1 + 1 + 8;
	}
	// c88 TESTLZ L4, L5; ADDI L4, -11; BE cac; DBN ca0 / SUB L10, L4; (left) SHLD L5, L4; SHR L6, L4; SHLD L6, L4;
	// SHR L7, L4; DBR c88 / SHLD L7, L4; ca0 (right) NEG L4, L4; SHRD L7, L4; SHL L7, L4; SHRD L6, L4; SHL L6, L4;
	// SHRD L5, L4
	for (int i = 0;; i++) {
		if (i == 8)
			return 0;
		L[4] = (L[5] ? (uint32_t)__builtin_clz(L[5]) : 32u) - 11;
		s->n += 2 + 1;
		if (!L[4]) {
			s->n += 2;
			break;
		}
		L[10] -= L[4];
		if ((int32_t)L[4] < 0) {
			L[4] = -L[4];
			const uint32_t k = L[4] & 31;
			SW_SHRD(L[7], L[8], k);
			L[7] <<= k;
			SW_SHRD(L[6], L[7], k);
			L[6] <<= k;
			SW_SHRD(L[5], L[6], k);
			s->dpc = SWA(0xc94);
			s->n += 1 + 2 + 1 + 1 + 2 + 1 + 2 + 1 + 2;
			break;
		}
		const uint32_t k = L[4] & 31;
		SW_SHLD(L[5], L[6], k);
		L[6] >>= k;
		SW_SHLD(L[6], L[7], k);
		L[7] >>= k;
		SW_SHLD(L[7], L[8], k);
		s->dpc = SWA(0xca0);
		s->n += 1 + 1 + 1 + 2 + 1 + 2 + 1 + 2 + 2;
	}
	// cac CMPI L10, 0; BLE 123a (a denormal: the routine); SHLDI L7, 0 (Z: the bits below); BE cba / ORI FER, 0x100;
	// CMPBI SR, 0x6000; BNE d24 (a rounding mode other than nearest: the routine)
	if ((int32_t)L[10] <= 0 || (SR & 0x6000u))
		return 0;
	if (L[7] | L[8]) {
		s->fer |= 0x100;
		s->n += 2 + 2 + 1 + 1;
	} else
		s->n += 2 + 2 + 2;
	s->n += 2;
	// cc0 ADD L8, L8; ADDC L7, L7; ADDI L6, 0 (C and (not Z or odd)); ADD L5, SR (to nearest, even)
	cy = L[8] >> 31;
	L[8] <<= 1;
	z = !L[8];
	t = L[7];
	L[7] = t << 1 | cy;
	cy = t >> 31;
	z &= !L[7];
	cy &= !z | (L[6] & 1);
	L[6] += cy;
	L[5] += cy && !L[6];
	s->n += 4;
	// cc8 CMPBI L5, 0x200000; DBE cd4 / MOVD L3, L11; ADDI L10, 1
	L[3] = L[11];
	L[4] = L[12];
	if (!(L[5] & 0x200000u)) {
		s->dpc = SWA(0xcd2);
		s->n += 1 + 2 + 2;
	} else {
		L[10]++;
		s->n += 1 + 1 + 2 + 1;
	}
	// cd4 CMPI L10, 0x7ff; BNN 139c (an overflow: the routine); SHLI L10, 20; BE 1250
	if ((int32_t)L[10] >= 0x7ff || !(L[10] << 20))
		return 0;
	L[10] <<= 20;
	s->n += 4;
	// ce2 ANDNI L5, 0xfff00000; OR L5, L10; SHLI L9, 31; CMPBI FER, 0x100; DBE d02 / OR L5, L9; CMPBI SR, 0x100; BNE
	// 1386 (an inexact trap: the routine); ANDNI FER, 0x1f00; ORI FER, 1
	L[9] <<= 31;
	L[5] = (L[5] & ~0xfff00000u) | L[10] | L[9];
	s->n += 3 + 1;
	if (!(s->fer & 0x100)) {
		s->dpc = SWA(0xcf4);
		s->n += 2 + 1;
	} else {
		if (SR & 0x100)
			return 0;
		s->fer = (s->fer & ~0x1f00u) | 1;
		s->n += 1 + 1 + 1 + 1 + 2;
	}
	// d02 STW.S L0, L6, -4; STW.S L0, L5, 0; RET PC, L11
	sw_sts(s, L[6], L[5]);
	return 1;
}

// FMULD at e7c
static int sw_mul(e132xs_t *c, sw_t *s, const uint32_t A0)
{
	const uint32_t base = 0xe7c;
	uint32_t *const L = s->L;
	uint32_t cy, t;
	uint64_t v;
	// ADDI PC (the vector), FRAME L0, 0; MOVI L15, 0x19; CMPBI L4, 0x8000; DBNE e8e / MOVD L13, L1; ANDNI SR, 0x8000
	L[15] = 0x19;
	if (L[4] & L_MASK) {
		s->dpc = SWA(0xe8a);
		s->n = 3 + 1 + 2 + 2;
	} else
		s->n = 3 + 1 + 1 + 2 + 1;
	L[13] = L[1];
	L[14] = L[2];
	if (!sw_lds(c, s))
		return 0;
	// e96 ADD L2, L2; ADDC L1, L1; SET L11, 10; ADD L6, L6; ADDC L5, L5; ADD L11, SR (the signs' sum)
	cy = L[2] >> 31;
	L[2] <<= 1;
	t = L[1];
	L[1] = t << 1 | cy;
	L[11] = t >> 31;
	cy = L[6] >> 31;
	L[6] <<= 1;
	t = L[5];
	L[5] = t << 1 | cy;
	L[11] += t >> 31;
	s->n += 6;
	// ea2 CMPI L5, 0xffe00000; BNC fb8; CMPI L1, 0xffe00000; BNC faa (an Inf / NaN); MOV L12, L5; SHRI L12, 21; BE e1e
	// (a 0 / denormal)
	L[12] = L[5] >> 21;
	if (L[5] >= 0xffe00000u || L[1] >= 0xffe00000u || !L[12])
		return 0;
	s->n += 4 + 3;
	// ebe SHLDI L5, 5; SHLI L5, 5; ORI L5, 0x80000000; SHRI L5, 5; MOV L10, L1; SHRI L10, 21; DBE e46 / ADD L12, L10
	// (a 0 / denormal)
	SW_SHLD(L[5], L[6], 5);
	L[5] = (L[5] << 5 | 0x80000000u) >> 5;
	L[10] = L[1] >> 21;
	if (!L[10]) {
		// (DBE e46 / ADD L12, L10 (0)) e46 TESTLZ L9, L1; CMPI L9, 32; BN e60 / MOV L1, L2; SET L2, 3; ADDI L12, -32;
		// TESTLZ L9, L1; CMPI L9, 5; BNC e60; e60 ADDI L9, -5; SHLD L1, L9; BE e6c; e6c MOVD L5, L1; SHLI L11, 31; OR L5,
		// L11; STW.S L0, L6, -4; STW.S L0, L5, 0; RET PC, L3 (a 0 source: a 0 of the signs' sign; a denormal: the routine)
		if (L[1] | L[2])
			return 0;
		s->dpc = SWA(0xed0);
		L[12] -= 32;
		L[9] = 27;
		L[11] <<= 31;
		L[5] = L[11];
		L[6] = 0;
		s->n += 2 + 3 + 2 + 2 + 1 + 2 + 1 + 1 + 1 + 1 + 1 + 2 + 1 + 2 + 1 + 2 + 2 + 2 + 1 + 1;
		sw_sts(s, 0, L[5]);
		return 1;
	}
	L[12] += L[10];
	s->n += 2 + 3 + 2 + 1 + 1;
	// ed0 SHLDI L1, 4; SHLI L1, 6; ORI L1, 0x80000000; SHRI L1, 6
	SW_SHLD(L[1], L[2], 4);
	L[1] = (L[1] << 6 | 0x80000000u) >> 6;
	s->n += 2 + 3;
	// ed8 MOV L9, L2; MULU L9, L6; MOV L7, L1; MULU L7, L6; ADD L9, L8; SET L8, 3; ADDC L8, L7; MOV L6, L2; MULU L6, L5;
	// ADD L9, L7; ADDC L8, L6; MULU L5, L1; SET L7, 3; ADD L8, L6; ADDC L7, L5 (the product's top 128 bits)
	s->n += 11 + SW_MULC(L[6], L[2]) + SW_MULC(L[6], L[1]) + SW_MULC(L[5], L[2]) + SW_MULC(L[1], L[5]);
	v = (uint64_t)L[6] * L[2];
	L[9] = (uint32_t)(v >> 32);
	L[10] = (uint32_t)v;
	v = (uint64_t)L[6] * L[1];
	L[7] = (uint32_t)(v >> 32);
	L[8] = (uint32_t)v;
	v = (uint64_t)L[9] + L[8];
	L[9] = (uint32_t)v;
	L[8] = L[7] + (uint32_t)(v >> 32);
	v = (uint64_t)L[5] * L[2];
	L[6] = (uint32_t)(v >> 32);
	L[7] = (uint32_t)v;
	v = (uint64_t)L[9] + L[7];
	L[9] = (uint32_t)v;
	L[8] += L[6] + (uint32_t)(v >> 32);
	v = (uint64_t)L[5] * L[1];
	L[5] = (uint32_t)(v >> 32);
	L[6] = (uint32_t)v;
	v = (uint64_t)L[8] + L[6];
	L[8] = (uint32_t)v;
	L[7] = L[5] + (uint32_t)(v >> 32);
	// ef6 TESTLZ L6, L7; ADDI L6, -11; BE f1c; BN f0e / (left) SUB L12, L6; SHLD L7, L6; SHR L8, L6; SHLD L8, L6;
	// SHR L9, L6; DBR f1c / SHLD L9, L6; f0e (right) NEG L6, L6; ADD L12, L6; SHRD L9, L6; SHL L9, L6; SHRD L8, L6;
	// SHL L8, L6; SHRD L7, L6
	L[6] = (L[7] ? (uint32_t)__builtin_clz(L[7]) : 32u) - 11;
	s->n += 2 + 1;
	if (!L[6])
		s->n += 2;
	else if ((int32_t)L[6] < 0) {
		L[6] = -L[6];
		L[12] += L[6];
		const uint32_t k = L[6] & 31;
		SW_SHRD(L[9], L[10], k);
		L[9] <<= k;
		SW_SHRD(L[8], L[9], k);
		L[8] <<= k;
		SW_SHRD(L[7], L[8], k);
		s->n += 1 + 2 + 1 + 1 + 2 + 1 + 2 + 1 + 2;
	} else {
		L[12] -= L[6];
		const uint32_t k = L[6] & 31;
		SW_SHLD(L[7], L[8], k);
		L[8] >>= k;
		SW_SHLD(L[8], L[9], k);
		L[9] >>= k;
		SW_SHLD(L[9], L[10], k);
		s->dpc = SWA(0xf0e);
		s->n += 1 + 1 + 1 + 2 + 1 + 2 + 1 + 2 + 2;
	}
	// f1c ADDI L12, -1022; BLE f76 (an underflow: the routine); SHLDI L9, 0 (Z: the bits below); BE f2a / ORI FER,
	// 0x100; CMPBI SR, 0x6000; BNE f90 (a rounding mode other than nearest: the routine)
	L[12] += 0xfffffc02u;
	if ((int32_t)L[12] <= 0 || (SR & 0x6000u))
		return 0;
	if (L[9] | L[10]) {
		s->fer |= 0x100;
		s->n += 2 + 2 + 1 + 1;
	} else
		s->n += 2 + 2 + 2;
	s->n += 2;
	// f30 ADD L10, L10; ADDC L9, L9; ADDI L8, 0 (C and (not Z or odd)); ADD L7, SR (to nearest, even)
	cy = L[10] >> 31;
	L[10] <<= 1;
	int z = !L[10];
	t = L[9];
	L[9] = t << 1 | cy;
	cy = t >> 31;
	z &= !L[9];
	cy &= !z | (L[8] & 1);
	L[8] += cy;
	L[7] += cy && !L[8];
	s->n += 4;
	// f38 CMPBI L7, 0x200000; BE f42 / ADDI L12, 1; CMPI L12, 0x7ff; BNN f80 (an overflow: the routine); SHLI L12, 20;
	// BE f88
	if (L[7] & 0x200000u) {
		L[12]++;
		s->n += 1 + 1 + 1;
	} else
		s->n += 1 + 2;
	if ((int32_t)L[12] >= 0x7ff || !(L[12] << 20))
		return 0;
	L[12] <<= 20;
	s->n += 4;
	// f4c ANDNI L7, 0xfff00000; OR L7, L12; SHLI L11, 31; OR L7, L11; STW.S L0, L8, -4; STW.S L0, L7, 0
	L[11] <<= 31;
	L[7] = (L[7] & ~0xfff00000u) | L[12] | L[11];
	s->n += 4;
	sw_sts(s, L[8], L[7]);   // (and the RET's 2)
	// f60 CMPBI FER, 0x100; BE f74 / CMPBI SR, 0x100; BNE 1386 (an inexact trap: the routine); ANDNI FER, 0x1f00; ORI
	// FER, 1; f74 RET PC, L3
	if (!(s->fer & 0x100))
		s->n += 1 + 2;
	else {
		if (SR & 0x100)
			return 0;
		s->fer = (s->fer & ~0x1f00u) | 1;
		s->n += 1 + 1 + 1 + 1 + 2;
	}
	return 1;
}

// after execute_software: the routine done here (1: as after its RET), or 0: left to run
static int sw_fast(e132xs_t *c)
{
	const uint32_t hi = OP >> 8;
	const int k = hi == 0xc1 ? 0 : hi == 0xc3 ? 1 : hi == 0xc5 ? 2 : -1;
	if (k < 0)
		return 0;
	if (UNLIKELY(s_sw_off < 0))
		s_sw_off = getenv("E1_NOSWFAST") != NULL;
	if (s_sw_off || (c->timer_int_pending | (ISR & 0x7f)) || pr16(c, PC) != 0x6902)   // (the vector: ADDI PC, imm16)
		return 0;
	const uint32_t at = PC + 4 + pr16(c, PC + 2);
	const uint32_t A0 = k == 0 ? at - 10 : at;
	if (s_swv[k].at != at || s_swv[k].epoch != s_sw_epoch) {
		s_swv[k].at = at;
		s_swv[k].epoch = s_sw_epoch;
		s_swv[k].ok = k == 2 ? sw_sum(c, A0, 125) == SW_SUM_MUL : sw_sum(c, A0, 227) == SW_SUM_ADD;
	}
	if (!s_swv[k].ok)
		return 0;
	sw_t s;
	const uint32_t fp = GET_FP;
	const uint32_t f0 = fp & 0x3f, nlo = f0 <= 48 ? 16 : 64 - f0;   // (the 16 locals: one piece, or two at the wrap)
	memcpy(s.L, &c->l[f0], nlo * 4);
	memcpy(s.L + nlo, c->l, (16 - nlo) * 4);
	// (the result's registers outside the routine's frame; FRAME L0, 0 without a spill, the RET without a fill; no trace)
	const uint32_t di = (s.L[0] & 0xfc) >> 2;
	if (((di - fp) & 0x3f) < 16 || ((di + 1 - fp) & 0x3f) < 16 || (s.L[4] & T_MASK) ||
	    sext7(((SP & 0x1fc) >> 2) + (64 - 10) - (fp + 16)) < 0 || sext7((s.L[4] >> 25) - ((SP & 0x1fc) >> 2)) < 0)
		return 0;
	s.fer = c->g[2];
	s.dpc = c->delay_pc;
	s.nst = 0;
	if (!(k == 2 ? sw_mul(c, &s, A0) : sw_add(c, &s, A0, k == 1)))
		return 0;
	const int32_t cyc = (int32_t)(s.n << c->clck_scale);
	if (ICOUNT - cyc + (int32_t)CC2 <= 0)   // (the RET's start in the segment)
		return 0;
	memcpy(&c->l[f0], s.L, nlo * 4);
	memcpy(c->l, s.L + nlo, (16 - nlo) * 4);
	if (s.nst) {
		c->l[s.si[0]] = s.st[0];
		c->l[s.si[1]] = s.st[1];
	}
	c->g[2] = s.fer;
	const uint32_t rpc = s.L[k == 2 ? 3 : 11], rsr = s.L[k == 2 ? 4 : 12];
	PC = rpc & ~1u;
	SR = (rsr & ~(ILC_MASK | S_MASK)) | ((rpc & 1) << S_SHIFT);
	c->delay_pc = s.dpc;
	c->delay_slot = 0;
	c->delay_slot_taken = 0;
	c->intblock = 0;
	c->instruction_length = 1 << ILC_SHIFT;
	OP = k == 2 ? 0x0503 : 0x050b;
	ICOUNT -= cyc;
	return 1;
}

// FADDD / FSUBD / FMULD outside a delay slot, before execute_software: the state its entry and sw_fast's success leave,
// made at once (the routine's 16 locals built here, not written to l[] and copied back; the vector's words and the
// routine's sum looked at once a frame, as the sum was). 0: nothing changed (execute_software then, as before).
// E1_NOSWDIRECT=1: not
static struct { uint32_t vec, at, epoch; int ok; } s_swd[3];
static int s_swd_off = -1;
static int sw_direct(e132xs_t *c)
{
	const uint32_t hi = OP >> 8;
	const int k = hi == 0xc1 ? 0 : hi == 0xc3 ? 1 : 2;
	if (UNLIKELY(s_swd_off < 0)) {
		s_swd_off = getenv("E1_NOSWDIRECT") != NULL;
		if (s_sw_off < 0)
			s_sw_off = getenv("E1_NOSWFAST") != NULL;
	}
	if (s_swd_off || s_sw_off || (c->timer_int_pending | (ISR & 0x7f)))
		return 0;
	const uint32_t vec = get_emu_code_addr(c, hi);
	if (s_swd[k].vec != vec || s_swd[k].epoch != s_sw_epoch) {
		s_swd[k].vec = vec;
		s_swd[k].epoch = s_sw_epoch;
		s_swd[k].ok = 0;
		if (pr16(c, vec) == 0x6902) {   // (the vector: ADDI PC, imm16)
			const uint32_t at = vec + 4 + pr16(c, vec + 2), A0 = k == 0 ? at - 10 : at;
			s_swd[k].at = A0;
			s_swd[k].ok = k == 2 ? sw_sum(c, A0, 125) == SW_SUM_MUL : sw_sum(c, A0, 227) == SW_SUM_ADD;
		}
	}
	if (!s_swd[k].ok)
		return 0;
	const uint32_t A0 = s_swd[k].at;
	// (execute_software's entry: ILC 1, the frame at FP + FL with L0 the destination's stack address, L1:L2 the source,
	// L3 the return PC, L4 SR; FL 6, M T off, L on)
	const uint32_t sr0 = (SR & 0xffe7ffffu) | (1u << ILC_SHIFT), fp0 = sr0 >> 25;
	const uint32_t fl0 = ((((sr0 >> 21) & 0xf) - 1) & 0xf) + 1;
	const uint32_t fp = (fp0 + fl0) & 0x7f, f0 = fp & 0x3f;
	sw_t s;
	s.L[0] = (SP & ~0xffu) + 0x100 + (((fp0 + DST_CODE) & 0x3f) << 2);
	s.L[1] = c->l[(SRC_CODE + fp0) & 0x3f];
	s.L[2] = c->l[(SRC_CODE + 1 + fp0) & 0x3f];
	s.L[3] = (PC & ~1u) | ((sr0 & S_MASK) >> 18);
	s.L[4] = sr0;
	const uint32_t nlo = f0 <= 48 ? 16 : 64 - f0;   // (the 16 locals: one piece, or two at the wrap)
	if (nlo == 16)
		memcpy(s.L + 5, &c->l[f0 + 5], 11 * 4);
	else
		for (uint32_t i = 5; i < 16; i++)
			s.L[i] = c->l[(f0 + i) & 0x3f];
	const uint32_t di = (s.L[0] & 0xfc) >> 2;
	if (((di - fp) & 0x3f) < 16 || ((di + 1 - fp) & 0x3f) < 16 || (s.L[4] & T_MASK) ||
	    sext7(((SP & 0x1fc) >> 2) + (64 - 10) - (fp + 16)) < 0 || sext7((s.L[4] >> 25) - ((SP & 0x1fc) >> 2)) < 0)
		return 0;
	s.fer = c->g[2];
	s.dpc = c->delay_pc;
	s.nst = 0;
	// (the routines read SR as at their entry: put there while they run, back when they leave it to execute_software)
	const uint32_t sr_in = SR;
	SR = (sr0 & ~(0xfe000000u | 0x01e00000u | M_MASK | T_MASK)) | fp << 25 | 6u << 21 | L_MASK;
	const int ok = k == 2 ? sw_mul(c, &s, A0) : sw_add(c, &s, A0, k == 1);
	const int32_t cyc = (int32_t)(s.n << c->clck_scale) + (int32_t)c->cc6;
	if (!ok || ICOUNT - cyc + (int32_t)CC2 <= 0) {
		SR = sr_in;
		return 0;
	}
	memcpy(&c->l[f0], s.L, nlo * 4);
	memcpy(c->l, s.L + nlo, (16 - nlo) * 4);
	if (s.nst) {
		c->l[s.si[0]] = s.st[0];
		c->l[s.si[1]] = s.st[1];
	}
	c->g[2] = s.fer;
	const uint32_t rpc = s.L[k == 2 ? 3 : 11], rsr = s.L[k == 2 ? 4 : 12];
	PC = rpc & ~1u;
	SR = (rsr & ~(ILC_MASK | S_MASK)) | ((rpc & 1) << S_SHIFT);
	c->delay_pc = s.dpc;
	c->delay_slot = 0;
	c->delay_slot_taken = 0;
	c->intblock = 0;
	c->instruction_length = 1 << ILC_SHIFT;
	OP = k == 2 ? 0x0503 : 0x050b;
	ICOUNT -= cyc;
	return 1;
}
#undef SWA

#ifdef E132XS_PCPROF
// E1_SWVERIFY=1 (the e1prof build): sw_fast on a copy, the routine run, the two compared at its RET
static int s_swv_on = -1, s_swv_pend;
static e132xs_t s_swv_c;
static unsigned long s_swv_n[2], s_swv_bad, s_swv_all;
static void sw_verify(e132xs_t *c)
{
	if (PC != s_swv_c.g[0] || GET_FP != (s_swv_c.g[1] >> 25))
		return;
	s_swv_pend = 0;
	const e132xs_t *const h = &s_swv_c;
	const int bad = memcmp(c->g, h->g, sizeof(c->g)) || memcmp(c->l, h->l, sizeof(c->l)) || c->delay_pc != h->delay_pc ||
		c->delay_slot != h->delay_slot || c->delay_slot_taken != h->delay_slot_taken || c->intblock != h->intblock ||
		c->instruction_length != h->instruction_length || c->op != h->op ||
		c->seg_end - c->icount != h->seg_end - h->icount;
	s_swv_n[(h->op & 0xf) == 3]++;
	if (bad && s_swv_bad++ < 12) {
		fprintf(stderr, "e1 swfast differs (op %04x): cycles %lld / %lld, dpc %08x / %08x, ib %d / %d, il %x / %x\n", h->op,
			(long long)(c->seg_end - c->icount), (long long)(h->seg_end - h->icount), c->delay_pc, h->delay_pc, c->intblock,
			h->intblock, c->instruction_length, h->instruction_length);
		for (int i = 0; i < 32; i++)
			if (c->g[i] != h->g[i])
				fprintf(stderr, "  g%d %08x / %08x\n", i, c->g[i], h->g[i]);
		for (int i = 0; i < 64; i++)
			if (c->l[i] != h->l[i])
				fprintf(stderr, "  l%d %08x / %08x\n", i, c->l[i], h->l[i]);
	}
	if (((s_swv_n[0] + s_swv_n[1]) & 0xffff) == 0)
		fprintf(stderr, "e1 swfast verify: %lu FADDD/FSUBD, %lu FMULD done, %lu differ, of %lu\n", s_swv_n[0], s_swv_n[1],
			s_swv_bad, s_swv_all);
}
#endif

static int execute_software(e132xs_t *c)
{
#if !defined(E132XS_PCPROF)
	if (!c->delay_slot && ((OP >> 8) == 0xc1 || (OP >> 8) == 0xc3 || (OP >> 8) == 0xc5)) {
#if defined(__arm__)
		const unsigned m = rbx_prof_enter(RBX_PA_CPU + 15);
		const int r = sw_direct(c);
		rbx_prof_leave(m);
#else
		const int r = sw_direct(c);
#endif
		if (r)
			return 1;
	}
#endif
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SRC_CODE;
	const uint32_t sreg = c->l[(src_code + fp) & 0x3f];
	const uint32_t sregf = c->l[(src_code + 1 + fp) & 0x3f];
	SET_ILC(1 << ILC_SHIFT);
	const uint32_t addr = get_emu_code_addr(c, (OP & 0xff00) >> 8);
	const uint32_t reg = fp + GET_FL;
	// since it's sure the register is in the register part of the stack, set the stack address to a value above the
	// highest address that can be set by a following frame instruction
	const uint32_t stack_of_dst = (SP & ~0xffu) + 0x100 + (((fp + DST_CODE) & 0x3f) << 2);
	c->l[(reg + 0) & 0x3f] = stack_of_dst;
	c->l[(reg + 1) & 0x3f] = sreg;
	c->l[(reg + 2) & 0x3f] = sregf;
	c->l[(reg + 3) & 0x3f] = (PC & ~1u) | GET_S;
	c->l[(reg + 4) & 0x3f] = SR;
	SET_FL(6);
	SET_FP(reg);
	SR &= ~(M_MASK | T_MASK);
	SR |= L_MASK;
	PC = addr;
	ICOUNT -= (int32_t)c->cc6;
#ifdef E132XS_PCPROF
	if (UNLIKELY(s_swv_on < 0))
		s_swv_on = getenv("E1_SWVERIFY") != NULL;
	if (s_swv_on) {
		const uint32_t hi = OP >> 8;
		s_swv_all += hi == 0xc1 || hi == 0xc3 || hi == 0xc5;
		s_swv_c = *c;
		s_swv_pend = sw_fast(&s_swv_c);
		return 0;
	}
#endif
#if defined(__arm__) && !defined(E132XS_PCPROF)
	const unsigned m = rbx_prof_enter(RBX_PA_CPU + 15);   // ("e1 sw fast": FADDD / FSUBD / FMULD's routines in C)
	const int r = sw_fast(c);
	rbx_prof_leave(m);
	return r;
#else
	return sw_fast(c);
#endif
}

// MAME standard_irq_callback
static void irq_taken(e132xs_t *c, int line)
{
	if (c->hold & (1u << line)) {
		c->hold &= ~(1u << line);
		ISR &= ~(1u << line);
	}
	if (c->irq_ack)
		c->irq_ack(c->user, line);
}

static void check_interrupts(e132xs_t *c, int timer)
{
	// Interrupt-Lock flag isn't set
	if (GET_L)
		return;
	// quick exit if nothing
	if (!timer && (ISR & 0x7f) == 0)
		return;
	// IO3 is priority 5; state is in bit 6 of ISR; FCR bit 10 enables input and FCR bit 8 inhibits interrupt
	if ((ISR & 0x40) && (FCR & 0x00000500) == 0x00000400) {
		irq_taken(c, E132XS_IO3);
		execute_int(c, get_trap_addr(c, TRAPNO_IO3));
		return;
	}
	// timer int might be priority 6 if FCR bits 20-21 == 3; FCR bit 23 inhibits interrupt
	if (timer && (FCR & 0x00b00000) == 0x00300000) {
		c->timer_int_pending = 0;
		execute_int(c, get_trap_addr(c, TRAPNO_TIMER));
		return;
	}
	// INT1 is priority 7; state is in bit 0 of ISR; FCR bit 28 inhibits interrupt
	if ((ISR & 0x01) && (FCR & 0x10000000) == 0) {
		irq_taken(c, E132XS_INT1);
		execute_int(c, get_trap_addr(c, TRAPNO_INT1));
		return;
	}
	// timer int might be priority 8 if FCR bits 20-21 == 2
	if (timer && (FCR & 0x00b00000) == 0x00200000) {
		c->timer_int_pending = 0;
		execute_int(c, get_trap_addr(c, TRAPNO_TIMER));
		return;
	}
	// INT2 is priority 9; state is in bit 1 of ISR; FCR bit 29 inhibits interrupt
	if ((ISR & 0x02) && (FCR & 0x20000000) == 0) {
		irq_taken(c, E132XS_INT2);
		execute_int(c, get_trap_addr(c, TRAPNO_INT2));
		return;
	}
	// timer int might be priority 10 if FCR bits 20-21 == 1
	if (timer && (FCR & 0x00b00000) == 0x00100000) {
		c->timer_int_pending = 0;
		execute_int(c, get_trap_addr(c, TRAPNO_TIMER));
		return;
	}
	// INT3 is priority 11; state is in bit 2 of ISR; FCR bit 30 inhibits interrupt
	if ((ISR & 0x04) && (FCR & 0x40000000) == 0) {
		irq_taken(c, E132XS_INT3);
		execute_int(c, get_trap_addr(c, TRAPNO_INT3));
		return;
	}
	// timer int might be priority 12 if FCR bits 20-21 == 0
	if (timer && (FCR & 0x00b00000) == 0x00000000) {
		c->timer_int_pending = 0;
		execute_int(c, get_trap_addr(c, TRAPNO_TIMER));
		return;
	}
	// INT4 is priority 13; state is in bit 3 of ISR; FCR bit 31 inhibits interrupt
	if ((ISR & 0x08) && (FCR & 0x80000000u) == 0) {
		irq_taken(c, E132XS_INT4);
		execute_int(c, get_trap_addr(c, TRAPNO_INT4));
		return;
	}
	// IO1 is priority 14; state is in bit 4 of ISR; FCR bit 2 enables input and FCR bit 0 inhibits interrupt
	if ((ISR & 0x10) && (FCR & 0x00000005) == 0x00000004) {
		irq_taken(c, E132XS_IO1);
		execute_int(c, get_trap_addr(c, TRAPNO_IO1));
		return;
	}
	// IO2 is priority 15; state is in bit 5 of ISR; FCR bit 6 enables input and FCR bit 4 inhibits interrupt
	if ((ISR & 0x20) && (FCR & 0x00000050) == 0x00000040) {
		irq_taken(c, E132XS_IO2);
		execute_int(c, get_trap_addr(c, TRAPNO_IO2));
		return;
	}
}

void e132xs_set_input(e132xs_t *c, int line, int state)
{
	if (line < 0 || line >= 7)
		return;
	if (state) {
		if (state == E132XS_HOLD)
			c->hold |= 1u << line;
		else
			c->hold &= ~(1u << line);
		if (!((ISR >> line) & 1)) {
			ISR |= 1u << line;
			if (line < 4 && !((FCR >> (28 + line)) & 1))
				c->powerdown = 0;
			if (line == E132XS_IO3 && (FCR & 0x00000500) == 0x00000400)
				c->powerdown = 0;
		}
	} else {
		ISR &= ~(1u << line);
		c->hold &= ~(1u << line);
	}
}

// ---------------------------------------------------------------- opcodes (e132xsop.hxx)

static inline uint64_t get_double_word(e132xs_t *c, int gl, uint32_t dst_code, uint32_t dstf_code)
{
	const uint32_t *r = REGS(gl);
	return (uint64_t)r[dst_code] << 32 | r[dstf_code];
}
static inline void set_double_word(e132xs_t *c, int gl, uint32_t dst_code, uint32_t dstf_code, uint64_t val)
{
	uint32_t *r = REGS(gl);
	r[dst_code] = (uint32_t)(val >> 32);
	r[dstf_code] = (uint32_t)val;
}

FI void op_chk(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dreg = DG ? c->g[DST_CODE] : c->l[(DST_CODE + fp) & 0x3f];
	if (SG && src_code == SR_REGISTER) {
		if (dreg == 0)
			execute_exception(c, TRAPNO_RANGE_ERROR);
	} else {
		const uint32_t sreg = REGS(SG)[src_code];
		if ((SG && src_code == PC_REGISTER) ? (dreg >= sreg) : (dreg > sreg))
			execute_exception(c, TRAPNO_RANGE_ERROR);
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_movd(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t dstf_code = DG ? (dst_code + 1) : ((dst_code + 1) & 0x3f);
	const uint32_t sreg = REGS(SG)[src_code];
	const uint32_t sregf = REGS(SG)[srcf_code];

	if (DG && dst_code == PC_REGISTER) {
		// RET instruction
		if (SG && src_code < 2) {
			ICOUNT -= (int32_t)CC1;
			return;
		}
		const uint32_t old_s = SR & S_MASK;
		const uint32_t old_l = SR & L_MASK;
		PC = sreg & ~1u;
		SR = (sregf & ~(ILC_MASK | S_MASK)) | ((sreg & 0x01) << S_SHIFT);
		const uint32_t new_s = SR & S_MASK;
		const uint32_t new_l = SR & L_MASK;
		if ((!old_s && new_s) || (!new_s && !old_l && new_l))
			execute_exception(c, TRAPNO_PRIVILEGE_ERROR);
		for (int difference = sext7(GET_FP - ((SP & 0x1fc) >> 2)); difference < 0; difference++) {
			SP -= 4;
			c->l[(SP & 0xfc) >> 2] = READ_W(SP);
		}
		//TODO: not 2!
		ICOUNT -= (int32_t)CC2;
	} else if (SG && src_code == SR_REGISTER) {   // Rd doesn't denote PC and Rs denotes SR
		SR |= Z_MASK;
		SR &= ~N_MASK;
		if (DG) {
			set_global_register(c, dst_code, 0);
			set_global_register(c, dstf_code, 0);
		} else {
			c->l[dst_code] = 0;
			c->l[dstf_code] = 0;
		}
		ICOUNT -= (int32_t)CC2;
	} else {   // Rd doesn't denote PC and Rs doesn't denote SR
		SR &= ~(Z_MASK | N_MASK);
		if (sreg == 0 && sregf == 0)
			SR |= Z_MASK;
		SR |= SIGN_TO_N(sreg);
		if (DG) {
			set_global_register(c, dst_code, sreg);
			set_global_register(c, dstf_code, sregf);
		} else {
			c->l[dst_code] = sreg;
			c->l[dstf_code] = sregf;
		}
		ICOUNT -= (int32_t)CC2;
	}
}

static void op_divsu(e132xs_t *c, const int DG, const int SG, const int SIGNED)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t dstf_code = DG ? (dst_code + 1) : ((dst_code + 1) & 0x3f);
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);

	if ((SG == DG && (src_code == dst_code || src_code == dstf_code)) || (SG && src_code < 2)) {
		ICOUNT -= (int32_t)(36u << c->clck_scale);
		return;
	}
	const uint32_t sreg = REGS(SG)[src_code];
	const uint64_t dividend = get_double_word(c, DG, dst_code, dstf_code);
	if (sreg == 0 || (SIGNED && (dividend & 0x8000000000000000ull))) {
		//Rd//Rdf -> undefined, Z -> undefined, N -> undefined
		SR |= V_MASK;
		execute_exception(c, TRAPNO_RANGE_ERROR);
	} else {
		/* TODO: add quotient overflow */
		// (a dividend of 32 bits: the 32-bit division, the same results; the ARM has no divider and the 64-bit one is
		// several times slower. Signed: the dividend is not negative here. The remainder from the quotient)
		uint32_t quotient, rem;
		if (SIGNED) {
			if (dividend <= 0x7fffffffu) {
				const int32_t q = (int32_t)(uint32_t)dividend / (int32_t)sreg;
				quotient = (uint32_t)q;
				rem = (uint32_t)dividend - (uint32_t)q * sreg;
			} else {
				const int64_t q = (int64_t)dividend / (int32_t)sreg;
				quotient = (uint32_t)q;
				rem = (uint32_t)((int64_t)dividend - q * (int32_t)sreg);
			}
		} else if (!(dividend >> 32)) {
			quotient = (uint32_t)dividend / sreg;
			rem = (uint32_t)dividend - quotient * sreg;
		} else {
			const uint64_t q = dividend / sreg;
			quotient = (uint32_t)q;
			rem = (uint32_t)(dividend - q * sreg);
		}
		SR &= ~(V_MASK | Z_MASK | N_MASK);
		if (quotient == 0)
			SR |= Z_MASK;
		SR |= SIGN_TO_N(quotient);
		REGS(DG)[dst_code] = rem;
		REGS(DG)[dstf_code] = quotient;
	}
	ICOUNT -= (int32_t)c->cc36;
}

FI void op_xm(e132xs_t *c, const int DG, const int SG)
{
	const uint32_t next = pr16(c, PC);
	PC += 2;
	const uint32_t sub_type = (next & 0x7000) >> 12;
	uint32_t extra_u = next & 0xfff;
	if (next & 0x8000) {
		extra_u = ((extra_u & 0xfff) << 16) | pr16(c, PC);
		PC += 2;
		c->instruction_length = (3 << 19);
	} else {
		c->instruction_length = (2 << 19);
	}
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	if ((SG && src_code == SR_REGISTER) || (DG && dst_code < 2)) {
		ICOUNT -= (int32_t)CC1;
		return;
	}
	const uint32_t sreg = REGS(SG)[src_code];
	REGS(DG)[dst_code] = sreg << (sub_type & 3);
	if (sub_type < 4) {
		if ((SG && src_code == PC_REGISTER) ? (sreg >= extra_u) : (sreg > extra_u))
			execute_exception(c, TRAPNO_RANGE_ERROR);
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_mask(e132xs_t *c, const int DG, const int SG)
{
	const uint32_t extra_u = decode_const(c);
	check_delay_pc(c);
	const uint32_t dreg = (SG ? c->g[SRC_CODE] : c->l[(SRC_CODE + GET_FP) & 0x3f]) & extra_u;
	if (dreg == 0)
		SR |= Z_MASK;
	else
		SR &= ~Z_MASK;
	if (DG)
		set_global_register(c, DST_CODE, dreg);
	else
		c->l[(DST_CODE + GET_FP) & 0x3f] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_sum(e132xs_t *c, const int DG, const int SG)
{
	const uint32_t extra_u = decode_const(c);
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t sreg = SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code];
	const uint64_t tmp = (uint64_t)sreg + (uint64_t)extra_u;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	SR |= (uint32_t)(((sreg ^ tmp) & (extra_u ^ tmp) & 0x80000000u) >> 28);
	const uint32_t dreg = (uint32_t)tmp;
	if (dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG)
		set_global_register(c, DST_CODE, dreg);
	else
		c->l[(DST_CODE + fp) & 0x3f] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_sums(e132xs_t *c, const int DG, const int SG)
{
	const int32_t extra_s = (int32_t)decode_const(c);
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const int32_t sreg = (int32_t)(SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code]);
	const int64_t tmp = (int64_t)sreg + (int64_t)extra_s;
	SR &= ~(Z_MASK | N_MASK | V_MASK);
	SR |= (uint32_t)((((int64_t)sreg ^ tmp) & ((int64_t)extra_s ^ tmp) & 0x80000000ll) >> 28);
	const int32_t res = (int32_t)((uint32_t)sreg + (uint32_t)extra_s);
	if (res == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(res);
	if (DG)
		set_global_register(c, DST_CODE, (uint32_t)res);
	else
		c->l[(DST_CODE + fp) & 0x3f] = (uint32_t)res;
	ICOUNT -= (int32_t)CC1;
	if ((SR & V_MASK) && src_code != SR_REGISTER)
		execute_exception(c, TRAPNO_RANGE_ERROR);
}

FI void op_cmp(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t sreg = SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code];
	const uint32_t dreg = REGS(DG)[dst_code];
	const uint64_t tmp = (uint64_t)dreg - (uint64_t)sreg;
	SR &= ~(Z_MASK | N_MASK | V_MASK | C_MASK);
	SR |= (uint32_t)(((tmp ^ dreg) & (dreg ^ sreg) & 0x80000000u) >> 28);
	if (dreg < sreg)
		SR |= C_MASK;
	else if (dreg == sreg)
		SR |= Z_MASK;
	if ((int32_t)dreg < (int32_t)sreg)
		SR |= N_MASK;
	ICOUNT -= (int32_t)CC1;
}

FI void op_mov(e132xs_t *c, const int DG, const int SG)
{
	ICOUNT -= (int32_t)CC1;
	check_delay_pc(c);
	const int h = (SR & H_MASK) != 0;
	SR &= ~H_MASK;
	if (DG && h && !(SR & S_MASK)) {
		execute_exception(c, TRAPNO_PRIVILEGE_ERROR);
	} else {
		const uint32_t fp = GET_FP;
		const uint32_t src_code = SG ? (SRC_CODE + (h ? 16 : 0)) : ((SRC_CODE + fp) & 0x3f);
		const uint32_t sreg = SG ? ((WRITE_ONLY_REGMASK & (1u << src_code)) ? 0 : get_global_register(c, src_code))
		                         : c->l[src_code];
		SR &= ~(Z_MASK | N_MASK);
		if (sreg == 0)
			SR |= Z_MASK;
		SR |= SIGN_TO_N(sreg);
		if (DG) {
			const uint32_t dst_code = DST_CODE + (h ? 16 : 0);
			set_global_register(c, dst_code, sreg);
			if (dst_code == PC_REGISTER)
				SR &= ~M_MASK;
		} else {
			c->l[(DST_CODE + fp) & 0x3f] = sreg;
		}
	}
}

FI void op_add(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t sreg = SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code];
	uint32_t dreg = REGS(DG)[dst_code];
	const uint64_t tmp = (uint64_t)sreg + (uint64_t)dreg;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	SR |= (uint32_t)(((sreg ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
	dreg = (uint32_t)tmp;
	if (dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG) {
		set_global_register(c, dst_code, dreg);
		if (dst_code == 0)
			SR &= ~M_MASK;
	} else {
		c->l[dst_code] = dreg;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_adds(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const int32_t sreg = (int32_t)(SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code]);
	const int32_t dreg = (int32_t)REGS(DG)[dst_code];
	const int64_t tmp = (int64_t)sreg + (int64_t)dreg;
	SR &= ~(V_MASK | Z_MASK | N_MASK);
	SR |= (uint32_t)((((int64_t)sreg ^ tmp) & ((int64_t)dreg ^ tmp) & 0x80000000ll) >> 28);
	const uint32_t res = (uint32_t)sreg + (uint32_t)dreg;
	if (res == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(res);
	if (DG)
		set_global_register(c, dst_code, res);
	else
		c->l[dst_code] = res;
	ICOUNT -= (int32_t)CC1;
	if (SR & V_MASK)
		execute_exception(c, TRAPNO_RANGE_ERROR);
}

FI void op_cmpb(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t sreg = REGS(SG)[src_code];
	const uint32_t dreg = REGS(DG)[dst_code];
	if (dreg & sreg)
		SR &= ~Z_MASK;
	else
		SR |= Z_MASK;
	ICOUNT -= (int32_t)CC1;
}

// AND / ANDN / OR / XOR: kind 0 and, 1 andn, 2 or, 3 xor
FI void op_logic(e132xs_t *c, const int DG, const int SG, const int kind)
{
	check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const uint32_t sreg = SG ? c->g[SRC_CODE] : c->l[(SRC_CODE + GET_FP) & 0x3f];
	const uint32_t d = REGS(DG)[dst_code];
	const uint32_t dreg = kind == 0 ? (d & sreg) : kind == 1 ? (d & ~sreg) : kind == 2 ? (d | sreg) : (d ^ sreg);
	if (dreg == 0)
		SR |= Z_MASK;
	else
		SR &= ~Z_MASK;
	if (DG)
		set_global_register(c, dst_code, dreg);
	else
		c->l[dst_code] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_subc(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t sreg = SG ? ((src_code == SR_REGISTER) ? 0 : c->g[src_code]) : c->l[src_code];
	uint32_t dreg = REGS(DG)[dst_code];
	const uint32_t cc = GET_C;
	const uint64_t tmp = (uint64_t)dreg - ((uint64_t)sreg + (uint64_t)cc);
	const uint32_t old_z = SR & Z_MASK;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	const uint32_t sreg_c = sreg + cc;
	SR |= (uint32_t)(((tmp ^ dreg) & (dreg ^ sreg_c) & 0x80000000u) >> 28);
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	dreg -= sreg + cc;
	if (old_z && dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG)
		set_global_register(c, DST_CODE, dreg);
	else
		c->l[dst_code] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_not(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t dreg = ~(SG ? c->g[SRC_CODE] : c->l[(SRC_CODE + GET_FP) & 0x3f]);
	if (dreg == 0)
		SR |= Z_MASK;
	else
		SR &= ~Z_MASK;
	if (DG)
		set_global_register(c, DST_CODE, dreg);
	else
		c->l[(DST_CODE + GET_FP) & 0x3f] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_sub(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t sreg = SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code];
	uint32_t dreg = REGS(DG)[dst_code];
	const uint64_t tmp = (uint64_t)dreg - (uint64_t)sreg;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	SR |= (uint32_t)(((tmp ^ dreg) & (dreg ^ sreg) & 0x80000000u) >> 28);
	dreg -= sreg;
	if (dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG) {
		set_global_register(c, dst_code, dreg);
		if (dst_code == PC_REGISTER)
			SR &= ~M_MASK;
	} else {
		c->l[dst_code] = dreg;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_subs(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const int32_t sreg = (int32_t)(SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code]);
	const int32_t dreg = (int32_t)REGS(DG)[dst_code];
	const int64_t tmp = (int64_t)dreg - (int64_t)sreg;
	SR &= ~(V_MASK | Z_MASK | N_MASK);
	SR |= (uint32_t)(((tmp ^ (int64_t)dreg) & ((int64_t)dreg ^ (int64_t)sreg) & 0x80000000ll) >> 28);
	const uint32_t res = (uint32_t)dreg - (uint32_t)sreg;
	if (res == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(res);
	if (DG)
		set_global_register(c, dst_code, res);
	else
		c->l[dst_code] = res;
	ICOUNT -= (int32_t)CC1;
	if (SR & V_MASK)
		execute_exception(c, TRAPNO_RANGE_ERROR);
}

FI void op_addc(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t sreg = REGS(SG)[src_code];
	uint32_t dreg = REGS(DG)[dst_code];
	const int old_z = (SR & Z_MASK) != 0;
	const uint32_t cc = GET_C;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	uint64_t tmp;
	if (SG && src_code == SR_REGISTER) {
		tmp = (uint64_t)dreg + (uint64_t)cc;
		SR |= (uint32_t)(((dreg ^ tmp) & tmp & 0x80000000u) >> 28);
		dreg += cc;
	} else {
		tmp = (uint64_t)sreg + (uint64_t)dreg + (uint64_t)cc;
		SR |= (uint32_t)(((sreg ^ tmp) & (dreg ^ tmp) & tmp & 0x80000000u) >> 28);
		dreg += sreg + cc;
	}
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	if (dreg == 0 && old_z)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG)
		set_global_register(c, dst_code, dreg);
	else
		c->l[dst_code] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_neg(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t sreg = SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code];
	const uint64_t tmp = -(uint64_t)sreg;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	SR |= (uint32_t)((tmp & sreg & 0x80000000u) >> 28);
	const uint32_t dreg = -sreg;
	if (dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG)
		set_global_register(c, DST_CODE, dreg);
	else
		c->l[(DST_CODE + fp) & 0x3f] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_negs(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const int32_t sreg = (int32_t)(SG ? ((src_code == SR_REGISTER) ? GET_C : c->g[src_code]) : c->l[src_code]);
	const int64_t tmp = -(int64_t)sreg;
	SR &= ~(V_MASK | Z_MASK | N_MASK);
	if (tmp & sreg & 0x80000000ll)
		SR |= V_MASK;
	const uint32_t res = -(uint32_t)sreg;
	if (res == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(res);
	if (DG)
		set_global_register(c, DST_CODE, res);
	else
		c->l[(DST_CODE + fp) & 0x3f] = res;
	ICOUNT -= (int32_t)CC1;
	if (GET_V)
		execute_exception(c, TRAPNO_RANGE_ERROR);
}

FI void op_cmpi(e132xs_t *c, const int DG, const int LIMM)
{
	uint32_t imm = 0;
	if (LIMM)
		imm = decode_immediate_s(c);
	check_delay_pc(c);
	if (!LIMM)
		imm = OP & 0x0f;
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const uint32_t dreg = REGS(DG)[dst_code];
	SR &= ~(V_MASK | Z_MASK | N_MASK | C_MASK);
	const uint64_t tmp = (uint64_t)dreg - (uint64_t)imm;
	SR |= (uint32_t)(((tmp ^ dreg) & (dreg ^ imm) & 0x80000000u) >> 28);
	if (dreg < imm)
		SR |= C_MASK;
	else if (dreg == imm)
		SR |= Z_MASK;
	if ((int32_t)dreg < (int32_t)imm)
		SR |= N_MASK;
	ICOUNT -= (int32_t)CC1;
}

FI void op_movi(e132xs_t *c, const int DG, const int LIMM)
{
	ICOUNT -= (int32_t)CC1;
	uint32_t imm = 0;
	if (LIMM)
		imm = decode_immediate_s(c);
	check_delay_pc(c);
	if (!LIMM)
		imm = OP & 0x0f;
	const int h = (SR & H_MASK) != 0;
	SR &= ~H_MASK;
	if (DG && h && !(SR & S_MASK)) {
		execute_exception(c, TRAPNO_PRIVILEGE_ERROR);
	} else {
		// manual says V and C are undefined - assume V is cleared (Mission Craft seems to expect this behaviour)
		SR &= ~(Z_MASK | N_MASK | V_MASK);
		if (imm == 0)
			SR |= Z_MASK;
		SR |= SIGN_TO_N(imm);
		if (DG) {
			const uint32_t dst_code = DST_CODE + (h ? 16 : 0);
			set_global_register(c, dst_code, imm);
			if (dst_code == PC_REGISTER)
				SR &= ~M_MASK;
		} else {
			c->l[(DST_CODE + GET_FP) & 0x3f] = imm;
		}
	}
}

FI void op_addi(e132xs_t *c, const int DG, const int LIMM)
{
	uint32_t imm = 0;
	if (LIMM)
		imm = decode_immediate_s(c);
	check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	uint32_t dreg = REGS(DG)[dst_code];
	if (!N_OP_MASK)
		imm = GET_C & (((SR & Z_MASK) ? 0 : 1) | (dreg & 0x01));
	else if (!LIMM)
		imm = OP & 0x0f;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	const uint64_t tmp = (uint64_t)imm + (uint64_t)dreg;
	SR |= (uint32_t)((tmp & 0x100000000ull) >> 32);
	SR |= (uint32_t)(((imm ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
	dreg = (uint32_t)tmp;
	if (dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	if (DG) {
		set_global_register(c, dst_code, dreg);
		if (dst_code == 0)
			SR &= ~M_MASK;
	} else {
		c->l[dst_code] = dreg;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_addsi(e132xs_t *c, const int DG, const int LIMM)
{
	if (!LIMM)
		check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const int32_t dreg = (int32_t)REGS(DG)[dst_code];
	int32_t imm;
	if (N_OP_MASK) {
		if (LIMM) {
			imm = (int32_t)decode_immediate_s(c);
			check_delay_pc(c);
		} else {
			imm = (int32_t)(OP & 0x0f);
		}
	} else {
		if (LIMM) {
			ignore_immediate_s(c);
			check_delay_pc(c);
		}
		imm = (int32_t)(SR & (((SR & Z_MASK) ? 0 : 1) | ((uint32_t)dreg & 0x01)));
	}
	SR &= ~(V_MASK | Z_MASK | N_MASK);
	const int64_t tmp = (int64_t)imm + (int64_t)dreg;
	SR |= (uint32_t)((((int64_t)imm ^ tmp) & ((int64_t)dreg ^ tmp) & 0x80000000ll) >> 28);
	const uint32_t res = (uint32_t)imm + (uint32_t)dreg;
	if (res == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(res);
	if (DG)
		set_global_register(c, dst_code, res);
	else
		c->l[dst_code] = res;
	ICOUNT -= (int32_t)CC1;
	if (SR & V_MASK)
		execute_exception(c, TRAPNO_RANGE_ERROR);
}

FI void op_cmpbi(e132xs_t *c, const int DG, const int LIMM)
{
	if (!LIMM)
		check_delay_pc(c);
	const uint32_t dreg = DG ? c->g[DST_CODE] : c->l[(DST_CODE + GET_FP) & 0x3f];
	const uint32_t n = N_VALUE;
	if (n) {
		uint32_t imm;
		if (n == 31) {
			if (LIMM) {
				ignore_immediate_s(c);
				check_delay_pc(c);
			}
			imm = 0x7fffffff;   // bit 31 = 0, others = 1
		} else {
			if (LIMM) {
				imm = decode_immediate_s(c);
				check_delay_pc(c);
			} else {
				imm = OP & 0x0f;
			}
		}
		if (dreg & imm)
			SR &= ~Z_MASK;
		else
			SR |= Z_MASK;
	} else {
		if (LIMM) {
			ignore_immediate_s(c);
			check_delay_pc(c);
		}
		if ((dreg & 0xff000000u) == 0 || (dreg & 0x00ff0000u) == 0 || (dreg & 0x0000ff00u) == 0 || (dreg & 0xffu) == 0)
			SR |= Z_MASK;
		else
			SR &= ~Z_MASK;
	}
	ICOUNT -= (int32_t)CC1;
}

// ANDNI / ORI / XORI: kind 1 andn, 2 or, 3 xor
FI void op_logici(e132xs_t *c, const int DG, const int LIMM, const int kind)
{
	uint32_t imm = 0;
	if (LIMM)
		imm = decode_immediate_s(c);
	check_delay_pc(c);
	if (kind == 1 && N_OP_MASK == 0x10f)
		imm = 0x7fffffff;   // bit 31 = 0, others = 1
	else if (!LIMM)
		imm = OP & 0x0f;
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const uint32_t d = REGS(DG)[dst_code];
	const uint32_t dreg = kind == 1 ? (d & ~imm) : kind == 2 ? (d | imm) : (d ^ imm);
	if (DG) {
		if (dreg)
			SR &= ~Z_MASK;
		else
			SR |= Z_MASK;
		set_global_register(c, dst_code, dreg);
	} else {
		c->l[dst_code] = dreg;
		if (dreg)
			SR &= ~Z_MASK;
		else
			SR |= Z_MASK;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_shrdi(e132xs_t *c, const int HI)
{
	check_delay_pc(c);
	const uint32_t dst_code = (DST_CODE + GET_FP) & 0x3f;
	const uint32_t dstf_code = (dst_code + 1) & 0x3f;
	uint64_t val = get_double_word(c, 0, dst_code, dstf_code);
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	const uint32_t n = HI ? HI_N_VALUE : LO_N_VALUE;
	if (HI || n) {
		SR |= (uint32_t)(val >> (n - 1)) & 1;
		val >>= n;
	}
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN64_TO_N(val);
	set_double_word(c, 0, dst_code, dstf_code, val);
	ICOUNT -= (int32_t)CC2;
}

static void op_shrd(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = (SRC_CODE + fp) & 0x3f;
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t dstf_code = (dst_code + 1) & 0x3f;
	if (src_code == dst_code || src_code == dstf_code) {
		ICOUNT -= (int32_t)CC2;
		return;
	}
	uint64_t val = get_double_word(c, 0, dst_code, dstf_code);
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	const uint32_t n = c->l[src_code] & 0x1f;
	if (n) {
		SR |= (uint32_t)(val >> (n - 1)) & 1;
		val >>= n;
	}
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN64_TO_N(val);
	set_double_word(c, 0, dst_code, dstf_code, val);
	ICOUNT -= (int32_t)CC2;
}

FI void op_shr(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t n = c->l[(SRC_CODE + fp) & 0x3f] & 0x1f;
	uint32_t dreg = c->l[dst_code];
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	if (n && (dreg & (1u << (n - 1))))
		SR |= C_MASK;
	dreg >>= n;
	if (dreg == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(dreg);
	c->l[dst_code] = dreg;
	ICOUNT -= (int32_t)CC1;
}

FI void op_sardi(e132xs_t *c, const int HI)
{
	check_delay_pc(c);
	const uint32_t dst_code = (DST_CODE + GET_FP) & 0x3f;
	const uint32_t dstf_code = (dst_code + 1) & 0x3f;
	uint64_t val = get_double_word(c, 0, dst_code, dstf_code);
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	const uint32_t n = HI ? HI_N_VALUE : LO_N_VALUE;
	if (HI || n) {
		SR |= (uint32_t)(val >> (n - 1)) & 1;
		val = (uint64_t)((int64_t)val >> n);
	}
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN64_TO_N(val);
	set_double_word(c, 0, dst_code, dstf_code, val);
	ICOUNT -= (int32_t)CC2;
}

static void op_sard(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = (SRC_CODE + fp) & 0x3f;
	const uint32_t d_code = DST_CODE;
	const uint32_t dst_code = (d_code + fp) & 0x3f;
	const uint32_t dstf_code = (d_code + 1 + fp) & 0x3f;
	if (src_code == dst_code || src_code == dstf_code) {
		ICOUNT -= (int32_t)CC2;
		return;
	}
	uint64_t val = get_double_word(c, 0, dst_code, dstf_code);
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	const uint32_t n = c->l[src_code] & 0x1f;
	if (n) {
		SR |= (uint32_t)(val >> (n - 1)) & 1;
		val = (uint64_t)((int64_t)val >> n);
	}
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN64_TO_N(val);
	set_double_word(c, 0, dst_code, dstf_code, val);
	ICOUNT -= (int32_t)CC2;
}

FI void op_sar(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t n = c->l[(SRC_CODE + fp) & 0x3f] & 0x1f;
	uint32_t ret = c->l[dst_code];
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	if (n) {
		SR |= (ret >> (n - 1)) & 1;
		ret = (uint32_t)((int32_t)ret >> n);
	}
	if (ret == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(ret);
	c->l[dst_code] = ret;
	ICOUNT -= (int32_t)CC1;
}

static void shld_common(e132xs_t *c, uint32_t dst_code, uint32_t dstf_code, uint32_t n)
{
	const uint32_t high_order = c->l[dst_code];
	const uint32_t low_order = c->l[dstf_code];
	uint64_t val = (uint64_t)high_order << 32 | low_order;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	SR |= n ? (((val << (n - 1)) & 0x8000000000000000ull) ? 1 : 0) : 0;
	const uint32_t tmp = high_order << n;
	const uint32_t mask = (uint32_t)(0xffffffff00000000ull >> n);
	if (((high_order & mask) && !(tmp & 0x80000000u)) || (((high_order & mask) ^ mask) && (tmp & 0x80000000u)))
		SR |= V_MASK;
	val <<= n;
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN64_TO_N(val);
	set_double_word(c, 0, dst_code, dstf_code, val);
	ICOUNT -= (int32_t)CC2;
}

static void op_shldi(e132xs_t *c, const int HI)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t code = DST_CODE;
	const uint32_t n = HI ? HI_N_VALUE : LO_N_VALUE;
	shld_common(c, (code + fp) & 0x3f, (code + 1 + fp) & 0x3f, n);
}

static void op_shld(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t d_code = DST_CODE;
	const uint32_t src_code = (SRC_CODE + fp) & 0x3f;
	const uint32_t dst_code = (d_code + fp) & 0x3f;
	const uint32_t dstf_code = (d_code + fp + 1) & 0x3f;
	// result undefined if Ls denotes the same register as Ld or Ldf
	if (src_code == dst_code || src_code == dstf_code) {
		ICOUNT -= (int32_t)CC2;
		return;
	}
	shld_common(c, dst_code, dstf_code, c->l[src_code] & 0x1f);
}

FI void shl_common(e132xs_t *c, uint32_t *r, uint32_t n)
{
	const uint32_t base = *r;
	const uint32_t mask = n ? (0xffffffffu << (32 - n)) : 0;
	SR &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	SR |= (n && ((base << (n - 1)) & 0x80000000u)) ? C_MASK : 0;
	const uint32_t ret = base << n;
	if (!(ret & 0x80000000u) ? (base & mask) : ((base & mask) ^ mask))
		SR |= V_MASK;
	if (ret == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(ret);
	*r = ret;
}

FI void op_shl(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t n = c->l[(SRC_CODE + fp) & 0x3f] & 0x1f;
	shl_common(c, &c->l[(DST_CODE + fp) & 0x3f], n);
	ICOUNT -= (int32_t)CC1;
}

static void op_testlz(e132xs_t *c)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t sreg = c->l[(SRC_CODE + fp) & 0x3f];
	c->l[(DST_CODE + fp) & 0x3f] = sreg ? (uint32_t)__builtin_clz(sreg) : 32;
	ICOUNT -= (int32_t)CC2;
}

static void op_rol(e132xs_t *c)
{
	// manual says V and C are undefined - assume they work like SHL
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t n = c->l[(SRC_CODE + fp) & 0x3f] & 0x1f;
	const uint32_t mask = n ? (~0u >> (32 - n)) : 0;
	uint32_t val = c->l[dst_code];
	val = n ? ((val << n) | (val >> (32 - n))) : val;
	SR &= ~(V_MASK | Z_MASK | C_MASK | N_MASK);
	if (!(val & 0x80000000u) ? (val & mask) : ((val & mask) ^ mask))
		SR |= V_MASK;
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(val);
	if (n && (val & 1))
		SR |= C_MASK;
	c->l[dst_code] = val;
	ICOUNT -= (int32_t)CC1;
}

// the displacement of the LD / ST .D / .N forms
FI uint32_t decode_dis(e132xs_t *c, uint32_t *sub_type)
{
	const uint16_t next_1 = pr16(c, PC);
	PC += 2;
	*sub_type = (next_1 & 0x3000) >> 12;
	uint32_t extra_s;
	if (next_1 & 0x8000) {
		const uint16_t next_2 = pr16(c, PC);
		PC += 2;
		c->instruction_length = (3 << 19);
		extra_s = next_2;
		extra_s |= ((uint32_t)(next_1 & 0xfff) << 16);
		if (next_1 & 0x4000)
			extra_s |= 0xf0000000u;
	} else {
		c->instruction_length = (2 << 19);
		extra_s = next_1 & 0xfff;
		if (next_1 & 0x4000)
			extra_s |= 0xfffff000u;
	}
	return extra_s;
}

// a load into Rs (global through set_global_register)
#define LOAD_SRC(code, v) do { if (SG) set_global_register(c, (code), (v)); else c->l[(code)] = (v); } while (0)

FI void op_ldxx1(e132xs_t *c, const int DG, const int SG)
{
	uint32_t sub_type;
	const uint32_t extra_s = decode_dis(c, &sub_type);
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t dreg = (DG && dst_code == SR_REGISTER) ? 0 : REGS(DG)[dst_code];
	if ((!DG || dst_code != SR_REGISTER) && !dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	switch (sub_type) {
	case 0: // LDBS.D
		LOAD_SRC(src_code, (uint32_t)(int32_t)(int8_t)READ_B(dreg + extra_s));
		break;
	case 1: // LDBU.D
		LOAD_SRC(src_code, READ_B(dreg + extra_s));
		break;
	case 2:
		if (extra_s & 1)
			LOAD_SRC(src_code, (uint32_t)(int32_t)(int16_t)READ_HW(dreg + (extra_s & ~1u)));
		else
			LOAD_SRC(src_code, READ_HW(dreg + (extra_s & ~1u)));
		break;
	case 3:
		switch (extra_s & 3) {
		case 0: // LDW.D
			LOAD_SRC(src_code, READ_W(dreg + extra_s));
			break;
		case 1: // LDD.D
			LOAD_SRC(src_code, READ_W(dreg + (extra_s & ~1u)));
			LOAD_SRC(srcf_code, READ_W(dreg + (extra_s & ~1u) + 4));
			ICOUNT -= (int32_t)CC1; // extra cycle
			break;
		case 2: // LDW.IOD
			LOAD_SRC(src_code, IO_READ_W(dreg + (extra_s & ~3u)));
			break;
		case 3: // LDD.IOD
			LOAD_SRC(src_code, IO_READ_W(dreg + (extra_s & ~3u)));
			LOAD_SRC(srcf_code, IO_READ_W(dreg + (extra_s & ~3u) + (1 << 13)));
			ICOUNT -= (int32_t)CC1; // extra cycle
			break;
		}
		break;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_ldxx2(e132xs_t *c, const int DG, const int SG)
{
	uint32_t sub_type;
	const uint32_t extra_s = decode_dis(c, &sub_type);
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	uint32_t *const dr = &REGS(DG)[dst_code];
	const uint32_t dreg = *dr;
	if (DG && dst_code <= SR_REGISTER) {
		ICOUNT -= (int32_t)CC1;
		return;
	}
	if (!dreg) {
		switch (sub_type) {
		case 0: case 1: *dr += extra_s; break;          // LDBS.N, LDBU.N
		case 2: *dr += extra_s & ~1u; break;            // LDHS.N, LDHU.N
		case 3: *dr += extra_s & ~3u; break;            // LDW.N, LDD.N, LDW.S
		}
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	const int same = DG == SG && src_code == dst_code;
	switch (sub_type) {
	case 0: // LDBS.N
		LOAD_SRC(src_code, (uint32_t)(int32_t)(int8_t)READ_B(dreg));
		if (!same)
			*dr += extra_s;
		break;
	case 1: // LDBU.N
		LOAD_SRC(src_code, READ_B(dreg));
		if (!same)
			*dr += extra_s;
		break;
	case 2:
		if (extra_s & 1) // LDHS.N
			LOAD_SRC(src_code, (uint32_t)(int32_t)(int16_t)READ_HW(dreg));
		else // LDHU.N
			LOAD_SRC(src_code, READ_HW(dreg));
		if (!same)
			*dr += (extra_s & ~1u);
		break;
	case 3:
		switch (extra_s & 3) {
		case 0: // LDW.N
			LOAD_SRC(src_code, READ_W(dreg));
			if (!same)
				*dr += extra_s;
			break;
		case 1: // LDD.N
			LOAD_SRC(src_code, READ_W(dreg));
			LOAD_SRC(srcf_code, READ_W(dreg + 4));
			if (DG != SG || (src_code != dst_code && srcf_code != dst_code))
				*dr += extra_s & ~1u;
			ICOUNT -= (int32_t)CC1; // extra cycle
			break;
		case 2: // Reserved
			break;
		case 3: // LDW.S
			if (dreg < SP)
				LOAD_SRC(src_code, READ_W(dreg));
			else
				LOAD_SRC(src_code, c->l[(dreg & 0xfc) >> 2]);
			if (!same)
				*dr += extra_s & ~3u;
			ICOUNT -= (int32_t)CC2; // extra cycles
			break;
		}
		break;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_stxx1(e132xs_t *c, const int DG, const int SG)
{
	uint32_t sub_type;
	uint32_t extra_s = decode_dis(c, &sub_type);
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t dreg = (DG && dst_code == SR_REGISTER) ? 0 : REGS(DG)[dst_code];
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	if ((!DG || dst_code != SR_REGISTER) && !dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	switch (sub_type) {
	case 0: // STBS.D
		WRITE_B(dreg + extra_s, (uint8_t)sreg);
		if (((uint8_t)sreg != sreg) && ((int32_t)(int8_t)(uint8_t)sreg != (int32_t)sreg))
			execute_exception(c, TRAPNO_RANGE_ERROR);
		break;
	case 1: // STBU.D
		WRITE_B(dreg + extra_s, (uint8_t)sreg);
		break;
	case 2: // STHS.D, STHU.D
		WRITE_HW(dreg + (extra_s & ~1u), (uint16_t)sreg);
		if ((extra_s & 1) && ((uint16_t)sreg != sreg) && ((int32_t)(int16_t)(uint16_t)sreg != (int32_t)sreg))
			execute_exception(c, TRAPNO_RANGE_ERROR);
		break;
	case 3:
		switch (extra_s & 3) {
		case 0: // STW.D
			WRITE_W(dreg + (extra_s & ~1u), sreg);
			break;
		case 1: { // STD.D
			const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
			const uint32_t sregf = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[srcf_code];
			extra_s &= ~1u;
			WRITE_W(dreg + extra_s, sreg);
			WRITE_W(dreg + extra_s + 4, sregf);
			ICOUNT -= (int32_t)CC1; // extra cycle
			break;
		}
		case 2: // STW.IOD
			IO_WRITE_W(dreg + (extra_s & ~3u), sreg);
			break;
		case 3: { // STD.IOD
			const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
			const uint32_t sregf = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[srcf_code];
			extra_s &= ~3u;
			IO_WRITE_W(dreg + extra_s, sreg);
			IO_WRITE_W(dreg + extra_s + (1 << 13), sregf);
			ICOUNT -= (int32_t)CC1; // extra cycle
			break;
		}
		}
		break;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_stxx2(e132xs_t *c, const int DG, const int SG)
{
	uint32_t sub_type;
	const uint32_t extra_s = decode_dis(c, &sub_type);
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	uint32_t *const dr = &REGS(DG)[dst_code];
	const uint32_t dreg = *dr;
	if (DG && dst_code <= SR_REGISTER) {
		ICOUNT -= (int32_t)CC1;
		return;
	}
	if (!dreg) {
		switch (sub_type) {
		case 0: case 1: *dr += extra_s; break;
		case 2: *dr += extra_s & ~1u; break;
		case 3: *dr += extra_s & ~3u; break;
		}
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	int range_error;
	switch (sub_type) {
	case 0: // STBS.N
		WRITE_B(dreg, (uint8_t)sreg);
		range_error = ((uint8_t)sreg != sreg) && ((int32_t)(int8_t)(uint8_t)sreg != (int32_t)sreg);
		*dr += extra_s;
		if (range_error)
			execute_exception(c, TRAPNO_RANGE_ERROR);
		break;
	case 1: // STBU.N
		WRITE_B(dreg, (uint8_t)sreg);
		*dr += extra_s;
		break;
	case 2: // STHS.N, STHU.N
		WRITE_HW(dreg, (uint16_t)sreg);
		range_error = (extra_s & 1) && ((uint16_t)sreg != sreg) && ((int32_t)(int16_t)(uint16_t)sreg != (int32_t)sreg);
		*dr += extra_s & ~1u;
		if (range_error)
			execute_exception(c, TRAPNO_RANGE_ERROR);
		break;
	case 3:
		switch (extra_s & 3) {
		case 0: // STW.N
			WRITE_W(dreg, sreg);
			*dr += extra_s;
			break;
		case 1: { // STD.N
			WRITE_W(dreg, sreg);
			*dr += extra_s & ~1u;
			const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
			const uint32_t sregf = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[srcf_code];
			WRITE_W(dreg + 4, sregf);
			ICOUNT -= (int32_t)CC1; // extra cycle
			break;
		}
		case 2: // Reserved
			break;
		case 3: // STW.S
			if (dreg < SP)
				WRITE_W(dreg, sreg);
			else
				c->l[(dreg & 0xfc) >> 2] = sreg;
			*dr += (extra_s & ~3u);
			ICOUNT -= (int32_t)CC2; // extra cycles
			break;
		}
		break;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_shri(e132xs_t *c, const int HI, const int DG)
{
	check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	uint32_t val = REGS(DG)[dst_code];
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	const uint32_t n = HI ? HI_N_VALUE : LO_N_VALUE;
	if (HI || n)
		SR |= (val >> (n - 1)) & 1;
	val >>= n;
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(val);
	if (DG)
		set_global_register(c, dst_code, val);
	else
		c->l[dst_code] = val;
	ICOUNT -= (int32_t)CC1;
}

FI void op_sari(e132xs_t *c, const int HI, const int DG)
{
	check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const uint32_t n = HI ? HI_N_VALUE : LO_N_VALUE;
	uint32_t val = REGS(DG)[dst_code];
	SR &= ~(C_MASK | Z_MASK | N_MASK);
	if (HI || n) {
		SR |= (val >> (n - 1)) & 1;
		val = (uint32_t)((int32_t)val >> n);
	}
	if (val == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(val);
	if (DG)
		set_global_register(c, dst_code, val);
	else
		c->l[dst_code] = val;
	ICOUNT -= (int32_t)CC1;
}

FI void op_shli(e132xs_t *c, const int HI, const int DG)
{
	check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const uint32_t n = HI ? HI_N_VALUE : LO_N_VALUE;
	if (DG) {
		uint32_t v = c->g[dst_code];
		shl_common(c, &v, n);
		set_global_register(c, dst_code, v);
	} else {
		shl_common(c, &c->l[dst_code], n);
	}
	ICOUNT -= (int32_t)CC1;
}

static void op_mulsu(e132xs_t *c, const int DG, const int SG, const int SIGNED)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	const uint32_t dstf_code = DG ? (dst_code + 1) : ((dst_code + 1) & 0x3f);
	if ((SG && src_code < 2) || (DG && dst_code < 2))
		return;
	const uint32_t dreg = REGS(DG)[dst_code];
	const uint32_t sreg = REGS(SG)[src_code];
	const uint64_t double_word = SIGNED ? (uint64_t)((int64_t)(int32_t)sreg * (int32_t)dreg)
	                                    : (uint64_t)sreg * dreg;
	SR &= ~(Z_MASK | N_MASK);
	if (double_word == 0)
		SR |= Z_MASK;
	SR |= SIGN64_TO_N(double_word);
	set_double_word(c, DG, dst_code, dstf_code, double_word);
	ICOUNT -= (int32_t)c->cc6;
	if (SIGNED && ((int32_t)sreg >= -0x8000 && (int32_t)sreg <= 0x7fff) && ((int32_t)dreg >= -0x8000 && (int32_t)dreg <= 0x7fff))
		ICOUNT += (int32_t)CC2;
	else if (!SIGNED && sreg <= 0xffff && dreg <= 0xffff)
		ICOUNT += (int32_t)CC2;
}

FI void op_set(e132xs_t *c, const int HI, const int DG)
{
	static const uint32_t mask[16] = { 0, 0, 0, 0, (N_MASK | Z_MASK), (N_MASK | Z_MASK), N_MASK, N_MASK,
		(C_MASK | Z_MASK), (C_MASK | Z_MASK), C_MASK, C_MASK, Z_MASK, Z_MASK, V_MASK, V_MASK };
	check_delay_pc(c);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + GET_FP) & 0x3f);
	const uint32_t n = LO_N_VALUE;
	if (DG && dst_code < 2) {
		ICOUNT -= (int32_t)CC1;
		return;
	}
	uint32_t *const dr = &REGS(DG)[dst_code];
	if (HI) {
		if (n >= 4 || n == 2) {
			// set: 0xffffffff for even n >= 4; unset: 0xffffffff for n == 2 and odd n
			if (SR & mask[n])
				*dr = (n >= 4 && !(n & 1)) ? 0xffffffffu : 0;
			else
				*dr = (n == 2 || (n >= 5 && (n & 1))) ? 0xffffffffu : 0;
		}
	} else {
		if (n == 0) {
			*dr = (SP & 0xfffffe00u) | (GET_FP << 2) | (((SP & 0x100) && ((SR >> 31) == 0)) ? 1 : 0);
		} else if (n >= 2) {
			if (SR & mask[n])
				*dr = (n >= 4 && !(n & 1)) ? 1 : 0;
			else
				*dr = (n == 2 || (n >= 5 && (n & 1))) ? 1 : 0;
		}
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_mul(e132xs_t *c, const int DG, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = DG ? DST_CODE : ((DST_CODE + fp) & 0x3f);
	if ((SG && src_code < 2) || (DG && dst_code < 2))
		return;
	const uint32_t dreg = REGS(DG)[dst_code];
	const uint32_t sreg = REGS(SG)[src_code];
	const uint32_t result = sreg * dreg;
	SR &= ~(Z_MASK | N_MASK);
	if (result == 0)
		SR |= Z_MASK;
	SR |= SIGN_TO_N(result);
	REGS(DG)[dst_code] = result;
	if (((int32_t)sreg < -0x8000) || ((int32_t)sreg > 0x7fff) || ((int32_t)dreg < -0x8000) || ((int32_t)dreg > 0x7fff))
		ICOUNT -= (int32_t)(5u << c->clck_scale);
	else
		ICOUNT -= (int32_t)(3u << c->clck_scale);
}

static inline int32_t get_lhs(uint32_t v) { return (int16_t)(uint16_t)(v & 0xffff); }
static inline int32_t get_rhs(uint32_t v) { return (int16_t)(uint16_t)(v >> 16); }

static void op_extend(e132xs_t *c)
{
	c->instruction_length = (2 << 19);
	const uint32_t func = pr16(c, PC);
	PC += 2;
	check_delay_pc(c);
	//TODO: add locks, overflow error and other things
	const uint32_t fp = GET_FP;
	const uint32_t vals = c->l[(SRC_CODE + fp) & 0x3f];
	const uint32_t vald = c->l[(DST_CODE + fp) & 0x3f];
	uint32_t *const g = c->g;
	switch (func) {
	case EMUL:
	case EMUL_N:   // used in "N" type cpu
		g[15] = vals * vald;
		break;
	case EMULU:
		set_double_word(c, 1, 14, 15, (uint64_t)vals * vald);
		break;
	case EMULS:
		set_double_word(c, 1, 14, 15, (uint64_t)((int64_t)(int32_t)vals * (int32_t)vald));
		break;
	case EMAC:
		g[15] += vals * vald;
		break;
	case EMACD:
		set_double_word(c, 1, 14, 15, get_double_word(c, 1, 14, 15) + (uint64_t)((int64_t)(int32_t)vals * (int32_t)vald));
		break;
	case EMSUB:
		g[15] -= vals * vald;
		break;
	case EMSUBD:
		set_double_word(c, 1, 14, 15, get_double_word(c, 1, 14, 15) - (uint64_t)((int64_t)(int32_t)vals * (int32_t)vald));
		break;
	case EHMAC:
		g[15] = g[15] + (uint32_t)(get_lhs(vald) * get_lhs(vals)) + (uint32_t)(get_rhs(vald) * get_rhs(vals));
		break;
	case EHMACD: {
		const int64_t result = (int64_t)get_double_word(c, 1, 14, 15) + (int64_t)(get_lhs(vald) * get_lhs(vals)) +
		                       (int64_t)(get_rhs(vald) * get_rhs(vals));
		set_double_word(c, 1, 14, 15, (uint64_t)result);
		break;
	}
	case EHCMULD:
		g[14] = (uint32_t)((int64_t)get_lhs(vald) * get_lhs(vals) - (int64_t)get_rhs(vald) * get_rhs(vals));
		g[15] = (uint32_t)((int64_t)get_lhs(vald) * get_rhs(vals) + (int64_t)get_rhs(vald) * get_lhs(vals));
		break;
	case EHCMACD:
		g[14] += (uint32_t)((int64_t)get_lhs(vald) * get_lhs(vals) - (int64_t)get_rhs(vald) * get_rhs(vals));
		g[15] += (uint32_t)((int64_t)get_lhs(vald) * get_rhs(vals) + (int64_t)get_rhs(vald) * get_lhs(vals));
		break;
	case EHCSUMD: {
		const uint32_t r14 = g[14], r15 = g[15];
		g[14] = (((vals >> 16) + r14) << 16) | (((vals & 0xffff) + r15) & 0xffff);
		g[15] = (((vals >> 16) - r14) << 16) | (((vals & 0xffff) - r15) & 0xffff);
		break;
	}
	case EHCFFTD: {
		const uint32_t r14 = g[14], r15 = g[15];
		g[14] = (((((vals & 0xffff0000u) >> 16) + (r14 >> 15)) << 16) & 0xffff0000u) | (((vals & 0xffff) + (r15 >> 15)) & 0xffff);
		g[15] = (((((vals & 0xffff0000u) >> 16) - (r14 >> 15)) << 16) & 0xffff0000u) | (((vals & 0xffff) - (r15 >> 15)) & 0xffff);
		break;
	}
	case EHCFFTSD: {
		const uint32_t r14 = g[14], r15 = g[15];
		g[14] = ((((((vals & 0xffff0000u) >> 16) + (r14 >> 15)) >> 1) << 16) & 0xffff0000u) |
		        (((((vals & 0xffff) + (r15 >> 15)) >> 1) & 0xffff));
		g[15] = ((((((vals & 0xffff0000u) >> 16) - (r14 >> 15)) >> 1) << 16) & 0xffff0000u) |
		        (((((vals & 0xffff) - (r15 >> 15)) >> 1) & 0xffff));
		break;
	}
	default:
		break;
	}
	ICOUNT -= (int32_t)CC1; // TODO: with the latency it can change
}

FI void op_ldwr(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t dreg = c->l[(DST_CODE + fp) & 0x3f];
	if (!dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	if (SG)
		set_global_register(c, SRC_CODE, READ_W(dreg));
	else
		c->l[(SRC_CODE + fp) & 0x3f] = READ_W(dreg);
	ICOUNT -= (int32_t)CC1;
}

FI void op_lddr(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dreg = c->l[(DST_CODE + fp) & 0x3f];
	if (!dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	if (SG) {
		set_global_register(c, src_code, READ_W(dreg));
		set_global_register(c, src_code + 1, READ_W(dreg + 4));
	} else {
		c->l[src_code] = READ_W(dreg);
		c->l[(src_code + 1) & 0x3f] = READ_W(dreg + 4);
	}
	ICOUNT -= (int32_t)CC2;
}

FI void op_ldwp(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t dreg = c->l[dst_code];
	if (!dreg) {
		c->l[dst_code] = dreg + 4;
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	if (SG) {
		set_global_register(c, SRC_CODE, READ_W(dreg));
		c->l[dst_code] = dreg + 4;
	} else {
		const uint32_t src_code = (SRC_CODE + fp) & 0x3f;
		c->l[src_code] = READ_W(dreg);
		// post increment the destination register if it's different from the source one (needed by Hidden Catch)
		if (src_code != dst_code)
			c->l[dst_code] = dreg + 4;
	}
	ICOUNT -= (int32_t)CC1;
}

FI void op_lddp(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t dreg = c->l[dst_code];
	if (!dreg) {
		c->l[dst_code] = dreg + 8;
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	if (SG) {
		set_global_register(c, src_code, READ_W(dreg));
		set_global_register(c, src_code + 1, READ_W(dreg + 4));
		c->l[dst_code] = dreg + 8;
	} else {
		const uint32_t srcf_code = (src_code + 1) & 0x3f;
		c->l[src_code] = READ_W(dreg);
		c->l[srcf_code] = READ_W(dreg + 4);
		// post increment the destination register if it's different from the source one and the "next source" one
		if (src_code != dst_code && srcf_code != dst_code)
			c->l[dst_code] = dreg + 8;
	}
	ICOUNT -= (int32_t)CC2;
}

FI void op_stwr(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	const uint32_t dreg = c->l[(DST_CODE + fp) & 0x3f];
	if (!dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	WRITE_W(dreg, sreg);
	ICOUNT -= (int32_t)CC1;
}

FI void op_stdr(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t srcf_code = SG ? (SRC_CODE + 1) : ((src_code + 1) & 0x3f);
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	const uint32_t sregf = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[srcf_code];
	const uint32_t dreg = c->l[(DST_CODE + GET_FP) & 0x3f];
	if (!dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	WRITE_W(dreg, sreg);
	WRITE_W(dreg + 4, sregf);
	ICOUNT -= (int32_t)CC2;
}

FI void op_stwp(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t dreg = c->l[dst_code];
	c->l[dst_code] = dreg + 4;
	if (!dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	WRITE_W(dreg, sreg);
	ICOUNT -= (int32_t)CC1;
}

FI void op_stdp(e132xs_t *c, const int SG)
{
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	const uint32_t srcf_code = SG ? (src_code + 1) : ((src_code + 1) & 0x3f);
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	const uint32_t dst_code = (DST_CODE + fp) & 0x3f;
	const uint32_t dreg = c->l[dst_code];
	c->l[dst_code] = dreg + 8;
	if (!dreg) {
		execute_exception(c, TRAPNO_POINTER_ERROR);
		return;
	}
	WRITE_W(dreg, sreg);
	const uint32_t sregf = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[srcf_code];
	WRITE_W(dreg + 4, sregf);
	ICOUNT -= (int32_t)CC2;
}

static const uint32_t s_condition_masks[6] = { V_MASK, Z_MASK, C_MASK, C_MASK | Z_MASK, N_MASK, N_MASK | Z_MASK };

FI void op_db(e132xs_t *c, const int cond, const int set)
{
	const int taken = set ? (SR & s_condition_masks[cond]) != 0 : !(SR & s_condition_masks[cond]);
	if (!c->delay_slot) {
		c->delay_slot_taken = 0;
		if (taken) {
			const int32_t offset = decode_pcrel(c);
			c->delay_slot = 1;
			c->delay_pc = PC + (uint32_t)offset;
			c->intblock = 2;
			ICOUNT -= (int32_t)CC2;
		} else {
			ignore_pcrel(c);
			ICOUNT -= (int32_t)CC1;
		}
	} else {
		c->delay_slot = 0;
		c->delay_slot_taken = 1;
		if (taken) {
			const int32_t offset = decode_pcrel(c);
			PC = c->delay_pc + (uint32_t)offset;
			SR &= ~M_MASK;
			ICOUNT -= (int32_t)CC2;
		} else {
			ignore_pcrel(c);
			PC = c->delay_pc;
			ICOUNT -= (int32_t)CC1;
		}
	}
}

static void op_dbr(e132xs_t *c)
{
	const int32_t offset = decode_pcrel(c);
	if (!c->delay_slot) {
		c->delay_pc = PC + (uint32_t)offset;
		c->delay_slot = 1;
		c->delay_slot_taken = 0;
		c->intblock = 2;
	} else {
		c->delay_slot = 0;
		c->delay_slot_taken = 1;
		PC = c->delay_pc + (uint32_t)offset;
		SR &= ~M_MASK;
	}
	ICOUNT -= (int32_t)CC2;
}

static void op_frame(e132xs_t *c)
{
	check_delay_pc(c);
	const uint8_t realfp = (uint8_t)(GET_FP - SRC_CODE);
	const uint32_t dst_code = DST_CODE;
	SET_FP(realfp);
	SET_FL(dst_code);
	SR &= ~M_MASK;
	int difference = sext7(((SP & 0x1fc) >> 2) + (64 - 10) - (realfp + GET_FL));
	if (difference < 0) {   // else it's finished
		const int tmp_flag = SP >= UB;
		do {
			WRITE_W(SP, c->l[(SP & 0xfc) >> 2]);
			SP += 4;
			difference++;
		} while (difference < 0);
		if (tmp_flag)
			execute_exception(c, TRAPNO_FRAME_ERROR);
	}
	// TODO: More than 1 cycle!
	ICOUNT -= (int32_t)CC1;
}

FI void op_call(e132xs_t *c, const int SG)
{
	const uint16_t imm_1 = pr16(c, PC);
	PC += 2;
	uint32_t extra_s;
	if (imm_1 & 0x8000) {
		const uint16_t imm_2 = pr16(c, PC);
		PC += 2;
		SET_ILC(3 << 19);
		c->instruction_length = (3 << 19);
		extra_s = imm_2;
		extra_s |= ((uint32_t)(imm_1 & 0x3fff) << 16);
		if (imm_1 & 0x4000)
			extra_s |= 0xc0000000u;
	} else {
		extra_s = imm_1 & 0x3fff;
		SET_ILC(2 << 19);
		c->instruction_length = (2 << 19);
		if (imm_1 & 0x4000)
			extra_s |= 0xffffc000u;
	}
	check_delay_pc(c);
	const uint32_t fp = GET_FP;
	const uint32_t src_code = SG ? SRC_CODE : ((SRC_CODE + fp) & 0x3f);
	uint32_t dst_code = DST_CODE;
	const uint32_t sreg = (SG && src_code == SR_REGISTER) ? 0 : REGS(SG)[src_code];
	if (!DST_CODE)
		dst_code = 16;
	const uint32_t dreg_index = dst_code + fp;
	c->l[dreg_index & 0x3f] = (PC & ~1u) | GET_S;
	c->l[(dreg_index + 1) & 0x3f] = SR;
	SET_FP(fp + dst_code);
	SET_FL(6);   // default value for call
	SR &= ~M_MASK;
	PC = (extra_s & ~1u) + sreg;
	c->intblock = 2;
	// TODO: More than 1 cycle!
	ICOUNT -= (int32_t)CC1;
}

FI void op_br(e132xs_t *c)
{
	const int32_t offset = decode_pcrel(c);
	check_delay_pc(c);
	PC += (uint32_t)offset;
	SR &= ~M_MASK;
	ICOUNT -= (int32_t)CC2;
}

FI void op_b(e132xs_t *c, const int cond, const int set)
{
	if (((SR & s_condition_masks[cond]) != 0) == (set != 0)) {
		op_br(c);
	} else {
		ignore_pcrel(c);
		check_delay_pc(c);
		ICOUNT -= (int32_t)CC1;
	}
}

static void op_trap(e132xs_t *c)
{
	static const uint32_t conditions[16] = {
		0, 0, 0, 0, N_MASK | Z_MASK, N_MASK | Z_MASK, N_MASK, N_MASK, C_MASK | Z_MASK, C_MASK | Z_MASK, C_MASK, C_MASK,
		Z_MASK, Z_MASK, V_MASK, 0 };
	static const uint8_t trap_if_set[16] = { 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0, 1, 0 };
	ICOUNT -= (int32_t)CC1;
	check_delay_pc(c);
	const uint32_t trapno = (OP & 0xfc) >> 2;
	const uint32_t code = ((OP & 0x300) >> 6) | (OP & 0x03);
	if (trap_if_set[code]) {
		if (SR & conditions[code])
			execute_trap(c, trapno);
	} else {
		if (!(SR & conditions[code]))
			execute_trap(c, trapno);
	}
}

// ---------------------------------------------------------------- copy loops

// 1 when check_interrupts would take an interrupt now (its tests without the action)
static inline int irq_would_fire(const e132xs_t *c)
{
	const uint32_t isr = c->g[ISR_REGISTER], fcr = c->g[FCR_REGISTER];
	if (GET_L || !(c->timer_int_pending | (isr & 0x7f)))
		return 0;
	if (c->timer_int_pending && !(fcr & 0x00800000u))
		return 1;
	return ((isr & 0x40) && (fcr & 0x00000500) == 0x00000400) || ((isr & 0x01) && !(fcr & 0x10000000u)) ||
	       ((isr & 0x02) && !(fcr & 0x20000000u)) || ((isr & 0x04) && !(fcr & 0x40000000u)) ||
	       ((isr & 0x08) && !(fcr & 0x80000000u)) || ((isr & 0x10) && (fcr & 0x00000005) == 0x00000004) ||
	       ((isr & 0x20) && (fcr & 0x00000050) == 0x00000040);
}

// how many of n rounds keep a pointer at a, stepping inc a round, inside a's 64 KB page and not 0
static inline uint32_t fl_page_rounds(uint32_t a, uint32_t inc, uint32_t n)
{
	if (!a)
		return 0;
	const int32_t s = (int32_t)inc;
	if (!s)
		return n;
	uint32_t room;   // (the rounds after the first)
	if (s > 0) {
		const uint32_t d = (a | 0xffffu) - a;
		room = !(inc & (inc - 1)) ? d >> __builtin_ctz(inc) : d / inc;
	} else {
		uint32_t lo = a & ~0xffffu;
		if (!lo)
			lo = 1;
		const uint32_t d = a - lo, m = (uint32_t)-s;
		room = !(m & (m - 1)) ? d >> __builtin_ctz(m) : d / m;
	}
	return room < n ? room + 1 : n;
}

enum { FL_LDWP, FL_LDBS, FL_LDBU, FL_LDHU, FL_LDHS, FL_LDW, FL_LDD };   // the loads (LDD.N: loop_fast2 only)
enum { FL_STWP, FL_STBU, FL_STHU, FL_STW, FL_STD };                    // the stores (STD.N: loop_fast2 only)

// A word store into an e132xs_map_skip15 page (q15), branchless: the halves whose bit 15 is set are kept
static inline __attribute__((always_inline)) void lf_stq(uint32_t *d, uint32_t v)
{
	const uint32_t keep = ((v >> 15) & 0x00010001u) * 0xffffu;   // (0xffff in each half whose bit 15 is set)
	*d = (*d & keep) | (v & ~keep);
}

// n words copied into a q15 page as lf_stq stores them one by one, from the first (the ranges may meet only with d
// at or below s: a word read is never one written before it)
static inline void lf_q15_copy(uint32_t *d, const uint32_t *s, uint32_t n)
{
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	// (the lines of both asked for at once first, and further ahead as it goes: the sprites' source mostly not in the
	// cache, each line's wait otherwise one after another)
	for (uint32_t i = 0; i < n && i < 64; i += 8) {
		__builtin_prefetch(s + i);
		__builtin_prefetch(d + i, 1);
	}
	if ((uintptr_t)d <= (uintptr_t)s || (uintptr_t)d >= (uintptr_t)(s + n))   // (else one by one)
		for (; n >= 4; n -= 4, d += 4, s += 4) {   // (a halfword lane kept where the source's has bit 15 set)
			if (!((uintptr_t)s & 31)) {
				__builtin_prefetch(s + 64);
				__builtin_prefetch(d + 64, 1);
			}
			const uint16x8_t v = vreinterpretq_u16_u32(vld1q_u32(s));
			const uint16x8_t m = vreinterpretq_u16_s16(vshrq_n_s16(vreinterpretq_s16_u16(v), 15));
			vst1q_u32(d, vreinterpretq_u32_u16(vbslq_u16(m, vreinterpretq_u16_u32(vld1q_u32(d)), v)));
		}
#endif
	for (; n; n--)
		lf_stq(d++, *s++);
}

// n words of halfwords copied from a source one halfword past a word (s: the word holding the halfword before the
// first and the first, s[n] read too) to a word-aligned destination, as one halfword store at a time would (q15: those
// with bit 15 set not stored); the ranges apart. Guest halfwords g(i): s[j] holds g(2j - 1) high, g(2j) low; d[k]
// gets g(2k) high, g(2k + 1) low (s[k] << 16 | s[k + 1] >> 16)
static int s_noodd;   // (E1_NOF2ODD=1: such copies a halfword at a time, as before)
static inline void lf_copy_odd(uint32_t *d, const uint32_t *s, uint32_t n, int q15)
{
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	for (uint32_t i = 0; i < n && i < 64; i += 8) {
		__builtin_prefetch(s + i);
		if (q15)
			__builtin_prefetch(d + i, 1);
	}
	for (; n >= 4; n -= 4, d += 4, s += 4) {
		if (!((uintptr_t)s & 31)) {
			__builtin_prefetch(s + 64);
			if (q15)
				__builtin_prefetch(d + 64, 1);
		}
		const uint32x4_t v = vsriq_n_u32(vshlq_n_u32(vld1q_u32(s), 16), vld1q_u32(s + 1), 16);
		if (!q15)
			vst1q_u32(d, v);
		else {
			const uint16x8_t h = vreinterpretq_u16_u32(v);
			const uint16x8_t m = vreinterpretq_u16_s16(vshrq_n_s16(vreinterpretq_s16_u16(h), 15));
			vst1q_u32(d, vreinterpretq_u32_u16(vbslq_u16(m, vreinterpretq_u16_u32(vld1q_u32(d)), h)));
		}
	}
#endif
	for (; n; n--, d++, s++) {
		const uint32_t v = s[0] << 16 | s[1] >> 16;
		if (q15)
			lf_stq(d, v);
		else
			*d = v;
	}
}

// n rounds of loop_fast's copy (store v, load the next) with the load kind L, store kind S and page kind q15 fixed
// (inlined per combination: the per-round kind switches become none); returns the last loaded value
static inline __attribute__((always_inline)) uint32_t lf_pix(int L, int S, int q15, const uint8_t *rb, uint32_t rm,
	uint8_t *wb, uint32_t wm, uint32_t *lpp, uint32_t *spp, uint32_t n, uint32_t ld_inc, uint32_t st_step, uint32_t v,
	uint32_t sconst, int sis)
{
	uint32_t lp = *lpp, sp = *spp;
	for (uint32_t i = 0; i < n; i++) {
		const uint32_t sreg = sis ? v : sconst;
		switch (S) {
		case FL_STBU: wb[(sp & wm) ^ 3] = (uint8_t)sreg; break;
		case FL_STHU:
			if (!q15)
				*(uint16_t *)(wb + ((sp & ~1u & wm) ^ 2)) = (uint16_t)sreg;
			else {
				uint16_t *d = (uint16_t *)(wb + ((sp & ~1u & wm) ^ 2));
				const uint16_t o = *d;
				*d = (sreg & 0x8000) ? o : (uint16_t)sreg;
			}
			break;
		default:
			if (!q15)
				*(uint32_t *)(wb + (sp & ~3u & wm)) = sreg;
			else
				lf_stq((uint32_t *)(wb + (sp & ~3u & wm)), sreg);
			break;
		}
		sp += st_step;
		switch (L) {
		case FL_LDW: v = *(const uint32_t *)(rb + (lp & ~3u & rm)); break;
		case FL_LDBS: v = (uint32_t)(int32_t)(int8_t)rb[(lp & rm) ^ 3]; break;
		case FL_LDBU: v = rb[(lp & rm) ^ 3]; break;
		case FL_LDHS: v = (uint32_t)(int32_t)(int16_t)*(const uint16_t *)(rb + ((lp & ~1u & rm) ^ 2)); break;
		default: v = *(const uint16_t *)(rb + ((lp & ~1u & rm) ^ 2)); break;
		}
		lp += ld_inc;
	}
	*lpp = lp;
	*spp = sp;
	return v;
}

// n rounds of a word copy with both pointers stepping 4 (LDW.P / STW.P: the usual blit) when the n words on each side
// lie in one piece of host memory apart from each other: store v, then the words in a row (memcpy, or the q15 stores
// without a branch); returns 0 (nothing done) when they do not
static int lf_wcopy(uint8_t *wb, uint32_t wm, const uint8_t *rb, uint32_t rm, uint32_t sp, uint32_t lp, uint32_t n,
	int q15, uint32_t *vp)
{
	const uint32_t ws = sp & ~3u & wm, rs = lp & ~3u & rm;
	const uint32_t span = 4 * (n - 1);
	if (((sp + span) & ~3u & wm) != ws + span || ((lp + span) & ~3u & rm) != rs + span)
		return 0;
	uint32_t *d = (uint32_t *)(wb + ws);
	const uint32_t *s = (const uint32_t *)(rb + rs);
	if ((const uint8_t *)(d + n) > (const uint8_t *)s && (const uint8_t *)(s + n) > (const uint8_t *)d)
		return 0;   // (the ranges meet: the rounds' order matters)
	const uint32_t v = *vp;
	if (!q15) {
		d[0] = v;
		memcpy(d + 1, s, span);
	} else {
		lf_stq(d, v);
		lf_q15_copy(d + 1, s, n - 1);
	}
	*vp = s[n - 1];
	return 1;
}

// n rounds of a halfword copy (LDHU.N / STHU.N, both pointers stepping 2: a 16-bit pixel row) when both sides start on
// a word and lie in one piece of host memory apart from each other. The host stores the halfword pairs swapped, so the
// row's words are a funnel of the source words: dest word k = (source word k-1) << 16 | (source word k) >> 16.
// Returns 0 (nothing done) when it does not apply
static int lf_hcopy(uint8_t *wb, uint32_t wm, const uint8_t *rb, uint32_t rm, uint32_t sp, uint32_t lp, uint32_t n,
	int q15, uint32_t *vp)
{
	const uint32_t ws = sp & ~1u & wm, rs = lp & ~1u & rm;
	const uint32_t span = 2 * (n - 1);
	if ((ws | rs) & 3 || ((sp + span) & ~1u & wm) != ws + span || ((lp + span) & ~1u & rm) != rs + span)
		return 0;
	uint32_t *d = (uint32_t *)(wb + ws);
	const uint32_t *s = (const uint32_t *)(rb + rs);
	if ((const uint8_t *)d + 2 * n > (const uint8_t *)s && (const uint8_t *)s + 2 * n > (const uint8_t *)d)
		return 0;   // (the ranges meet: the rounds' order matters)
	uint32_t prev = *vp << 16;   // (the halfword of the store before the row's first load)
	const uint32_t half = n >> 1;
	if (!q15)
		for (uint32_t k = 0; k < half; k++) {
			d[k] = prev | (s[k] >> 16);
			prev = s[k] << 16;
		}
	else
		for (uint32_t k = 0; k < half; k++) {
			lf_stq(d + k, prev | (s[k] >> 16));
			prev = s[k] << 16;
		}
	if (n & 1) {   // (the last round stores the high half of the next word)
		uint16_t *const h = (uint16_t *)(d + half) + 1;
		const uint16_t x = (uint16_t)(prev >> 16);
		if (!q15 || !(x & 0x8000))
			*h = x;
	}
	const uint32_t w = s[(n - 1) >> 1];
	*vp = (n & 1) ? w >> 16 : w & 0xffffu;
	return 1;
}

// The copy loops the Eolith games spend most of their time in (their library's blits), a DBNE back over a load and
// an ADDI of the count, the store in the delay slot:
//     T: LDW.P Ls, Ld         (or LDBS/LDBU/LDHU/LDHS/LDW.N Ls, Ld, dis: local registers, a 12-bit displacement)
//        ADDI Lc, imm         (a one-word immediate)
//     A: DBNE T
//        STW.P Ls', Ld'       (or STBU/STHU/STW.N Ls', Ld', dis)
// run an iteration at a time with each instruction's effects, cycles and interrupt checks as the interpreter makes
// them, without its per-instruction bookkeeping. Called right after the DBNE at A was taken (its delay slot next).
// It leaves at an instruction boundary (the state as after the last instruction it ran, instruction_length that
// one's) whenever the interpreter has to go on: the cycles run out, an interrupt would be taken, a pointer is 0 (the
// exception), a handler aborted the slice, or the count reached 0 (the DBNE falls through).
static void loop_fast(e132xs_t *c)
{
	const uint32_t A = PC - 2, T = c->delay_pc;
	const uint32_t body = A - T;
	if (body != 4 && body != 6)
		return;
	const uint32_t fp = GET_FP;
	// the load at T
	const uint32_t w0 = pr16(c, T);
	int ld;
	uint32_t ld_inc = 4, ld_len;
	if (body == 4 && (w0 >> 8) == 0xd5) {
		ld = FL_LDWP;
		ld_len = 1;
	} else if (body == 6 && (w0 >> 8) == 0x97) {
		const uint32_t w1 = pr16(c, T + 2);
		if (w1 & 0x8000)
			return;
		uint32_t extra = w1 & 0xfff;
		if (w1 & 0x4000)
			extra |= 0xfffff000u;
		switch ((w1 >> 12) & 3) {
		case 0: ld = FL_LDBS; ld_inc = extra; break;
		case 1: ld = FL_LDBU; ld_inc = extra; break;
		case 2: ld = (extra & 1) ? FL_LDHS : FL_LDHU; ld_inc = extra & ~1u; break;
		default:
			if (extra & 3)
				return;
			ld = FL_LDW;
			ld_inc = extra;
			break;
		}
		ld_len = 2;
	} else {
		return;
	}
	const uint32_t ldd = (((w0 & 0xf0) >> 4) + fp) & 0x3f, lds = ((w0 & 0x0f) + fp) & 0x3f;
	// the ADDI at A - 2
	const uint32_t wa = pr16(c, A - 2);
	uint32_t imm;
	if ((wa >> 8) == 0x6a && (wa & 0x0f))
		imm = wa & 0x0f;
	else if ((wa >> 8) == 0x6b && ((wa & 0x0f) == 0 || (wa & 0x0f) >= 4))
		imm = (uint32_t)s_immediate_values[wa & 0x0f];
	else
		return;
	const uint32_t cnt = (((wa & 0xf0) >> 4) + fp) & 0x3f;
	// the store in the delay slot
	const uint32_t ws = pr16(c, A + 2);
	int st;
	uint32_t st_inc = 4, st_len;
	if ((ws >> 8) == 0xdd) {
		st = FL_STWP;
		st_len = 1;
	} else if ((ws >> 8) == 0x9f) {
		const uint32_t w1 = pr16(c, A + 4);
		if (w1 & 0x8000)
			return;
		uint32_t extra = w1 & 0xfff;
		if (w1 & 0x4000)
			extra |= 0xfffff000u;
		switch ((w1 >> 12) & 3) {
		case 1: st = FL_STBU; st_inc = extra; break;
		case 2:
			if (extra & 1)
				return;   // (STHS: a range check)
			st = FL_STHU;
			st_inc = extra;
			break;
		case 3:
			if (extra & 3)
				return;
			st = FL_STW;
			st_inc = extra;
			break;
		default:
			return;   // (STBS: a range check)
		}
		st_len = 2;
	} else {
		return;
	}
	const uint32_t std_ = (((ws & 0xf0) >> 4) + fp) & 0x3f, sts = ((ws & 0x0f) + fp) & 0x3f;
	const uint32_t c1 = c->cc1, c2 = c->cc2;
	uint32_t *const l = c->l;
	const uint32_t st_delay_pc = A + 2 + 2 * st_len;
	// the loop's state in locals, written back where it leaves; a handler sees the PC and the cycles it would see
	int32_t icount = c->icount;
	uint32_t sr = SR;
	int irq = irq_would_fire(c);   // (changes only through a handler: e132xs_set_input)
	int phase;   // the last instruction run: 0 the DBNE taken, 1 the store, 2 the load, 3 the ADDI, 4 the DBNE not taken
#define FL_HANDLER(pc, call) do { \
		c->icount = icount; \
		PC = (pc); \
		call; \
		icount = c->icount; \
		irq = irq_would_fire(c); \
		aborted = c->abort; \
	} while (0)

	// whole rounds at once when the registers are apart
	const int batch = std_ != ldd && std_ != cnt && std_ != lds && ldd != cnt && ldd != lds &&
	                  cnt != lds && sts != std_ && sts != ldd && sts != cnt;
	const uint32_t per = 3 * c1 + c2, st_step = st == FL_STWP ? 4 : st_inc;

	for (;;) {
		int aborted = 0;
		if (batch && !irq && icount > (int32_t)(2 * per)) {
			// rounds that all run in full: cycles left after each, the DBNE taken (the count not reaching 0), both
			// pointers inside their page (host memory: no handler, nothing can change the interrupt state) and not 0
			uint32_t sp = l[std_], lp = l[ldd], cv = l[cnt];
			uint32_t n = (uint32_t)(icount - 1) / per;
			{   // (the round whose ADDI makes the count 0 falls through: the ones before it)
				const uint32_t step = (int32_t)imm < 0 ? 0u - imm : imm;
				const uint32_t m = (int32_t)imm < 0 ? cv : 0u - cv;   // (0 after k rounds: k * step == m mod 2^32)
				uint32_t k;   // (first k, or past 2^32)
				if (!(step & (step - 1))) {
					const int sh = __builtin_ctz(step);
					k = m && !(m & (step - 1)) ? m >> sh : (0xffffffffu >> sh) + 1;
				} else
					k = m && m % step == 0 ? m / step : 0xffffffffu / step + 1;
				if (k - 1 < n)
					n = k - 1;
			}
			n = fl_page_rounds(sp, st_step, n);
			n = fl_page_rounds(lp, ld_inc, n);
			const e132xs_page *wp = &c->wr[sp >> E132XS_PAGE_SHIFT], *rp = &c->rd[lp >> E132XS_PAGE_SHIFT];
			PGW(c, sp);   // (the rounds stay in sp's page)
			if (!wp->base && c->wq && st != FL_STBU)
				wp = &c->wq[sp >> E132XS_PAGE_SHIFT];   // (bit 15 set: not stored)
			else if (!wp->base)
				n = 0;
			if (n >= 2 && rp->base && wp->base) {
				const int q15 = !c->wr[sp >> E132XS_PAGE_SHIFT].base;
				uint32_t v = l[lds];
				const uint32_t sconst = l[sts];
				const int s_is_v = sts == lds;
				uint8_t *const wb = wp->base, *const rb = rp->base;
				const uint32_t wm = wp->mask, rm = rp->mask;
				if (ld == FL_LDWP && st == FL_STWP && s_is_v && lf_wcopy(wb, wm, rb, rm, sp, lp, n, q15, &v)) {
					sp += 4 * n;
					lp += 4 * n;
				} else if (ld == FL_LDHU && st == FL_STHU && s_is_v && ld_inc == 2 && st_step == 2 &&
				           lf_hcopy(wb, wm, rb, rm, sp, lp, n, q15, &v)) {
					sp += 2 * n;
					lp += 2 * n;
				} else {
#define LF_ST(L) \
					switch (st) { \
					case FL_STBU: v = lf_pix(L, FL_STBU, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, v, sconst, s_is_v); break; \
					case FL_STHU: \
						v = q15 ? lf_pix(L, FL_STHU, 1, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, v, sconst, s_is_v) \
						        : lf_pix(L, FL_STHU, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, v, sconst, s_is_v); \
						break; \
					default: \
						v = q15 ? lf_pix(L, FL_STW, 1, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, v, sconst, s_is_v) \
						        : lf_pix(L, FL_STW, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, v, sconst, s_is_v); \
						break; \
					}
					switch (ld) {
					case FL_LDWP:
					case FL_LDW: LF_ST(FL_LDW) break;
					case FL_LDBS: LF_ST(FL_LDBS) break;
					case FL_LDBU: LF_ST(FL_LDBU) break;
					case FL_LDHS: LF_ST(FL_LDHS) break;
					default: LF_ST(FL_LDHU) break;
					}
#undef LF_ST
				}
				cv += n * imm;
				l[std_] = sp;
				l[lds] = v;
				l[ldd] = lp;
				l[cnt] = cv;
				{   // (the last ADDI's flags)
					const uint32_t dreg = cv - imm;
					const uint64_t tmp = (uint64_t)imm + dreg;
					sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
					sr |= (uint32_t)(tmp >> 32) & 1;
					sr |= (uint32_t)(((imm ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
					sr |= SIGN_TO_N(cv);
				}
				icount -= (int32_t)(n * per);
			}
		}
		// ---- the store (the delay slot: no interrupt check before it)
		if (icount <= 0) {
			phase = 0;
			break;
		}
		const uint32_t sp = l[std_];
		if (!sp) {   // (the pointer error: the interpreter raises it)
			phase = 0;
			break;
		}
		{
			const uint32_t sreg = l[sts];
			const e132xs_page *pg = &c->wr[sp >> E132XS_PAGE_SHIFT];
			PGW(c, sp);
			switch (st) {
			case FL_STWP:
				l[std_] = sp + 4;
				if (pg->base)
					*(uint32_t *)(pg->base + (sp & ~3u & pg->mask)) = sreg;
				else if (c->wq && c->wq[sp >> E132XS_PAGE_SHIFT].base) {
					wq16(&c->wq[sp >> E132XS_PAGE_SHIFT], sp & ~3u, (uint16_t)(sreg >> 16));
					wq16(&c->wq[sp >> E132XS_PAGE_SHIFT], (sp & ~3u) + 2, (uint16_t)sreg);
				} else if (c->write32)
					FL_HANDLER(T, c->write32(c->user, sp & ~3u, sreg));
				break;
			case FL_STBU:
				if (pg->base)
					pg->base[(sp & pg->mask) ^ 3] = (uint8_t)sreg;
				else if (c->write8)
					FL_HANDLER(T, c->write8(c->user, sp, (uint8_t)sreg));
				l[std_] += st_inc;
				break;
			case FL_STHU:
				if (pg->base)
					*(uint16_t *)(pg->base + ((sp & ~1u & pg->mask) ^ 2)) = (uint16_t)sreg;
				else if (c->wq && c->wq[sp >> E132XS_PAGE_SHIFT].base)
					wq16(&c->wq[sp >> E132XS_PAGE_SHIFT], sp & ~1u, (uint16_t)sreg);
				else if (c->write16)
					FL_HANDLER(T, c->write16(c->user, sp & ~1u, (uint16_t)sreg));
				l[std_] += st_inc;
				break;
			default:
				if (pg->base)
					*(uint32_t *)(pg->base + (sp & ~3u & pg->mask)) = sreg;
				else if (c->wq && c->wq[sp >> E132XS_PAGE_SHIFT].base) {
					wq16(&c->wq[sp >> E132XS_PAGE_SHIFT], sp & ~3u, (uint16_t)(sreg >> 16));
					wq16(&c->wq[sp >> E132XS_PAGE_SHIFT], (sp & ~3u) + 2, (uint16_t)sreg);
				} else if (c->write32)
					FL_HANDLER(T, c->write32(c->user, sp & ~3u, sreg));
				l[std_] += st_inc;
				break;
			}
		}
		icount -= (int32_t)c1;
		if (aborted) {
			phase = 1;
			break;
		}
		// ---- the load
		if (icount <= 0 || irq) {
			phase = 1;
			break;
		}
		const uint32_t lp = l[ldd];
		if (!lp) {
			phase = 1;
			break;
		}
		{
			const e132xs_page *pg = &c->rd[lp >> E132XS_PAGE_SHIFT];
			const uint32_t ldpc = T + 2 * ld_len;
			uint32_t v = 0;
			switch (ld) {
			case FL_LDWP:
			case FL_LDW:
				if (pg->base)
					v = *(const uint32_t *)(pg->base + (lp & ~3u & pg->mask));
				else if (c->read32)
					FL_HANDLER(ldpc, v = c->read32(c->user, lp & ~3u));
				break;
			case FL_LDBS:
			case FL_LDBU:
				if (pg->base)
					v = pg->base[(lp & pg->mask) ^ 3];
				else if (c->read8)
					FL_HANDLER(ldpc, v = c->read8(c->user, lp));
				if (ld == FL_LDBS)
					v = (uint32_t)(int32_t)(int8_t)v;
				break;
			default:
				if (pg->base)
					v = *(const uint16_t *)(pg->base + ((lp & ~1u & pg->mask) ^ 2));
				else if (c->read16)
					FL_HANDLER(ldpc, v = c->read16(c->user, lp & ~1u));
				if (ld == FL_LDHS)
					v = (uint32_t)(int32_t)(int16_t)v;
				break;
			}
			l[lds] = v;
			if (lds != ldd)
				l[ldd] = lp + ld_inc;
		}
		icount -= (int32_t)c1;
		if (aborted) {
			phase = 2;
			break;
		}
		// ---- the ADDI
		if (icount <= 0 || irq) {
			phase = 2;
			break;
		}
		{
			const uint32_t dreg = l[cnt];
			const uint64_t tmp = (uint64_t)imm + dreg;
			const uint32_t res = (uint32_t)tmp;
			sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
			sr |= (uint32_t)(tmp >> 32) & 1;
			sr |= (uint32_t)(((imm ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
			if (res == 0)
				sr |= Z_MASK;
			sr |= SIGN_TO_N(res);
			l[cnt] = res;
		}
		icount -= (int32_t)c1;
		// ---- the DBNE (its interrupt check: nothing changed since the ADDI's)
		if (icount <= 0) {
			phase = 3;
			break;
		}
		if (sr & Z_MASK) {   // not taken: the store runs as an instruction of its own
			icount -= (int32_t)c1;
			phase = 4;
			break;
		}
		icount -= (int32_t)c2;
	}
#undef FL_HANDLER
	c->icount = icount;
	SR = sr;
	switch (phase) {
	case 0:   // after the DBNE taken (as op_db left it)
		PC = A + 2;
		c->delay_slot = 1;
		c->delay_pc = T;
		c->delay_slot_taken = 0;
		c->intblock = 2;
		c->instruction_length = 1 << ILC_SHIFT;
		break;
	case 1:   // after the store (check_delay_pc in the delay slot)
		PC = T;
		c->delay_pc = st_delay_pc;
		c->delay_slot = 0;
		c->delay_slot_taken = 1;
		c->intblock = 1;
		c->instruction_length = (int32_t)(st_len << ILC_SHIFT);
		break;
	case 2:   // after the load
	case 3:   // after the ADDI
		PC = phase == 2 ? T + 2 * ld_len : A;
		c->delay_pc = st_delay_pc;
		c->delay_slot = 0;
		c->delay_slot_taken = 0;
		c->intblock = 0;
		c->instruction_length = (int32_t)((phase == 2 ? ld_len : 1) << ILC_SHIFT);
		break;
	default:  // after the DBNE not taken
		PC = A + 2;
		c->delay_pc = st_delay_pc;
		c->delay_slot = 0;
		c->delay_slot_taken = 0;
		c->intblock = 0;
		c->instruction_length = 1 << ILC_SHIFT;
		break;
	}
}

// a load at a as loop_fast takes them (LDW.P, or LDBS / LDBU / LDHU / LDHS / LDW.N with a 12-bit step: locals):
// its words (0 = not one), kind, step and registers
static uint32_t fl_load_at(e132xs_t *c, uint32_t a, uint32_t fp, int *kind, uint32_t *inc, uint32_t *rd, uint32_t *rs)
{
	const uint32_t w0 = pr16(c, a);
	uint32_t len;
	*inc = 4;
	if ((w0 >> 8) == 0xd5) {
		*kind = FL_LDWP;
		len = 1;
	} else if ((w0 >> 8) == 0x97) {
		const uint32_t w1 = pr16(c, a + 2);
		if (w1 & 0x8000)
			return 0;
		uint32_t extra = w1 & 0xfff;
		if (w1 & 0x4000)
			extra |= 0xfffff000u;
		switch ((w1 >> 12) & 3) {
		case 0: *kind = FL_LDBS; *inc = extra; break;
		case 1: *kind = FL_LDBU; *inc = extra; break;
		case 2: *kind = (extra & 1) ? FL_LDHS : FL_LDHU; *inc = extra & ~1u; break;
		default:
			if ((extra & 3) == 1) {   // (LDD.N: a cycle more)
				*kind = FL_LDD;
				*inc = extra & ~1u;
				break;
			}
			if (extra & 3)
				return 0;
			*kind = FL_LDW;
			*inc = extra;
			break;
		}
		len = 2;
	} else
		return 0;
	*rd = (((w0 & 0xf0) >> 4) + fp) & 0x3f;
	*rs = ((w0 & 0x0f) + fp) & 0x3f;
	return len;
}

// a store at a as loop_fast takes them (STW.P, or STBU / STHU / STW.N with a 12-bit step: locals)
static uint32_t fl_store_at(e132xs_t *c, uint32_t a, uint32_t fp, int *kind, uint32_t *inc, uint32_t *rd, uint32_t *rs)
{
	const uint32_t w0 = pr16(c, a);
	uint32_t len;
	*inc = 4;
	if ((w0 >> 8) == 0xdd) {
		*kind = FL_STWP;
		len = 1;
	} else if ((w0 >> 8) == 0x9f) {
		const uint32_t w1 = pr16(c, a + 2);
		if (w1 & 0x8000)
			return 0;
		uint32_t extra = w1 & 0xfff;
		if (w1 & 0x4000)
			extra |= 0xfffff000u;
		switch ((w1 >> 12) & 3) {
		case 1: *kind = FL_STBU; *inc = extra; break;
		case 2:
			if (extra & 1)
				return 0;   // (STHS: a range check)
			*kind = FL_STHU;
			*inc = extra;
			break;
		case 3:
			if ((extra & 3) == 1) {   // (STD.N: a cycle more)
				*kind = FL_STD;
				*inc = extra & ~1u;
				break;
			}
			if (extra & 3)
				return 0;
			*kind = FL_STW;
			*inc = extra;
			break;
		default:
			return 0;   // (STBS: a range check)
		}
		len = 2;
	} else
		return 0;
	*rd = (((w0 & 0xf0) >> 4) + fp) & 0x3f;
	*rs = ((w0 & 0x0f) + fp) & 0x3f;
	return len;
}

// a word store as wr32 makes it into a host page (q15: an e132xs_map_skip15 page)
static inline __attribute__((always_inline)) void fl_st32(uint8_t *wb, uint32_t wm, int q15, uint32_t a, uint32_t v)
{
	a &= ~3u;
	if (!q15)
		*(uint32_t *)(wb + (a & wm)) = v;
	else {
		if (!(v & 0x80000000u))
			*(uint16_t *)(wb + ((a & wm) ^ 2)) = (uint16_t)(v >> 16);
		if (!(v & 0x8000))
			*(uint16_t *)(wb + (((a + 2) & wm) ^ 2)) = (uint16_t)v;
	}
}

// loop_fast2's rounds with the load kind L, store kind S and page kind q15 fixed when the caller passes constants
// (inlined per combination: the per-round kind switches become none)
static inline __attribute__((always_inline)) void f2_rounds(int L, int S, int q15, const uint8_t *rb, uint32_t rm,
	uint8_t *wb, uint32_t wm, uint32_t *lpp, uint32_t *spp, uint32_t n, uint32_t ld_inc, uint32_t st_step,
	uint32_t sconst, uint32_t sconst2, int sis, int s2src, uint32_t *vp, uint32_t *v2p)
{
	uint32_t lp = *lpp, sp = *spp, v = *vp, v2 = *v2p;
	for (uint32_t i = 0; i < n; i++) {
		switch (L) {
		case FL_LDD:
			v = *(const uint32_t *)(rb + (lp & ~3u & rm));
			v2 = *(const uint32_t *)(rb + ((lp + 4) & ~3u & rm));
			break;
		case FL_LDWP:
		case FL_LDW: v = *(const uint32_t *)(rb + (lp & ~3u & rm)); break;
		case FL_LDBS: v = (uint32_t)(int32_t)(int8_t)rb[(lp & rm) ^ 3]; break;
		case FL_LDBU: v = rb[(lp & rm) ^ 3]; break;
		case FL_LDHS: v = (uint32_t)(int32_t)(int16_t)*(const uint16_t *)(rb + ((lp & ~1u & rm) ^ 2)); break;
		default: v = *(const uint16_t *)(rb + ((lp & ~1u & rm) ^ 2)); break;
		}
		lp += ld_inc;
		const uint32_t sreg = sis ? v : sconst;
		switch (S) {
		case FL_STD: {
			const uint32_t sreg2 = s2src == 2 ? v2 : s2src == 1 ? v : sconst2;
			fl_st32(wb, wm, q15, sp, sreg);
			fl_st32(wb, wm, q15, sp + 4, sreg2);
			break;
		}
		case FL_STBU: wb[(sp & wm) ^ 3] = (uint8_t)sreg; break;
		case FL_STHU:
			if (!q15 || !(sreg & 0x8000))
				*(uint16_t *)(wb + ((sp & ~1u & wm) ^ 2)) = (uint16_t)sreg;
			break;
		default: fl_st32(wb, wm, q15, sp, sreg); break;
		}
		sp += st_step;
	}
	*lpp = lp;
	*spp = sp;
	*vp = v;
	*v2p = v2;
}

// n rounds of loop_fast2 that copy what they load (the store's register the load's, both pointers stepping the access
// size: LDD.N / STD.N 8, LDW / STW 4, LDHU.N / STHU.N 2) at once when both sides start on a word and lie in one piece
// of host memory apart from each other: the words in a row (memcpy, or a q15 page's halves with bit 15 clear), the
// last round's loaded registers into *vp / *v2p. 0: nothing done (the rounds one by one)
static int f2_bulk(int ld, int st, int q15, const uint8_t *rb, uint32_t rm, uint8_t *wb, uint32_t wm, uint32_t lp,
	uint32_t sp, uint32_t n, uint32_t inc, uint32_t *vp, uint32_t *v2p)
{
	uint32_t size;
	if (ld == FL_LDD && st == FL_STD)
		size = 8;
	else if ((ld == FL_LDW || ld == FL_LDWP) && (st == FL_STW || st == FL_STWP))
		size = 4;
	else if (ld == FL_LDHU && st == FL_STHU)
		size = 2;
	else
		return 0;
	if (size == 2 && inc == 2 && !(sp & 3) && (lp & 3) == 2 && !s_noodd) {
		// (the source a halfword past a word: Fortress 2's sprite rows of odd widths. The words from the one before it)
		const uint32_t span = 2 * n - 1, lb = lp - 2;
		const uint32_t ws = sp & wm, rs = lb & rm;
		if (((sp + span) & wm) != ws + span || ((lb + span + 2) & rm) != rs + span + 2)
			return 0;
		uint32_t *const d = (uint32_t *)(wb + ws);
		const uint32_t *const s = (const uint32_t *)(rb + rs);
		if ((const uint8_t *)d + span >= (const uint8_t *)s && (const uint8_t *)s + span + 2 >= (const uint8_t *)d)
			return 0;
		lf_copy_odd(d, s, n >> 1, q15);
		const uint16_t x = *(const uint16_t *)((const uint8_t *)s + ((2 * n) ^ 2));   // (the last, g(n - 1))
		if ((n & 1) && (!q15 || !(x & 0x8000)))
			*(uint16_t *)((uint8_t *)d + ((2 * (n - 1)) ^ 2)) = x;
		*vp = x;
		return 1;
	}
	if (size >= 4 && !s_noodd)
		lp &= ~3u, sp &= ~3u;   // (word accesses: the address's low bits not used, Fortress 2's pointers a halfword off)
	if (inc != size || ((lp | sp) & 3))
		return 0;
	const uint32_t span = n * size - 1;   // (the last byte's offset)
	const uint32_t ws = sp & wm, rs = lp & rm;
	if (((sp + span) & wm) != ws + span || ((lp + span) & rm) != rs + span)
		return 0;
	uint32_t *const d = (uint32_t *)(wb + ws);
	const uint32_t *const s = (const uint32_t *)(rb + rs);
	if ((const uint8_t *)d + span >= (const uint8_t *)s && (const uint8_t *)s + span >= (const uint8_t *)d)
		return 0;   // (the ranges meet: the rounds' order matters)
	const uint32_t nw = (n * size) >> 2;   // (whole words; a halfword copy of odd n leaves one half)
	if (!q15)
		memcpy(d, s, (size_t)nw * 4);
	else
		lf_q15_copy(d, s, nw);
	if (size == 2) {
		const uint32_t last = 2 * (n - 1);   // (the last halfword: its host place in its word)
		if (n & 1) {
			const uint16_t x = *(const uint16_t *)((const uint8_t *)s + (last ^ 2));
			if (!q15 || !(x & 0x8000))
				*(uint16_t *)((uint8_t *)d + (last ^ 2)) = x;
		}
		*vp = *(const uint16_t *)((const uint8_t *)s + (last ^ 2));
	} else if (size == 4)
		*vp = s[n - 1];
	else {
		*vp = s[2 * n - 2];
		*v2p = s[2 * n - 1];
	}
	return 1;
}

// The other copy loop shape (Fortress 2 Blue Arcade's blits), a BNE back over a load, a store and an ADDI:
//     T: LDxx Ls, Ld      (as loop_fast's loads)
//        STxx Ls', Ld'    (as loop_fast's stores)
//        ADDI Lc, imm     (a one-word immediate)
//     A: BNE T
// Called right after the BNE at A was taken (PC = T), with nothing pending (no interrupt block, line, timer or power
// down: no interrupt check can act) and no trace: whole rounds that keep cycles left and the BNE taken, both pointers
// inside a host page and not 0, run at once with the interpreter's memory, register and flag effects and cycles (it
// leaves right after a BNE taken, as it came). Anything else is left to the interpreter.
static void loop_fill(e132xs_t *c, uint32_t A);
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
// The next row's lines asked for while this one is copied (a sprite's rows: the same loop again with both pointers a
// fixed step on; the device's time in these loops mostly the source's and the screen's cache misses, one row's after
// another): when this call's pointers moved from the last call's at T by the same steps as that one's did, the lines
// one more step on, in the same pages. Only a hint (no state; E1_NOF2PLD=1: not)
static int s_nof2pld;
static struct { uint32_t T, lp, sp, dl, ds; } s_f2a;
static void f2_ahead(uint32_t T, uint32_t lp, uint32_t sp, uint32_t n, uint32_t ld_inc, uint32_t st_step,
	const uint8_t *rb, uint32_t rm, const uint8_t *wb, uint32_t wm, int q15)
{
	const uint32_t dl = lp - s_f2a.lp, ds = sp - s_f2a.sp;
	const int same = s_f2a.T == T && dl == s_f2a.dl && ds == s_f2a.ds;
	s_f2a.T = T, s_f2a.lp = lp, s_f2a.sp = sp, s_f2a.dl = dl, s_f2a.ds = ds;
	if (!same || s_nof2pld)
		return;
	uint32_t lb = n * ld_inc, sb = n * st_step;   // (the row's bytes; a falling pointer's row below it)
	uint32_t l0 = lp + dl, s0 = sp + ds;
	if ((int32_t)lb < 0)
		lb = 0u - lb, l0 -= lb;
	if ((int32_t)sb < 0)
		sb = 0u - sb, s0 -= sb;
	if (lb > 2048 || sb > 2048)
		return;
	const uint32_t PS = 1u << E132XS_PAGE_SHIFT;
	if ((l0 ^ lp) >= PS || ((l0 + lb) ^ lp) >= PS || (s0 ^ sp) >= PS || ((s0 + sb) ^ sp) >= PS)
		return;   // (another page: its host memory not known here)
	if (((l0 + lb) & rm) != (l0 & rm) + lb || ((s0 + sb) & wm) != (s0 & wm) + sb)
		return;
	const uint8_t *const ls = rb + (l0 & rm), *const ss = wb + (s0 & wm);
	for (uint32_t i = 0; i <= lb; i += 32)
		__builtin_prefetch(ls + i);
	if (q15)   // (read too: kept halves; a plain store's lines not fetched)
		for (uint32_t i = 0; i <= sb; i += 32)
			__builtin_prefetch(ss + i, 1);
}
#endif
static int s_nof2end;   // (E1_NOF2END=1: loop_fast2 leaves the last round to the interpreter, as before)
static int s_nof2add;   // (E1_NOF2ADD=1: no ADDI of a pointer before the count's, as before)
static int s_norect2;   // (E1_NORECT2=1: loop_rect with its own registers only, as before)
static int fl_addi_at(e132xs_t *c, uint32_t a, uint32_t fp, uint32_t *imm, uint32_t *reg);
// (also with an ADDI of the load's or the store's pointer between the store and the count's ADDI: Fortress 2's mirrored
// sprite rows, LDHU.N L2, L7, 2 / STHU.N L9, L7, 2 / ADDI L2, -4 / ADDI L10, -2 / BNE: the pointer's step the sum)
static void loop_fast2(e132xs_t *c, uint32_t A)
{
	const uint32_t T = PC, fp = GET_FP;
	if ((pr16(c, T) >> 8) == 0xdf || (pr16(c, T) >> 8) == 0xdd || (pr16(c, T) >> 8) == 0x9f) {
		loop_fill(c, A);
		return;
	}
	int ld, st;
	uint32_t ld_inc, st_inc, ldd, lds, std_, sts;
	const uint32_t ll = fl_load_at(c, T, fp, &ld, &ld_inc, &ldd, &lds);
	if (!ll)
		return;
	const uint32_t sl = fl_store_at(c, T + 2 * ll, fp, &st, &st_inc, &std_, &sts);
	if (!sl)
		return;
	uint32_t preg = ~0u, pimm = 0, extra = 0;
	if (T + 2 * (ll + sl) + 2 != A) {
		if (s_nof2add || T + 2 * (ll + sl) + 4 != A || !fl_addi_at(c, A - 4, fp, &pimm, &preg))
			return;
		extra = 1;
	}
	const uint32_t wa = pr16(c, A - 2);
	uint32_t imm;
	if ((wa >> 8) == 0x6a && (wa & 0x0f))
		imm = wa & 0x0f;
	else if ((wa >> 8) == 0x6b && ((wa & 0x0f) == 0 || (wa & 0x0f) >= 4))
		imm = (uint32_t)s_immediate_values[wa & 0x0f];
	else
		return;
	const uint32_t cnt = (((wa & 0xf0) >> 4) + fp) & 0x3f;
	if (std_ == ldd || std_ == cnt || std_ == lds || ldd == cnt || ldd == lds || cnt == lds || sts == std_ ||
	    sts == ldd || sts == cnt)
		return;
	const uint32_t lds2 = (lds + 1) & 0x3f, sts2 = (sts + 1) & 0x3f;   // (the second registers of LDD / STD)
	if (ld == FL_LDD && (lds2 == ldd || lds2 == std_ || lds2 == cnt || (sts != lds && sts == lds2)))
		return;
	if (st == FL_STD && (sts2 == std_ || sts2 == ldd || sts2 == cnt || (ld == FL_LDD ? sts != lds && (sts2 == lds || sts2 == lds2) : sts2 == lds)))
		return;
	if (extra && preg != ldd && preg != std_)
		return;   // (the ADDI of another register)
	uint32_t *const l = c->l;
	const uint32_t per = (3 + extra + (ld == FL_LDD) + (st == FL_STD)) * c->cc1 + c->cc2;
	const uint32_t st_step = (st == FL_STWP ? 4 : st_inc) + (preg == std_ ? pimm : 0);
	ld_inc += preg == ldd ? pimm : 0;
	uint32_t lp = l[ldd], sp = l[std_], cv = l[cnt];
	uint32_t n = c->icount > 0 ? (uint32_t)(c->icount - 1) / per : 0;
	// (the last round too, its BNE not taken, when it follows the n taken ones with the cycles for its instructions
	// before the BNE's test: PC then past the BNE, as the interpreter leaves it. E1_NOF2END=1: not)
	const uint32_t body = (3 + extra + (ld == FL_LDD) + (st == FL_STD)) * c->cc1;
	uint32_t fin = 0;
	{
		const uint32_t step = (int32_t)imm < 0 ? 0u - imm : imm;
		const uint32_t m = (int32_t)imm < 0 ? cv : 0u - cv;
		const uint32_t k = m && m % step == 0 ? m / step : 0xffffffffu / step + 1;
		if (k - 1 <= n) {
			n = k - 1;
			fin = !s_nof2end && (int64_t)c->icount - (int64_t)n * per > (int64_t)body;
		}
	}
	uint32_t r = fl_page_rounds(lp, ld_inc, n + fin);
	r = fl_page_rounds(sp, st_step, r);
	if (ld == FL_LDD) {   // (the second word in the same page every round)
		if (((lp + 4) ^ lp) >> E132XS_PAGE_SHIFT)
			return;
		r = fl_page_rounds(lp + 4, ld_inc, r);
	}
	if (st == FL_STD) {
		if (((sp + 4) ^ sp) >> E132XS_PAGE_SHIFT)
			return;
		r = fl_page_rounds(sp + 4, st_step, r);
	}
	if (r < n + fin) {   // (the pages end first: taken rounds only)
		fin = 0;
		n = r < n ? r : n;
	}
	if (!n && !fin)
		return;
	n += fin;   // (the rounds run, the last one the final round when fin)
	const e132xs_page *wp = &c->wr[sp >> E132XS_PAGE_SHIFT], *rp = &c->rd[lp >> E132XS_PAGE_SHIFT];
	PGW(c, sp);
	const int q15 = !wp->base;
	if (q15) {
		if (!c->wq || st == FL_STBU)
			return;
		wp = &c->wq[sp >> E132XS_PAGE_SHIFT];
	}
	if (!rp->base || !wp->base)
		return;
	uint8_t *const wb = wp->base, *const rb = rp->base;
	const uint32_t wm = wp->mask, rm = rp->mask;
	const uint32_t sconst = l[sts], sconst2 = l[sts2];
	const int s_is_v = sts == lds;
	uint32_t v = l[lds], v2 = l[lds2];
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	f2_ahead(T, lp, sp, n, ld_inc, st_step, rb, rm, wb, wm, q15);
#endif
	{
		const int s2src = s_is_v && ld == FL_LDD ? 2 : sts2 == lds ? 1 : 0;   // (the STD's second source: const / v / v2)
		if (s_is_v && ld_inc == st_step && n > 1 && f2_bulk(ld, st, q15, rb, rm, wb, wm, lp, sp, n, ld_inc, &v, &v2)) {
			lp += n * ld_inc;
			sp += n * st_step;
		} else
#define F2_ST(L, S) \
		if (q15) f2_rounds(L, S, 1, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sconst2, s_is_v, s2src, &v, &v2); \
		else f2_rounds(L, S, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sconst2, s_is_v, s2src, &v, &v2)
		if (ld == FL_LDD && st == FL_STD) { F2_ST(FL_LDD, FL_STD); }
		else if (ld == FL_LDHU && st == FL_STHU) { F2_ST(FL_LDHU, FL_STHU); }
		else if (ld == FL_LDBU && st == FL_STBU) { F2_ST(FL_LDBU, FL_STBU); }
		else if ((ld == FL_LDW || ld == FL_LDWP) && (st == FL_STW || st == FL_STWP)) { F2_ST(FL_LDW, FL_STW); }
		else if (ld == FL_LDD && (st == FL_STW || st == FL_STWP)) { F2_ST(FL_LDD, FL_STW); }
		else { F2_ST(ld, st); }   // (the other combinations: the kinds a run-time switch)
#undef F2_ST
	}
	cv += n * imm;
	l[lds] = v;
	if (ld == FL_LDD)
		l[lds2] = v2;
	l[ldd] = lp;
	l[std_] = sp;
	l[cnt] = cv;
	const uint32_t dreg = cv - imm;   // (the last ADDI's flags; a BNE taken cleared M: the one that called this at least)
	const uint64_t tmp = (uint64_t)imm + dreg;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK);
	sr |= (uint32_t)(tmp >> 32) & 1;
	sr |= (uint32_t)(((imm ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
	sr |= SIGN_TO_N(cv);
	if (!cv)
		sr |= Z_MASK;   // (the final round's)
	SR = sr;
	c->icount -= (int32_t)((n - fin) * per + fin * (body + c->cc1));   // (the final BNE not taken: one cycle)
	if (fin)
		PC = A + 2;
}

// the store page of a pointer for n rounds of `step` (`words` 32-bit words a round from it): its host page, or NULL
// (and the rounds cut to those that stay in it)
static uint8_t *fl_wpage(e132xs_t *c, uint32_t sp, uint32_t step, int words, uint32_t *n, uint32_t *wm, int *q15)
{
	*n = fl_page_rounds(sp, step, *n);
	if (words == 2) {
		if (((sp + 4) ^ sp) >> E132XS_PAGE_SHIFT)
			return NULL;
		*n = fl_page_rounds(sp + 4, step, *n);
	}
	const e132xs_page *wp = &c->wr[sp >> E132XS_PAGE_SHIFT];
	PGW(c, sp);
	*q15 = !wp->base;
	if (*q15) {
		if (!c->wq)
			return NULL;
		wp = &c->wq[sp >> E132XS_PAGE_SHIFT];
	}
	*wm = wp->mask;
	return wp->base;
}

// the ADDI of a copy loop at a: its immediate (a one-word form) and register; 0 = not one
static int fl_addi_at(e132xs_t *c, uint32_t a, uint32_t fp, uint32_t *imm, uint32_t *reg)
{
	const uint32_t wa = pr16(c, a);
	if ((wa >> 8) == 0x6a && (wa & 0x0f))
		*imm = wa & 0x0f;
	else if ((wa >> 8) == 0x6b && ((wa & 0x0f) == 0 || (wa & 0x0f) >= 4))
		*imm = (uint32_t)s_immediate_values[wa & 0x0f];
	else
		return 0;
	*reg = (((wa & 0xf0) >> 4) + fp) & 0x3f;
	return 1;
}

// the rounds before the one whose ADDI (imm) brings the count cv to 0, at most n
static inline uint32_t fl_count_rounds(uint32_t cv, uint32_t imm, uint32_t n)
{
	const uint32_t step = (int32_t)imm < 0 ? 0u - imm : imm;
	const uint32_t m = (int32_t)imm < 0 ? cv : 0u - cv;
	const uint32_t k = m && m % step == 0 ? m / step : 0xffffffffu / step + 1;
	return k - 1 < n ? k - 1 : n;
}

// the ADDI's flags (the result cv, the immediate imm) into SR (C V Z N), M cleared when clear_m
static inline void fl_addi_flags(e132xs_t *c, uint32_t cv, uint32_t imm, int clear_m)
{
	const uint32_t dreg = cv - imm;
	const uint64_t tmp = (uint64_t)imm + dreg;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | (clear_m ? M_MASK : 0));
	sr |= (uint32_t)(tmp >> 32) & 1;
	sr |= (uint32_t)(((imm ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
	if (!cv)
		sr |= Z_MASK;
	sr |= SIGN_TO_N(cv);
	SR = sr;
}

// n rounds of loop_fill's store (the kind S and page kind q15 fixed by the caller's constants): returns the pointer after
static inline __attribute__((always_inline)) uint32_t lf_fill(int S, int q15, uint8_t *wb, uint32_t wm, uint32_t sp,
	uint32_t st_inc, uint32_t n, uint32_t v, uint32_t v2)
{
	if (S == FL_STBU) {
		for (uint32_t i = 0; i < n; i++, sp += st_inc)
			wb[(sp & wm) ^ 3] = (uint8_t)v;
	} else if (S == FL_STHU) {
		if (!q15 || !(v & 0x8000))
			for (uint32_t i = 0; i < n; i++, sp += st_inc)
				*(uint16_t *)(wb + ((sp & ~1u & wm) ^ 2)) = (uint16_t)v;
		else
			sp += n * st_inc;
	} else if (S == FL_STD) {
		for (uint32_t i = 0; i < n; i++, sp += st_inc) {
			fl_st32(wb, wm, q15, sp, v);
			fl_st32(wb, wm, q15, sp + 4, v2);
		}
	} else {
		for (uint32_t i = 0; i < n; i++, sp += st_inc)
			fl_st32(wb, wm, q15, sp, v);
	}
	return sp;
}

// loop_fast2's fill form (landbrk, puzzlekg: memset): a store of constant registers, ADDI, BNE back
//     T: STD.P / STW.P Ls, Ld   or STBU / STHU / STW / STD.N Ls, Ld, dis
//        ADDI Lc, imm
//     A: BNE T
static void loop_fill(e132xs_t *c, uint32_t A)
{
	const uint32_t T = PC, fp = GET_FP;
	const uint32_t w0 = pr16(c, T);
	int st;
	uint32_t st_inc, std_, sts, sl, cost = c->cc1;
	if ((w0 >> 8) == 0xdf) {   // STD.P: 2 cycles
		st = FL_STD;
		st_inc = 8;
		std_ = (((w0 & 0xf0) >> 4) + fp) & 0x3f;
		sts = ((w0 & 0x0f) + fp) & 0x3f;
		sl = 1;
		cost = c->cc2;
	} else {
		sl = fl_store_at(c, T, fp, &st, &st_inc, &std_, &sts);
		if (!sl)
			return;
		if (st == FL_STWP)
			st_inc = 4;
		if (st == FL_STD)
			cost = 2 * c->cc1;
	}
	uint32_t imm, cnt;
	if (T + 2 * sl + 2 != A || !fl_addi_at(c, T + 2 * sl, fp, &imm, &cnt))
		return;
	const uint32_t sts2 = (sts + 1) & 0x3f;
	if (std_ == cnt || sts == std_ || sts == cnt || (st == FL_STD && (sts2 == std_ || sts2 == cnt)))
		return;
	uint32_t *const l = c->l;
	const uint32_t per = cost + c->cc1 + c->cc2;
	uint32_t sp = l[std_], cv = l[cnt];
	uint32_t n = c->icount > 0 ? (uint32_t)(c->icount - 1) / per : 0, wm;
	n = fl_count_rounds(cv, imm, n);
	int q15;
	uint8_t *const wb = fl_wpage(c, sp, st_inc, st == FL_STD ? 2 : 1, &n, &wm, &q15);
	if (!wb || !n || (q15 && st == FL_STBU))
		return;
	const uint32_t v = l[sts], v2 = l[sts2];
	switch (st) {   // (the kinds and the page kind fixed per loop)
	case FL_STD: sp = q15 ? lf_fill(FL_STD, 1, wb, wm, sp, st_inc, n, v, v2) : lf_fill(FL_STD, 0, wb, wm, sp, st_inc, n, v, v2); break;
	case FL_STBU: sp = lf_fill(FL_STBU, 0, wb, wm, sp, st_inc, n, v, v2); break;
	case FL_STHU: sp = q15 ? lf_fill(FL_STHU, 1, wb, wm, sp, st_inc, n, v, v2) : lf_fill(FL_STHU, 0, wb, wm, sp, st_inc, n, v, v2); break;
	default: sp = q15 ? lf_fill(FL_STW, 1, wb, wm, sp, st_inc, n, v, v2) : lf_fill(FL_STW, 0, wb, wm, sp, st_inc, n, v, v2); break;
	}
	cv += n * imm;
	l[std_] = sp;
	l[cnt] = cv;
	fl_addi_flags(c, cv, imm, 1);   // (the BNE cleared M)
	c->icount -= (int32_t)(n * per);
}

// The library's double-word copy (Candy Candy, Land Breaker: memcpy by 8 bytes while the count is at least 8):
//     H: CMPI Lc, k        (the short form)
//        BN out
//        LDD.P Ls, Ld
//        ADDI Lc, imm
//     A: DBR H
//        STD.P Ls', Ld'     (the delay slot)
// Called right after the DBR at A (not in a delay slot: its slot next), with no line, timer or power down pending
// (the check at CMPI after the DBR's interrupt block finds nothing) and no trace: whole rounds (the store, CMPI, BN not
// taken, the load, ADDI, DBR) that keep cycles left, both pointers inside a host page and not 0, run at once (it
// leaves as it came, right after the DBR).
static void loop_fast3(e132xs_t *c, uint32_t A)
{
	const uint32_t H = c->delay_pc, fp = GET_FP;
	if (A != H + 8)
		return;
	const uint32_t wc = pr16(c, H), wb_ = pr16(c, H + 2), wl = pr16(c, H + 4), ws = pr16(c, A + 2);
	if ((wc >> 8) != 0x62 || (wb_ >> 8) != 0xf8 || (wb_ & 0x80) || (wl >> 8) != 0xd7 || (ws >> 8) != 0xdf)
		return;
	uint32_t imm, cnt;
	if (!fl_addi_at(c, H + 6, fp, &imm, &cnt) || cnt != ((((wc & 0xf0) >> 4) + fp) & 0x3f))
		return;
	const int32_t k = (int32_t)(wc & 0x0f), d = -(int32_t)imm;
	if (d <= 0)
		return;
	const uint32_t ldd = (((wl & 0xf0) >> 4) + fp) & 0x3f, lds = ((wl & 0x0f) + fp) & 0x3f, lds2 = (lds + 1) & 0x3f;
	const uint32_t std_ = (((ws & 0xf0) >> 4) + fp) & 0x3f, sts = ((ws & 0x0f) + fp) & 0x3f, sts2 = (sts + 1) & 0x3f;
	const uint32_t r[5] = { std_, ldd, cnt, lds, lds2 };
	for (int i = 0; i < 5; i++)
		for (int j = i + 1; j < 5; j++)
			if (r[i] == r[j])
				return;
	if (sts != lds)
		for (int i = 0; i < 5; i++)
			if (sts == r[i] || sts2 == r[i])
				return;
	uint32_t *const l = c->l;
	const uint32_t per = 3 * c->cc1 + 3 * c->cc2;
	uint32_t sp = l[std_], lp = l[ldd], cv = l[cnt];
	uint32_t n = c->icount > 0 ? (uint32_t)(c->icount - 1) / per : 0, wm;
	{   // (the rounds whose CMPI finds the count at least k, signed)
		const int64_t c0 = (int32_t)cv;
		const uint32_t m = c0 >= k ? (uint32_t)((c0 - k) / d + 1) : 0;
		if (m < n)
			n = m;
	}
	// (the store comes first: its pointer for n rounds, the load's for the n loads)
	int q15;
	uint8_t *const wb = fl_wpage(c, sp, 8, 2, &n, &wm, &q15);
	if (!wb || !n)
		return;
	if (((lp + 4) ^ lp) >> E132XS_PAGE_SHIFT)
		return;
	n = fl_page_rounds(lp, 8, n);
	n = fl_page_rounds(lp + 4, 8, n);
	const e132xs_page *rp = &c->rd[lp >> E132XS_PAGE_SHIFT];
	if (!rp->base || !n)
		return;
	const uint8_t *const rb = rp->base;
	const uint32_t rm = rp->mask;
	uint32_t v = l[lds], v2 = l[lds2];
	const uint32_t s1 = l[sts], s2 = l[sts2];
	const int s_is_v = sts == lds;
	for (uint32_t i = 0; i < n; i++) {
		fl_st32(wb, wm, q15, sp, s_is_v ? v : s1);
		fl_st32(wb, wm, q15, sp + 4, s_is_v ? v2 : s2);
		sp += 8;
		v = *(const uint32_t *)(rb + (lp & ~3u & rm));
		v2 = *(const uint32_t *)(rb + ((lp + 4) & ~3u & rm));
		lp += 8;
	}
	cv += n * imm;
	l[std_] = sp;
	l[ldd] = lp;
	l[lds] = v;
	l[lds2] = v2;
	l[cnt] = cv;
	fl_addi_flags(c, cv, imm, 0);
	c->icount -= (int32_t)(n * per);
}

// The rectangle copy around loop_fast's loop (Raccoon World, Puzzle King, Land Breaker: sprites a few pixels wide,
// whose rows the inner loop alone does little for):
//     P: MOV Lw, Lwidth
//     T: LDxx Ls, Ld         (loop_fast's loads)
//        ADDI Lw, imm
//        DBNE T
//        STxx Ls', Ld'       (loop_fast's stores; the delay slot, or after the DBNE on the row's last pixel)
//        ADD Ld, Lsstride
//        ADDI Lrows, imm2
//     A: DBNE P
//        ADD Ld', Ldstride   (the delay slot)
// Called right after the DBNE at A was taken (its slot next), nothing pending, no trace: whole rows (the slot's ADD to
// the DBNE at A taken again) that keep cycles left, the row's pointers inside a host page each and not 0, run at once
// with the interpreter's effects, flags and cycles; it leaves as it came.
static inline uint32_t decode_pcrel_short(uint32_t op)   // (decode_pcrel's one-word form)
{
	return (op & 0x7e) | ((op & 1) ? 0xffffff80u : 0);
}

// one row's k pixels of loop_rows' copy with the load kind L, store kind S and page kind q15 fixed (inlined per
// combination: the per-pixel kind switches become none); returns the last loaded value
static inline __attribute__((always_inline)) uint32_t lr_pix(int L, int S, int q15, const uint8_t *rb, uint32_t rm,
	uint8_t *wb, uint32_t wm, uint32_t *lpp, uint32_t *spp, uint32_t k, uint32_t ld_inc, uint32_t st_step,
	uint32_t sconst, int sis)
{
	uint32_t lp = *lpp, sp = *spp, v = 0;
	for (uint32_t i = 0; i < k; i++) {
		switch (L) {
		case FL_LDW: v = *(const uint32_t *)(rb + (lp & ~3u & rm)); break;
		case FL_LDBS: v = (uint32_t)(int32_t)(int8_t)rb[(lp & rm) ^ 3]; break;
		case FL_LDBU: v = rb[(lp & rm) ^ 3]; break;
		case FL_LDHS: v = (uint32_t)(int32_t)(int16_t)*(const uint16_t *)(rb + ((lp & ~1u & rm) ^ 2)); break;
		default: v = *(const uint16_t *)(rb + ((lp & ~1u & rm) ^ 2)); break;
		}
		lp += ld_inc;
		const uint32_t sreg = sis ? v : sconst;
		switch (S) {
		case FL_STBU: wb[(sp & wm) ^ 3] = (uint8_t)sreg; break;
		case FL_STHU:
			if (!q15 || !(sreg & 0x8000))
				*(uint16_t *)(wb + ((sp & ~1u & wm) ^ 2)) = (uint16_t)sreg;
			break;
		default: fl_st32(wb, wm, q15, sp, sreg); break;
		}
		sp += st_step;
	}
	*lpp = lp;
	*spp = sp;
	return v;
}

// one row of loop_rows' halfword copy (LDHU / STHU, both stepping 2, each pixel stored as loaded) when the row lies in
// one piece of host memory apart from the other side: a lone first or last pixel, the words between at once (q15: the
// halves with bit 15 set not stored). Guest halfword a is the host's a ^ 2. Returns 0 (nothing done) otherwise
static int s_nolrh;   // (E1_NOLRH=1: a pixel at a time, as before)
static uint64_t s_lrh_px;   // (E1_JITFRAME: the pixels)
static inline void lr_hpix(uint8_t *wb, uint32_t ws, const uint8_t *rb, uint32_t rs, int q15)
{
	const uint16_t x = *(const uint16_t *)(rb + (rs ^ 2));
	if (!q15 || !(x & 0x8000))
		*(uint16_t *)(wb + (ws ^ 2)) = x;
}
static int lr_hcopy(uint8_t *wb, uint32_t wm, const uint8_t *rb, uint32_t rm, uint32_t sp, uint32_t lp, uint32_t n,
	int q15, uint32_t *vp)
{
	uint32_t ws = sp & ~1u & wm, rs = lp & ~1u & rm;
	const uint32_t span = 2 * (n - 1);
	if (((sp + span) & ~1u & wm) != ws + span || ((lp + span) & ~1u & rm) != rs + span)
		return 0;
	if (wb + (ws & ~3u) < rb + rs + 2 * n + 4 && rb + (rs & ~3u) < wb + ws + 2 * n + 4)
		return 0;   // (the words met: the pixels' order matters)
	uint32_t m = n;
	if (ws & 2) {   // (the destination from a word's start)
		lr_hpix(wb, ws, rb, rs, q15);
		ws += 2;
		rs += 2;
		m--;
	}
	const uint32_t k = m >> 1;
	uint32_t *const d = (uint32_t *)(void *)(wb + ws);
	if (!(rs & 2)) {
		if (q15)
			lf_q15_copy(d, (const uint32_t *)(const void *)(rb + rs), k);
		else
			memcpy(d, rb + rs, 4 * k);
	} else if (k)   // (the source a halfword into a word: the words funnelled)
		lf_copy_odd(d, (const uint32_t *)(const void *)(rb + rs - 2), k, q15);
	if (m & 1)
		lr_hpix(wb, ws + 4 * k, rb, rs + 4 * k, q15);
	*vp = *(const uint16_t *)(rb + (((lp + span) & ~1u & rm) ^ 2));
	s_lrh_px += n;
	return 1;
}

static void loop_rows(e132xs_t *c)
{
	const uint32_t A = PC - 2, P = c->delay_pc, fp = GET_FP;
	const uint32_t wm_ = pr16(c, P), wsa = pr16(c, A + 2);
	if ((wm_ >> 8) != 0x27 || (wsa >> 8) != 0x2b)
		return;
	int ld, st;
	uint32_t ld_inc, st_inc, ldd, lds, std_, sts, imm_w, cw, imm_r, cr;
	const uint32_t T = P + 2;
	const uint32_t ll = fl_load_at(c, T, fp, &ld, &ld_inc, &ldd, &lds);
	if (!ll || ld == FL_LDD || !fl_addi_at(c, T + 2 * ll, fp, &imm_w, &cw))
		return;
	const uint32_t A1 = T + 2 * ll + 2, wd = pr16(c, A1);
	if (wd >> 8 != 0xe3 || (wd & 0x80) || A1 + 2 + decode_pcrel_short(wd) != T)
		return;
	const uint32_t sl = fl_store_at(c, A1 + 2, fp, &st, &st_inc, &std_, &sts);
	if (!sl || st == FL_STD)
		return;
	const uint32_t aa = A1 + 2 + 2 * sl, wadd = pr16(c, aa);
	if ((wadd >> 8) != 0x2b || !fl_addi_at(c, aa + 2, fp, &imm_r, &cr) || aa + 4 != A)
		return;
	const uint32_t width = ((wm_ & 0x0f) + fp) & 0x3f, wdst = (((wm_ & 0xf0) >> 4) + fp) & 0x3f;
	const uint32_t sadd_d = (((wadd & 0xf0) >> 4) + fp) & 0x3f, sstride = ((wadd & 0x0f) + fp) & 0x3f;
	const uint32_t dadd_d = (((wsa & 0xf0) >> 4) + fp) & 0x3f, dstride = ((wsa & 0x0f) + fp) & 0x3f;
	if (wdst != cw || sadd_d != ldd || dadd_d != std_)
		return;
	{   // (the registers apart: Lw, Ld, Ld', Lrows, Ls; the others only read, Ls' Ls or read only)
		const uint32_t r[5] = { cw, ldd, std_, cr, lds };
		for (int i = 0; i < 5; i++) {
			for (int j = i + 1; j < 5; j++)
				if (r[i] == r[j])
					return;
			if (width == r[i] || sstride == r[i] || dstride == r[i] || (sts != lds && sts == r[i]))
				return;
		}
	}
	uint32_t *const l = c->l;
	const uint32_t c1 = c->cc1, c2 = c->cc2, st_step = st == FL_STWP ? 4 : st_inc;
	int32_t icount = c->icount;
	uint32_t rows = l[cr];
	int done = 0;
	for (;;) {
		const int last = rows + imm_r == 0;   // (the last row: its DBNE falls through)
		const uint32_t w = l[width];
		uint32_t k;   // (the row's pixels: the inner ADDI brings w to 0 after k)
		{
			const uint32_t step = (int32_t)imm_w < 0 ? 0u - imm_w : imm_w;
			const uint32_t m = (int32_t)imm_w < 0 ? w : 0u - w;
			if (step && !(step & (step - 1))) {   // (a power of two: no division, each row)
				if (!m || (m & (step - 1)))
					break;
				k = m >> __builtin_ctz(step);
			} else {
				if (!m || m % step)
					break;
				k = m / step;
			}
		}
		const int64_t R = (int64_t)(5 + 3 * k) * c1 + (int64_t)k * c2;
		if (k > 0x10000)
			break;
		// A row the cycles do not cover whole (or the last one): the slot's ADD, the MOV and n pixels of it, each pixel's
		// instructions up to its store in the DBNE's slot starting with cycles left (the ST of pixel n starts with
		// icount - c1 - n * per left), n < k (the DBNE taken); it stops where loop_fast's phase 1 does (after that store)
		uint32_t n = k;
		const int part = last || icount - R < 1;
		if (part) {
			const int64_t per = 3 * (int64_t)c1 + c2, room = (int64_t)icount - c1 - 1;
			if (room < per)
				break;
			const int64_t jn = room / per;
			n = jn < (int64_t)k - 1 ? (uint32_t)jn : k - 1;
			if (n < 1)
				break;
		}
		uint32_t sp = l[std_] + l[dstride], lp = l[ldd];
		if (fl_page_rounds(lp, ld_inc, n) != n || fl_page_rounds(sp, st_step, n) != n)
			break;
		const e132xs_page *rp = &c->rd[lp >> E132XS_PAGE_SHIFT], *wp = &c->wr[sp >> E132XS_PAGE_SHIFT];
		PGW(c, sp);
		const int q15 = !wp->base;
		if (q15 && (!c->wq || st == FL_STBU))
			break;
		if (q15)
			wp = &c->wq[sp >> E132XS_PAGE_SHIFT];
		if (!rp->base || !wp->base)
			break;
		uint8_t *const wb = wp->base;
		const uint8_t *const rb = rp->base;
		const uint32_t wm = wp->mask, rm = rp->mask;
		uint32_t v = l[lds];
		const uint32_t sconst = l[sts];
		{
			const int sis = sts == lds;
#define LR_ST(L) \
			switch (st) { \
			case FL_STBU: v = lr_pix(L, FL_STBU, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sis); break; \
			case FL_STHU: \
				v = q15 ? lr_pix(L, FL_STHU, 1, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sis) \
				        : lr_pix(L, FL_STHU, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sis); \
				break; \
			default: \
				v = q15 ? lr_pix(L, FL_STW, 1, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sis) \
				        : lr_pix(L, FL_STW, 0, rb, rm, wb, wm, &lp, &sp, n, ld_inc, st_step, sconst, sis); \
				break; \
			}
			if (ld == FL_LDHU && st == FL_STHU && sis && ld_inc == 2 && st_step == 2 && !s_nolrh &&
			    lr_hcopy(wb, wm, rb, rm, sp, lp, n, q15, &v)) {
				sp += 2 * n;
				lp += 2 * n;
			} else
			switch (ld) {
			case FL_LDWP:
			case FL_LDW: LR_ST(FL_LDW) break;
			case FL_LDBS: LR_ST(FL_LDBS) break;
			case FL_LDBU: LR_ST(FL_LDBU) break;
			case FL_LDHS: LR_ST(FL_LDHS) break;
			default: LR_ST(FL_LDHU) break;
			}
#undef LR_ST
		}
		l[lds] = v;
		l[cw] = w + n * imm_w;
		l[std_] = sp;
		if (part) {   // (stopped after pixel n's store in the DBNE's slot: loop_fast's phase 1)
			l[ldd] = lp;
			c->icount = icount - (int32_t)(2 * c1 + (uint32_t)n * (3 * c1 + c2));
			SR &= ~H_MASK;   // (MOV)
			fl_addi_flags(c, l[cw], imm_w, 0);
			PC = T;
			c->delay_pc = A1 + 2 + 2 * sl;
			c->delay_slot = 0;
			c->delay_slot_taken = 1;
			c->intblock = 1;
			c->instruction_length = (int32_t)(sl << ILC_SHIFT);
			return;
		}
		l[ldd] = lp + l[sstride];
		rows += imm_r;
		l[cr] = rows;
		icount -= (int32_t)R;
		done = 1;
	}
	if (!done)
		return;
	c->icount = icount;
	SR &= ~H_MASK;   // (MOV)
	fl_addi_flags(c, rows, imm_r, 0);
}

// ---------------------------------------------------------------- the library's blend and wait loops

static int s_nolib;   // (E1_NOLIB=1: the interpreter only, for comparisons)
static inline int pg_rd(const e132xs_t *c, uint32_t a) { return c->rd[a >> E132XS_PAGE_SHIFT].base != NULL; }
static inline int pg_wr(const e132xs_t *c, uint32_t a)
{
	return c->wr[a >> E132XS_PAGE_SHIFT].base != NULL || (c->wq && c->wq[a >> E132XS_PAGE_SHIFT].base);
}

// The Eolith library's 15-bit alpha blend (Raccoon World, Iron Fortress: two thirds of their time), a DBNE back over a
// pixel, the ADDI of the destination pointer in its delay slot:
//     T: LDHU.N L6, L2, 2         CMPBI L6, 0x8000        BNE skip           LDHU.D Lc, La, 0
//        MASK / EMUL / EMAC / SHRI 8 / MASK / OR       (Ld: each 5-bit channel of L6 * L3 + Lc * Le, >> 8)
//        STHU.D Ld, La, 0
//  skip: ADDI L7, -1          A: DBNE T          ADDI La, 2
// run a pixel at a time with each instruction's effects and cycles, without the interpreter's per-instruction work.
// Called right after the DBNE at A was taken (its delay slot next), it leaves at the same place (the state as the
// interpreter leaves it there) before a pixel it cannot run whole: the cycles, a page without memory behind it, a
// pointer 0 (the exception), the count reaching 0 (the DBNE falls through). No interrupt pending (checked by the caller).
static const uint16_t s_blend_code[50] = {
	0x9726, 0x2002, 0x7362, 0x8000, 0xf354, 0x93ac, 0x2000, 0x17f6, 0x8000, 0x7c00, 0xcef3, 0x0100, 0x17fc, 0x8000,
	0x7c00, 0xcefe, 0x010a, 0x17f6, 0x03e0, 0xa0f8, 0x16df, 0x8000, 0x7c00, 0xcef3, 0x0100, 0x17fc, 0x03e0, 0xcefe,
	0x010a, 0x17f6, 0x001f, 0xa0f8, 0x14ff, 0x03e0, 0x3adf, 0xcef3, 0x0100, 0x17fc, 0x001f, 0xcefe, 0x010a, 0xa0f8,
	0x14ff, 0x001f, 0x3adf, 0x9bad, 0x2000, 0x6b7f, 0xe31f, 0x6aa2 };
static void loop_blend(e132xs_t *c)
{
	const uint32_t T = c->delay_pc;
	for (int i = 0; i < 50; i++)
		if (pr16(c, T + 2 * (uint32_t)i) != s_blend_code[i])
			return;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r2 = &l[(2 + fp) & 0x3f], *const r3 = &l[(3 + fp) & 0x3f], *const r6 = &l[(6 + fp) & 0x3f];
	uint32_t *const r7 = &l[(7 + fp) & 0x3f], *const ra = &l[(0xa + fp) & 0x3f], *const rc = &l[(0xc + fp) & 0x3f];
	uint32_t *const rd = &l[(0xd + fp) & 0x3f], *const re = &l[(0xe + fp) & 0x3f], *const rf = &l[(0xf + fp) & 0x3f];
	uint32_t *const g15 = &c->g[15];
	const int32_t c1 = (int32_t)c->cc1, full = 29 * c1, skip = 8 * c1;
	int32_t icount = c->icount;
	uint32_t sr = SR, cnt = *r7;
	int ran = 0;
	while (icount > full && cnt != 1) {
		const uint32_t dst = *ra + 2;   // (the delay slot's ADDI)
		const uint32_t src = *r2;
		if (!src || !dst || !pg_rd(c, src) || !pg_rd(c, dst) || !pg_wr(c, dst))
			break;
		*ra = dst;
		const uint32_t s = rd16(c, src);
		*r6 = s;
		*r2 = src + 2;
		if (s & 0x8000) {
			sr &= ~M_MASK;   // (the BNE taken)
			icount -= skip;
		} else {
			const uint32_t d = rd16(c, dst), a = *r3, b = *re;
			*rc = d;
			uint32_t g = (((s & 0x7c00) * a + (d & 0x7c00) * b) >> 8);
			uint32_t o = g & 0x7c00;
			g = ((((s & 0x3e0) * a + (d & 0x3e0) * b) >> 8) & 0x3e0);
			o |= g;
			g = (s & 0x1f) * a + (d & 0x1f) * b;
			*rf = d & 0x1f;
			g = (g >> 8) & 0x1f;
			o |= g;
			*g15 = g;
			*rd = o;
			wr16(c, dst, (uint16_t)o);
			icount -= full;
		}
		cnt--;   // (the ADDI of -1: not 0, the DBNE taken)
		ran = 1;
	}
	if (!ran)
		return;
	*r7 = cnt;
	// the ADDI's flags (cnt + 1 - 1)
	const uint32_t old = cnt + 1;
	sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	sr |= old != 0 ? C_MASK : 0;   // (carry of old + 0xffffffff)
	sr |= ((0xffffffffu ^ cnt) & (old ^ cnt) & 0x80000000u) >> 28;
	sr |= SIGN_TO_N(cnt);
	SR = sr;
	c->icount = icount;
}

// The library's wait (Raccoon World: a third of its time, Link Pipe: half; the others: a few percent), a word counted
// up to a limit (Ga a global, La / Lb locals apart, dis a short word displacement):
//     T: LDW.D La, Ga, dis      CMPI La, imm16      BLE go      BR out
//    go: LDW.D Lb, Ga, dis      SUM La, Lb, 1       MOV Lb, La      STW.D Lb, Ga, dis      BR T
// the turns taken at once (each 10 cycles) when the BR back to T was just taken; the last few to the interpreter.
static void loop_wait(e132xs_t *c)
{
	const uint32_t T = PC;
	uint16_t w[14];
	for (int i = 0; i < 14; i++)
		w[i] = pr16(c, T + 2 * (uint32_t)i);
	const uint32_t ga = (w[0] >> 4) & 15, ra = w[0] & 15, rb = w[6] & 15, dis = w[1];
	if ((w[0] >> 8) != 0x91 || ga < 2 || ra == rb || (dis & 0xb003) != 0x3000 || w[2] != (0x6302 | ra << 4) ||
	    w[4] != 0xfa02 || w[5] != 0xfc10 || w[6] != (0x9100 | ga << 4 | rb) || w[7] != dis ||
	    w[8] != (0x1b00 | ra << 4 | rb) || w[9] != 0x0001 || w[10] != (0x2700 | rb << 4 | ra) ||
	    w[11] != (0x9900 | ga << 4 | rb) || w[12] != dis || w[13] != 0xfc65)
		return;
	const uint32_t lim = w[3], a = c->g[ga] + ((dis & 0xfff) | ((dis & 0x4000) ? 0xfffff000u : 0));
	if (!c->g[ga] || !pg_rd(c, a) || !pg_wr(c, a))
		return;
	const uint32_t v = rd32(c, a);
	if ((int32_t)v > (int32_t)lim)
		return;
	const int32_t turn = 10 * (int32_t)c->cc1;
	if (c->icount <= turn)
		return;
	uint32_t n = lim - v;   // (the turns through the body but the last: left to the interpreter)
	const uint32_t room = (uint32_t)((c->icount - 1) / turn);
	if (n > room)
		n = room;
	if (!n)
		return;
	const uint32_t x = v + n, fp = GET_FP;
	wr32(c, a, x);
	c->l[(ra + fp) & 0x3f] = c->l[(rb + fp) & 0x3f] = x;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK);   // (SUM x - 1 + 1, then MOV: Z, N)
	sr |= x == 0 ? (C_MASK | Z_MASK) : 0;
	sr |= x == 0x80000000u ? V_MASK : 0;
	sr |= SIGN_TO_N(x);
	SR = sr;
	c->icount -= (int32_t)n * turn;
}

// the conditions of the loops below: not in a delay slot, no trace, H clear, no interrupt to look at
#define LIB_OK(c) (!s_nolib && !(c)->delay_slot_taken && !((c)->g[1] & (T_MASK | H_MASK)) && \
	!((c)->powerdown | (uint32_t)(c)->intblock | (c)->timer_int_pending | ((c)->g[ISR_REGISTER] & 0x7f)))
static int lib_code(e132xs_t *c, uint32_t T, const uint16_t *code, int n)
{
	for (int i = 0; i < n; i++)
		if (pr16(c, T + 2 * (uint32_t)i) != code[i])
			return 0;
	return 1;
}
static inline int pg_rd2(const e132xs_t *c, uint32_t a, uint32_t b) { return pg_rd(c, a) && pg_rd(c, b); }

// A checksum (Hidden Catch, Hidden Catch 2, Land Breaker: a third to two thirds of their time): two bytes of each
// four added to a 16-bit sum, run when the BN back to T was just taken (each turn 13 cycles, the last to the interpreter)
//     T: MOV L5, L8      ADDI L8, 4      LDBU.N L4, L5, 1      MASK L3, L9, 0xffff      MASK L4, L4, 0xffff
//        ADD L3, L4      LDBU.D L4, L5, 0      MASK L4, L4, 0xffff      ADD L3, L4      MASK L9, L3, 0xffff
//        CMP L8, L0      BN T
static void loop_csum4(e132xs_t *c)
{
	static const uint16_t code[22] = { 0x2758, 0x6a84, 0x9754, 0x1001, 0x1739, 0x8000, 0xffff, 0x1744, 0x8000, 0xffff,
	                                   0x2b34, 0x9354, 0x1000, 0x1744, 0x8000, 0xffff, 0x2b34, 0x1793, 0x8000, 0xffff,
	                                   0x2380, 0xf855 };
	const uint32_t T = PC;
	if (!lib_code(c, T, code, 22))
		return;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r0 = &l[fp & 0x3f], *const r3 = &l[(3 + fp) & 0x3f], *const r4 = &l[(4 + fp) & 0x3f];
	uint32_t *const r5 = &l[(5 + fp) & 0x3f], *const r8 = &l[(8 + fp) & 0x3f], *const r9 = &l[(9 + fp) & 0x3f];
	const int32_t turn = 13 * (int32_t)c->cc1;
	const uint32_t end = *r0;
	int32_t icount = c->icount;
	uint32_t p = *r8, sum = *r9, s3 = 0, b1 = 0;
	int ran = 0;
	while (icount > turn && (int32_t)(p + 4) < (int32_t)end) {
		if (!p || !(p + 1) || !pg_rd2(c, p, p + 1))
			break;
		b1 = rd8(c, p + 1);
		s3 = (sum & 0xffff) + rd8(c, p) + b1;
		sum = s3 & 0xffff;
		p += 4;
		icount -= turn;
		ran = 1;
	}
	if (!ran)
		return;
	*r5 = p - 3;
	*r8 = p;
	*r4 = b1;
	*r3 = s3;
	*r9 = sum;
	// CMP L8, L0 (less: N, the BN taken)
	const uint64_t tmp = (uint64_t)p - (uint64_t)end;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK);
	sr |= (uint32_t)(((tmp ^ p) & (p ^ end) & 0x80000000u) >> 28);
	sr |= p < end ? C_MASK : 0;
	sr |= N_MASK;
	SR = sr;
	c->icount = icount;
}

// The same with a byte count (Hidden Catch 2000, Penfan Girls: four fifths of their time), when the BR back to T was
// just taken (each turn 19 cycles, the last to the interpreter):
//     T: MOVI L5, 2
//     I: LDBU.N L3, L0, 1      ADD L6, L3      ANDNI L6, 0xffff0000      ADDI L5, -1      BE n      BR I
//     n: ADDI L4, -4      BE out      ADDI L0, 2      BR T
static void loop_csum2(e132xs_t *c)
{
	static const uint16_t code[13] = { 0x6652, 0x9703, 0x1001, 0x2b63, 0x7763, 0x0000, 0x6b5f, 0xf202, 0xfc71, 0x6b4c,
	                                   0xf204, 0x6a02, 0xfc67 };
	const uint32_t T = PC;
	if (!lib_code(c, T, code, 13))
		return;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r0 = &l[fp & 0x3f], *const r3 = &l[(3 + fp) & 0x3f], *const r4 = &l[(4 + fp) & 0x3f];
	uint32_t *const r5 = &l[(5 + fp) & 0x3f], *const r6 = &l[(6 + fp) & 0x3f];
	const int32_t turn = 19 * (int32_t)c->cc1;
	int32_t icount = c->icount;
	uint32_t p = *r0, sum = *r6, cnt = *r4, b1 = 0;
	int ran = 0;
	while (icount > turn && cnt != 4) {
		if (!p || !(p + 1) || !pg_rd2(c, p, p + 1))
			break;
		b1 = rd8(c, p + 1);
		sum = (((sum + rd8(c, p)) & 0xffff) + b1) & 0xffff;
		p += 4;
		cnt -= 4;
		icount -= turn;
		ran = 1;
	}
	if (!ran)
		return;
	*r0 = p;
	*r3 = b1;
	*r4 = cnt;
	*r5 = 0;
	*r6 = sum;
	// ADDI L0, 2 (p - 2 + 2)
	const uint32_t old = p - 2;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK);
	sr |= (uint32_t)(((uint64_t)old + 2) >> 32);
	sr |= ((2u ^ p) & (old ^ p) & 0x80000000u) >> 28;
	sr |= p == 0 ? Z_MASK : 0;
	sr |= SIGN_TO_N(p);
	SR = sr;
	c->icount = icount;
}

// Half brightness, two RGB555 pixels a word, two words a turn (Hidden Catch: half its time), when the BNE back to T was
// just taken (each turn 23 cycles, the last to the interpreter):
//     T: LDD.R L3, L0      MOV L5, L3      ANDNI L5, 0x83e083e0      ANDNI L3, 0xfc1ffc1f      SHRI L5, 1      SHRI L3, 1
//        ANDNI L5, 0x83e083e0      ANDNI L3, 0xfc1ffc1f      ADD L3, L5      (the same for L4)
//        STD.N L3, L0, 8      ADDI L6, -1      BNE T
static void loop_halve(e132xs_t *c)
{
	static const uint16_t code[37] = {
		0xd303, 0x2753, 0x7751, 0x83e0, 0x83e0, 0x7731, 0xfc1f, 0xfc1f, 0xa251, 0xa231, 0x7751, 0x83e0, 0x83e0, 0x7731,
		0xfc1f, 0xfc1f, 0x2b35, 0x2754, 0x7751, 0x83e0, 0x83e0, 0x7741, 0xfc1f, 0xfc1f, 0xa251, 0xa241, 0x7751, 0x83e0,
		0x83e0, 0x7741, 0xfc1f, 0xfc1f, 0x2b45, 0x9f03, 0x3009, 0x6b6f, 0xf337 };
	const uint32_t T = PC;
	if (!lib_code(c, T, code, 37))
		return;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r0 = &l[fp & 0x3f], *const r3 = &l[(3 + fp) & 0x3f], *const r4 = &l[(4 + fp) & 0x3f];
	uint32_t *const r5 = &l[(5 + fp) & 0x3f], *const r6 = &l[(6 + fp) & 0x3f];
	const int32_t turn = 23 * (int32_t)c->cc1;
	int32_t icount = c->icount;
	uint32_t p = *r0, cnt = *r6, x3 = 0, x4 = 0, a4 = 0;
	int ran = 0;
	while (icount > turn && cnt != 1) {
		if (!p || !pg_rd2(c, p, p + 4) || !pg_wr(c, p) || !pg_wr(c, p + 4))
			break;
		const uint32_t w3 = rd32(c, p), w4 = rd32(c, p + 4);
		x3 = (((w3 & 0x03e003e0u) >> 1) & 0x03e003e0u) + (((w3 & 0x7c1f7c1fu) >> 1) & 0x7c1f7c1fu);
		a4 = ((w4 & 0x7c1f7c1fu) >> 1) & 0x7c1f7c1fu;
		x4 = (((w4 & 0x03e003e0u) >> 1) & 0x03e003e0u) + a4;
		wr32(c, p, x3);
		wr32(c, p + 4, x4);
		p += 8;
		cnt--;
		icount -= turn;
		ran = 1;
	}
	if (!ran)
		return;
	*r0 = p;
	*r3 = x3;
	*r4 = x4;
	*r5 = a4;
	*r6 = cnt;
	// ADDI L6, -1 (cnt + 1 - 1, not 0)
	const uint32_t old = cnt + 1;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK);
	sr |= old != 0 ? C_MASK : 0;
	sr |= ((0xffffffffu ^ cnt) & (old ^ cnt) & 0x80000000u) >> 28;
	sr |= SIGN_TO_N(cnt);
	SR = sr;
	c->icount = icount;
}

// how many of n rounds of bpr bytes from address a stay in one host block (mask a 2^k - 1: a mirrored page wraps)
static inline uint32_t fl_mask_rounds(uint32_t a, uint32_t mask, uint32_t bpr, uint32_t n)
{
	if ((mask + 1) & mask)
		return 0;
	if (mask == 0xffffffffu)
		return n;
	const uint32_t room = (mask - (a & mask) + 1) / bpr;
	return room < n ? room : n;
}

// a word stored to a skip15 page (wq): the 16-bit halves with bit 15 clear stored, the others dropped
static inline void fl_store_q15(uint32_t *p, uint32_t v)
{
	if (!(v & 0x80000000u))
		((uint16_t *)p)[1] = (uint16_t)(v >> 16);
	if (!(v & 0x8000))
		((uint16_t *)p)[0] = (uint16_t)v;
}

// A double-word copy (Puzzle King, Iron Fortress, Raccoon World), loop_fast's form with LDD.N / STD.N:
//     T: LDD.N Ls, Ld, 8      ADDI Lc, imm      A: DBNE T      STD.N Ls', Ld', 8
// called right after the DBNE at A was taken (the store in its delay slot next), rounds of 7 cycles run while the
// DBNE stays taken, the pointers have memory behind them and are not 0; it leaves at the same place.
static void loop_dcopy(e132xs_t *c)
{
	const uint32_t A = PC - 2, T = c->delay_pc, fp = GET_FP;
	const uint32_t wl = pr16(c, T), wa = pr16(c, T + 4), ws = pr16(c, A + 2);
	if ((wl >> 8) != 0x97 || pr16(c, T + 2) != 0x3009 || (ws >> 8) != 0x9f || pr16(c, A + 4) != 0x3009)
		return;
	uint32_t imm;
	if ((wa >> 8) == 0x6a && (wa & 0x0f))
		imm = wa & 0x0f;
	else if ((wa >> 8) == 0x6b && ((wa & 0x0f) == 0 || (wa & 0x0f) >= 4))
		imm = (uint32_t)s_immediate_values[wa & 0x0f];
	else
		return;
	const uint32_t ldd = (((wl >> 4) & 15) + fp) & 0x3f, lds = ((wl & 15) + fp) & 0x3f, lds1 = (lds + 1) & 0x3f;
	const uint32_t std_ = (((ws >> 4) & 15) + fp) & 0x3f, sts = ((ws & 15) + fp) & 0x3f, sts1 = (sts + 1) & 0x3f;
	const uint32_t cnt = (((wa >> 4) & 15) + fp) & 0x3f;
	{   // (the pointers, the count and the loaded pair apart; the stored pair not a pointer or the count)
		const uint32_t r[5] = { ldd, std_, cnt, lds, lds1 };
		for (int i = 0; i < 5; i++)
			for (int j = i + 1; j < 5; j++)
				if (r[i] == r[j])
					return;
		if (sts == ldd || sts == std_ || sts == cnt || sts1 == ldd || sts1 == std_ || sts1 == cnt)
			return;
	}
	uint32_t *const l = c->l;
	const int32_t round = 7 * (int32_t)c->cc1;
	int32_t icount = c->icount;
	uint32_t sp = l[std_], lp = l[ldd], cv = l[cnt];
	int ran = 0;
	const int m0 = sts == lds ? 1 : sts == lds1 ? 2 : 0, m1 = sts1 == lds ? 1 : sts1 == lds1 ? 2 : 0;
	while (icount > round && cv + imm != 0) {
		if (!sp || !lp)
			break;
		{   // whole rounds at once: both pointers (and their second words) inside one page with host memory behind it
			uint32_t n = (uint32_t)(icount - 1) / (uint32_t)round;
			n = fl_count_rounds(cv, imm, n);
			n = fl_page_rounds(sp, 8, n);
			n = fl_page_rounds(sp + 4, 8, n);
			n = fl_page_rounds(lp, 8, n);
			n = fl_page_rounds(lp + 4, 8, n);
			if (((sp ^ (sp + 4)) | (lp ^ (lp + 4))) >> E132XS_PAGE_SHIFT)
				n = 0;
			if (n >= 2) {
				const e132xs_page *wp = &c->wr[sp >> E132XS_PAGE_SHIFT], *rp = &c->rd[lp >> E132XS_PAGE_SHIFT];
				const int q15 = !wp->base;
				if (q15)
					wp = c->wq ? &c->wq[sp >> E132XS_PAGE_SHIFT] : wp;
				if (rp->base && wp->base) {
					const uint32_t as = sp & ~3u, al = lp & ~3u;
					n = fl_mask_rounds(as, wp->mask, 8, n);
					n = fl_mask_rounds(al, rp->mask, 8, n);
					if (n >= 2) {
						PGW(c, sp);
						uint32_t *dp = (uint32_t *)(wp->base + (as & wp->mask));
						const uint32_t *sw = (const uint32_t *)(rp->base + (al & rp->mask));
						uint32_t s0 = l[sts], s1 = l[sts1], x0 = l[lds], x1 = l[lds1];
						if (m0 == 1 && m1 == 2 && !q15) {   // (the usual copy: the pair loaded last round is stored)
							for (uint32_t i = 0; i < n; i++, dp += 2, sw += 2) {
								dp[0] = s0;
								dp[1] = s1;
								s0 = sw[0];
								s1 = sw[1];
							}
							x0 = s0;
							x1 = s1;
						} else if (m0 == 1 && m1 == 2 && ((uintptr_t)(dp + 2 * n) <= (uintptr_t)sw ||
						                                   (uintptr_t)(sw + 2 * n) <= (uintptr_t)dp)) {   // (q15, apart)
							lf_stq(dp, s0);
							lf_stq(dp + 1, s1);
							lf_q15_copy(dp + 2, sw, 2 * n - 2);
							x0 = sw[2 * n - 2];
							x1 = sw[2 * n - 1];
							dp += 2 * n;
							sw += 2 * n;
						} else {
							for (uint32_t i = 0; i < n; i++, dp += 2, sw += 2) {
								if (!q15) {
									dp[0] = s0;
									dp[1] = s1;
								} else {
									fl_store_q15(dp, s0);
									fl_store_q15(dp + 1, s1);
								}
								x0 = sw[0];
								x1 = sw[1];
								if (m0)
									s0 = m0 == 1 ? x0 : x1;
								if (m1)
									s1 = m1 == 1 ? x0 : x1;
							}
						}
						l[lds] = x0;
						l[lds1] = x1;
						sp += 8 * n;
						lp += 8 * n;
						cv += n * imm;
						icount -= (int32_t)n * round;
						ran = 1;
						continue;
					}
				}
			}
		}
		if (!pg_wr(c, sp) || !pg_wr(c, sp + 4) || !pg_rd2(c, lp, lp + 4))
			break;
		wr32(c, sp, l[sts]);
		wr32(c, sp + 4, l[sts1]);
		sp += 8;
		l[lds] = rd32(c, lp);
		l[lds1] = rd32(c, lp + 4);
		lp += 8;
		cv += imm;
		icount -= round;
		ran = 1;
	}
	if (!ran)
		return;
	l[std_] = sp;
	l[ldd] = lp;
	l[cnt] = cv;
	{   // (the last ADDI's flags; not 0)
		const uint32_t dreg = cv - imm;
		const uint64_t tmp = (uint64_t)imm + dreg;
		uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK);
		sr |= (uint32_t)(tmp >> 32) & 1;
		sr |= (uint32_t)(((imm ^ tmp) & (dreg ^ tmp) & 0x80000000u) >> 28);
		sr |= SIGN_TO_N(cv);
		SR = sr;
	}
	c->icount = icount;
}

// A mirrored row with a transparent pen (Fortress 2 Blue Arcade, Link Pipe, Raccoon World), when the BNE back to T
// was just taken (each pixel 9 cycles, the last to the interpreter):
//     T: LDHU.D L5, L2, 0      CMPBI L5, 0x8000      BNE skip      STHU.D L5, L9, 0
//  skip: ADDI L2, -2      ADDI L9, 2      ADDI L6, -1      BNE T
static void loop_mirror(e132xs_t *c)
{
	static const uint16_t code[11] = { 0x9325, 0x2000, 0x7352, 0x8000, 0xf304, 0x9b95, 0x2000, 0x6b2e, 0x6a92, 0x6b6f,
	                                   0xf36b };
	const uint32_t T = PC;
	if (!lib_code(c, T, code, 11))
		return;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r2 = &l[(2 + fp) & 0x3f], *const r5 = &l[(5 + fp) & 0x3f], *const r6 = &l[(6 + fp) & 0x3f];
	uint32_t *const r9 = &l[(9 + fp) & 0x3f];
	const int32_t px = 9 * (int32_t)c->cc1;
	int32_t icount = c->icount;
	uint32_t s = *r2, d = *r9, cnt = *r6, v = *r5;
	int ran = 0;
	while (icount > px && cnt != 1) {
		if (!s || !pg_rd(c, s))
			break;
		const uint32_t x = rd16(c, s);
		if (!(x & 0x8000)) {
			if (!d || !pg_wr(c, d))
				break;
			wr16(c, d, (uint16_t)x);
		}
		v = x;
		s -= 2;
		d += 2;
		cnt--;
		icount -= px;
		ran = 1;
	}
	if (!ran)
		return;
	*r2 = s;
	*r5 = v;
	*r6 = cnt;
	*r9 = d;
	// ADDI L6, -1 (cnt + 1 - 1, not 0)
	const uint32_t old = cnt + 1;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK);
	sr |= old != 0 ? C_MASK : 0;
	sr |= ((0xffffffffu ^ cnt) & (old ^ cnt) & 0x80000000u) >> 28;
	sr |= SIGN_TO_N(cnt);
	SR = sr;
	c->icount = icount;
}

// Two sums of bytes kept in memory words (Iron Fortress: half its time), four bytes a turn, a count up to a word:
//     T: LDBU.N L4, L5, 1      LDW.R L3, Le      ADD L3, L4      STW.R L3, Le      LDBU.N L4, L5, 1      ADD L3, L4
//        STW.R L3, Le      (the same with L6)      LDW.D L3, Lf, 4      ADDI Lc, 1      CMP Lc, L3
//     A: DBN T      ADDI Ld, 4
// called right after the DBN at A was taken (the ADDI in its delay slot next), turns of 20 cycles; it leaves at the
// same place before a turn whose DBN would fall through (the limit word not one the turn writes) or that it cannot run
static void loop_csum_pair(e132xs_t *c)
{
	static const uint16_t code[24] = { 0x9754, 0x1001, 0xd1e3, 0x2b34, 0xd9e3, 0x9754, 0x1001, 0x2b34, 0xd9e3, 0x9754,
	                                   0x1001, 0xd163, 0x2b34, 0xd963, 0x9754, 0x1001, 0x2b34, 0xd963, 0x93f3, 0x3004,
	                                   0x6ac1, 0x23c3, 0xe853, 0x6ad4 };
	const uint32_t T = c->delay_pc;
	if (PC - 2 - T != 0x2c || !lib_code(c, T, code, 24))
		return;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r3 = &l[(3 + fp) & 0x3f], *const r4 = &l[(4 + fp) & 0x3f], *const r5 = &l[(5 + fp) & 0x3f];
	uint32_t *const r6 = &l[(6 + fp) & 0x3f], *const rc = &l[(0xc + fp) & 0x3f], *const rd = &l[(0xd + fp) & 0x3f];
	uint32_t *const re = &l[(0xe + fp) & 0x3f], *const rf = &l[(0xf + fp) & 0x3f];
	const int32_t turn = 20 * (int32_t)c->cc1;
	const uint32_t pe = *re, p6 = *r6, pl = *rf + 4;
	if (!pe || !p6 || !*rf || ((pl ^ pe) & ~3u) == 0 || ((pl ^ p6) & ~3u) == 0 || !pg_rd(c, pe) || !pg_wr(c, pe) ||
	    !pg_rd(c, p6) || !pg_wr(c, p6) || !pg_rd(c, pl))
		return;
	int32_t icount = c->icount;
	uint32_t p = *r5, cnt = *rc, lim = 0, b3 = 0;
	int ran = 0;
	while (icount > turn) {
		lim = rd32(c, pl);
		if ((int32_t)(cnt + 1) >= (int32_t)lim || !p || p + 3 < p || !pg_rd2(c, p, p + 3))
			break;
		uint32_t x = rd32(c, pe) + rd8(c, p);
		wr32(c, pe, x);
		x += rd8(c, p + 1);
		wr32(c, pe, x);
		x = rd32(c, p6) + rd8(c, p + 2);
		wr32(c, p6, x);
		b3 = rd8(c, p + 3);
		wr32(c, p6, x + b3);
		p += 4;
		cnt++;
		*rd += 4;   // (the delay slot's ADDI; its flags the CMP's)
		icount -= turn;
		ran = 1;
	}
	if (!ran)
		return;
	lim = rd32(c, pl);
	*r3 = lim;
	*r4 = b3;
	*r5 = p;
	*rc = cnt;
	// CMP Lc, L3 (less: N, the DBN taken)
	const uint64_t tmp = (uint64_t)cnt - (uint64_t)lim;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	sr |= (uint32_t)(((tmp ^ cnt) & (cnt ^ lim) & 0x80000000u) >> 28);
	sr |= cnt < lim ? C_MASK : 0;
	sr |= N_MASK;
	SR = sr;
	c->icount = icount;
}

// A rectangle of words (Hidden Catch: half its time; Steal See, Link Pipe, Hidden Catch 2 / 2000), its rows' width in
// pixels (two a word):
//     T: MOV L7, L8
//     I: LDW.P L5, L2      ADDI L7, -2      DBNE I      STW.P L5, La
//        ADDI L9, -1      A: DBNE T      ADD La, Lb
// called right after the DBNE at A was taken (the ADD in its delay slot next), rows of 5 w + 4 cycles (w words) run
// while that DBNE stays taken; it leaves at the same place
static void loop_rect(e132xs_t *c)
{
	static const uint16_t code[8] = { 0x2778, 0xd525, 0x6b7e, 0xe37b, 0xdda5, 0x6b9f, 0xe373, 0x2bab };
	const uint32_t T = c->delay_pc;
	// (the registers as there, or (E1_NORECT2=1: not) others in the same words: MOV Li, Lw / LDW.P Ls, Lv / ADDI Li, -k
	// (k 1, 2 or 4) / DBNE / STW.P Ld, Lv / ADDI Lr, -1 / DBNE / ADD Ld, Lt, seven registers apart: Fortress 2's
	// 0x9e7a, the count in words)
	uint32_t ri = 7, rw = 8, rs = 2, rv = 5, rr = 9, rd = 0xa, rt = 0xb, k = 2;
	if (!lib_code(c, T, code, 8)) {
		if (s_norect2)
			return;
		uint16_t w[8];
		for (int i = 0; i < 8; i++)
			w[i] = pr16(c, T + 2 * (uint32_t)i);
		if ((w[0] >> 8) != 0x27 || (w[1] >> 8) != 0xd5 || (w[2] >> 8) != 0x6b || w[3] != 0xe37b || (w[4] >> 8) != 0xdd ||
		    w[5] >> 8 != 0x6b || w[6] != 0xe373 || (w[7] >> 8) != 0x2b || (w[5] & 15) != 0xf)
			return;
		const uint32_t ki = w[2] & 15;
		k = ki == 0xf ? 1 : ki == 0xe ? 2 : ki == 0xc ? 4 : 0;
		ri = (w[0] >> 4) & 15, rw = w[0] & 15, rs = (w[1] >> 4) & 15, rv = w[1] & 15, rr = (w[5] >> 4) & 15;
		rd = (w[4] >> 4) & 15, rt = w[7] & 15;
		if (!k || ((w[2] >> 4) & 15) != ri || (w[4] & 15) != rv || ((w[7] >> 4) & 15) != rd)
			return;
		const uint32_t regs = 1u << ri | 1u << rw | 1u << rs | 1u << rv | 1u << rr | 1u << rd | 1u << rt;
		if (__builtin_popcount(regs) != 7)
			return;
	}
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
	uint32_t *const r2 = &l[(rs + fp) & 0x3f], *const r5 = &l[(rv + fp) & 0x3f], *const r7 = &l[(ri + fp) & 0x3f];
	uint32_t *const r9 = &l[(rr + fp) & 0x3f], *const ra = &l[(rd + fp) & 0x3f];
	const uint32_t width = l[(rw + fp) & 0x3f], stride = l[(rt + fp) & 0x3f];
	if (width % k || width < k || width > 0x1000 * k)
		return;
	const uint32_t w = width / k, c1 = c->cc1;
	const int32_t row = (int32_t)((5 * w + 4) * c1);
	int32_t icount = c->icount;
	uint32_t s = *r2, d = *ra, rows = *r9, v = *r5;
	int ran = 0;
	while (icount > row && rows != 1) {
		const uint32_t d0 = d + stride;   // (the delay slot's ADD)
		const uint32_t se = s + 4 * (w - 1), de = d0 + 4 * (w - 1);
		if (!s || !d0 || se < s || de < d0 || !pg_rd2(c, s, se) || !pg_wr(c, d0) || !pg_wr(c, de) ||
		    (s >> E132XS_PAGE_SHIFT) != (se >> E132XS_PAGE_SHIFT) || (d0 >> E132XS_PAGE_SHIFT) != (de >> E132XS_PAGE_SHIFT))
			break;
		d = d0;
		{
			const e132xs_page *rp = &c->rd[s >> E132XS_PAGE_SHIFT], *wp = &c->wr[d >> E132XS_PAGE_SHIFT];
			const int q15 = !wp->base;
			if (q15 && c->wq)
				wp = &c->wq[d >> E132XS_PAGE_SHIFT];
			const uint32_t as = s & ~3u, ad = d & ~3u;
			if (wp->base && fl_mask_rounds(as, rp->mask, 4 * w, 1) && fl_mask_rounds(ad, wp->mask, 4 * w, 1)) {
				// the row with host pointers, the page's write count bumped once
				PGW(c, d);
				const uint32_t *sw = (const uint32_t *)(rp->base + (as & rp->mask));
				uint32_t *dw = (uint32_t *)(wp->base + (ad & wp->mask));
				uint32_t x = v;
				if (!q15)
					for (uint32_t i = 0; i < w; i++) {
						x = sw[i];
						dw[i] = x;
					}
				else if ((uintptr_t)(dw + w) <= (uintptr_t)sw || (uintptr_t)(sw + w) <= (uintptr_t)dw) {
					x = sw[w - 1];   // (apart: the last word read before any store)
					lf_q15_copy(dw, sw, w);
				} else
					for (uint32_t i = 0; i < w; i++) {
						x = sw[i];
						fl_store_q15(dw + i, x);
					}
				v = x;
				s += 4 * w;
				d += 4 * w;
			} else
				for (uint32_t i = 0; i < w; i++) {
					v = rd32(c, s);
					s += 4;
					wr32(c, d, v);
					d += 4;
				}
		}
		rows--;
		icount -= row;
		ran = 1;
	}
	if (!ran)
		return;
	*r2 = s;
	*r5 = v;
	*r7 = 0;
	*r9 = rows;
	*ra = d;
	// ADDI L9, -1 (rows + 1 - 1, not 0)
	const uint32_t old = rows + 1;
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK);
	sr |= old != 0 ? C_MASK : 0;
	sr |= ((0xffffffffu ^ rows) & (old ^ rows) & 0x80000000u) >> 28;
	sr |= SIGN_TO_N(rows);
	SR = sr;
	c->icount = icount;
}

// The Eolith library's depacker (aPLib's, L0 the packed bytes, L9 the output, L8 the bits' tag, L10 the last offset;
// Fortress 2's scene data, 150-180K instructions in one frame), one of its tokens at a time:
//     A: LDBU.N L0, L12, 1      ANDNI L5, 0xff      OR L5, L12      STBU.N L9, L12, 1      (a literal)
//     L: CMPI L2, 0      BE T      MOVI L13, 1      CALL L14, L2, 0      CMPI L13, 0      BE end
//     T: the token: its bits (GB: ANDNI L8, 0xffffff00 ... ORI SR, 1 / ANDNI SR, 1: C the bit) and its copy (LDBU.N
//        Lp, L6, 1      STBU.N L9, L6, 1      ADDI L7, -1      BNE), back to A or L
// Called with PC = T (the BE before it, or the JIT's run loop there), nothing pending (no interrupt block, line, timer or
// power down), no trace or delay slot, H clear: the token, worked out first with no writes, runs when its cycles leave
// some in the segment, with the interpreter's memory, register and flag effects and cycles, and leaves at L. The end of
// the data, pointers 0 or memory that is not plain RAM / ROM: left to the interpreter (nothing done). E1_NODPK=1: not
static int s_nodpk;
static int s_nodpkc;   // (E1_NODPKC=1: a match's copy over a segment's end one step at a time, as before)
static const uint16_t s_dpk_code[139] = {   // (from A; 0xffff: a bit's 19 words, s_dpk_bit)
	0x970c, 0x1001, 0x7752, 0x00ff, 0x3b5c, 0x9f9c, 0x1001, 0x6220, 0xf20c, 0x66d1, 0xefe2, 0x0000, 0x62d0, 0xf280, 0x02d2, 0xffff,
	0xf53b, 0xffff, 0xf580, 0x00ee, 0x3f55, 0xffff, 0xf580, 0x021e, 0xffff, 0x5355, 0xffff, 0x5355, 0xffff, 0x5355, 0xffff, 0x5355,
	0x6250, 0xf20a, 0x27b9, 0x4bb5, 0x97bc, 0x1000, 0xfc06, 0x27c5, 0x77c3, 0xff00, 0x9f9c, 0x1001, 0x7752, 0x00ff, 0x3b5c, 0xfcff,
	0xfeb1, 0x6651, 0xffff, 0x5355, 0xffff, 0xf431, 0x6b5e, 0xf366, 0x6671, 0xffff, 0x5377, 0xffff, 0xf431, 0x27b9, 0x4bba, 0x97b6,
	0x1001, 0x9f96, 0x1001, 0x6b7f, 0xf375, 0xfcff, 0xfdf5, 0x6b5f, 0xaa58, 0x970c, 0x1001, 0x7752, 0x00ff, 0x3b5c, 0x27a5, 0x6671,
	0xffff, 0x5377, 0xffff, 0xf431, 0x6352, 0x7d00, 0xf522, 0x6352, 0x0500, 0xf416, 0x6a71, 0x27b9, 0x4bb5, 0x97b6, 0x1001, 0x9f96,
	0x1001, 0x6b7f, 0xf375, 0xfcff, 0xfd71, 0x6352, 0x007f, 0xf702, 0x6a72, 0x27b9, 0x4bb5, 0x97b6, 0x1001, 0x9f96, 0x1001, 0x6b7f,
	0xf375, 0xfcff, 0xfd55, 0x970c, 0x1001, 0x7752, 0x00ff, 0x3b5c, 0x66b2, 0x3f77, 0xa2c1, 0xf21e, 0x537b, 0x7752, 0x00ff, 0x3b5c,
	0x27a5, 0x27b9, 0x4bb5, 0x97b6, 0x1001, 0x9f96, 0x1001, 0x6b7f, 0xf375, 0xfcff, 0xfd25,
};
// a bit: ANDNI L8, 0xffffff00; ADD L8, L8; CMPI L8, 0x100; BNE b / LDBU.N L0, L8, 1; BN a / ADD L8, L8; ADDI L8, 1; BR b
// / a: ADD L8, L8 / b: CMPI L8, 0xff; BLE z / ORI SR, 1; BR e / z: ANDNI SR, 1 / e:
static const uint16_t s_dpk_bit[19] = { 0x7783, 0xff00, 0x2b88, 0x6382, 0x0100, 0xf30e, 0x9708, 0x1001, 0xf806, 0x2b88,
	0x6a81, 0xfc02, 0x2b88, 0x6382, 0x00ff, 0xfa04, 0x7811, 0xfc02, 0x7411 };
#define DPK_T 0x1e        // (T - A)
#define DPK_END 0x2ea     // (the words' end - A)
static uint32_t s_dpk_at = ~0u, s_dpk_pg, s_dpk_lg;   // (A where the words were last found, its page's and line's writes then)
// the depacker's words at T - DPK_T (A)
static int dpk_code(e132xs_t *c, uint32_t T)
{
	const uint32_t A = T - DPK_T;
	const int one = c->pgw && c->lgw && (A >> 12) == ((A + DPK_END - 1) >> 12) && (A >> E132XS_PAGE_SHIFT) == ((A + DPK_END - 1) >> E132XS_PAGE_SHIFT);
	if (one && s_dpk_at == A && c->pgw[A >> E132XS_PAGE_SHIFT] == s_dpk_pg && c->lgw[E132XS_LINE(A)] == s_dpk_lg)
		return 1;   // (no write in its page or line since)
	uint32_t a = A;
	int ok = 1;
	for (unsigned i = 0; ok && i < sizeof(s_dpk_code) / sizeof(s_dpk_code[0]); i++)
		if (s_dpk_code[i] == 0xffff) {
			for (unsigned j = 0; ok && j < 19; j++, a += 2)
				ok = pr16(c, a) == s_dpk_bit[j];
		} else {
			ok = pr16(c, a) == s_dpk_code[i];
			a += 2;
		}
	if (!ok) {
		if (s_dpk_at == A)
			s_dpk_at = ~0u;   // (written over: the JIT's blocks there again)
		return 0;
	}
	if (one) {
		s_dpk_at = A;
		s_dpk_pg = c->pgw[A >> E132XS_PAGE_SHIFT];
		s_dpk_lg = c->lgw[E132XS_LINE(A)];
	}
	return 1;
}
// pages of [a, a + n) all host memory (rd / wr)
static int dpk_pages(const e132xs_page *pt, uint32_t a, uint32_t n)
{
	if (!a || a + n < a)
		return 0;
	for (uint32_t p = a >> E132XS_PAGE_SHIFT; p <= (a + n - 1) >> E132XS_PAGE_SHIFT; p++)
		if (!pt[p].base)
			return 0;
	return 1;
}
// the words as instructions (from A, by halfword; built once from s_dpk_code: k 0 not one of them or not an
// instruction's start), for dpk_steps
enum { DK_NONE, DK_MOV, DK_ADD, DK_SUB, DK_ADDC, DK_OR, DK_XOR, DK_CMPI, DK_MOVI, DK_ADDI, DK_ANDNI, DK_ANDNISR, DK_ORISR,
       DK_SHLI, DK_SHRI, DK_LDBU, DK_STBU, DK_B, DK_BR };
typedef struct {
	uint8_t k, d, s, len;   // (DK_B: s the condition, d 1 when set)
	uint16_t op;
	uint32_t imm;           // (branches: the target - A)
} dpk_u;
static dpk_u s_dpk_u[DPK_END / 2];
static int s_dpk_built;
static void dpk_build(void)
{
	uint16_t w[DPK_END / 2 + 2] = { 0 };
	unsigned n = 0;
	for (unsigned i = 0; i < sizeof(s_dpk_code) / sizeof(s_dpk_code[0]); i++)
		if (s_dpk_code[i] == 0xffff)
			for (unsigned j = 0; j < 19; j++)
				w[n++] = s_dpk_bit[j];
		else
			w[n++] = s_dpk_code[i];
	memset(s_dpk_u, 0, sizeof(s_dpk_u));
	for (unsigned i = 0; i < n;) {
		const uint32_t op = w[i], hi = op >> 8, d = (op >> 4) & 15, s = op & 15, w1 = w[i + 1];
		dpk_u u = { 0, (uint8_t)d, (uint8_t)s, 1, (uint16_t)op, 0 };
		uint32_t limm = s_immediate_values[s];   // (decode_immediate_s)
		unsigned llen = 1;
		if (s == 0)
			limm = 16;
		else if (s == 1)
			limm = (uint32_t)w1 << 16 | w[i + 2], llen = 3;
		else if (s == 2)
			limm = w1, llen = 2;
		else if (s == 3)
			limm = 0xffff0000u | w1, llen = 2;
		switch (hi) {
		case 0x27: u.k = DK_MOV; break;
		case 0x2b: u.k = DK_ADD; break;
		case 0x4b: u.k = DK_SUB; break;
		case 0x53: u.k = DK_ADDC; break;
		case 0x3b: u.k = DK_OR; break;
		case 0x3f: u.k = DK_XOR; break;
		case 0x62: u.k = DK_CMPI, u.imm = s; break;
		case 0x63: u.k = DK_CMPI, u.imm = limm, u.len = (uint8_t)llen; break;
		case 0x66: u.k = DK_MOVI, u.imm = s; break;
		case 0x6a: if (s) u.k = DK_ADDI, u.imm = s; break;   // (ADDI's 0 form: C's, not here)
		case 0x6b: u.k = DK_ADDI, u.imm = limm, u.len = (uint8_t)llen; break;
		case 0x74: if (d == SR_REGISTER) u.k = DK_ANDNISR, u.imm = s; break;
		case 0x77: u.k = DK_ANDNI, u.imm = s == 0xf ? 0x7fffffffu : limm, u.len = (uint8_t)llen; break;
		case 0x78: if (d == SR_REGISTER) u.k = DK_ORISR, u.imm = s; break;
		case 0xa2: u.k = DK_SHRI, u.imm = s; break;
		case 0xaa: u.k = DK_SHLI, u.imm = s; break;
		case 0x97: case 0x9f:   // (LDBU.N / STBU.N, one word of displacement)
			if ((w1 & 0x3000) == 0x1000 && !(w1 & 0x8000))
				u.k = hi == 0x97 ? DK_LDBU : DK_STBU, u.imm = (w1 & 0xfff) | ((w1 & 0x4000) ? 0xfffff000u : 0), u.len = 2;
			break;
		default:
			if (hi >= 0xf0 && hi <= 0xfc) {
				uint32_t off;
				if (op & 0x80)
					off = (op & 0x7f) << 16 | (w1 & 0xfffe) | ((w1 & 1) ? 0xff800000u : 0), u.len = 2;
				else
					off = (op & 0x7e) | ((op & 1) ? 0xffffff80u : 0);
				u.k = hi == 0xfc ? DK_BR : DK_B;
				u.s = (uint8_t)((hi - 0xf0) >> 1);
				u.d = (uint8_t)!(hi & 1);
				u.imm = 2 * (i + u.len) + off;
			}
			break;
		}
		s_dpk_u[i] = u;
		i += u.k ? u.len : 1;
	}
	s_dpk_built = 1;
}
// the instructions from PC (inside the words) on as the interpreter's steps, until L, the words' end, one it does not
// take or the segment's end (1: some run)
static int dpk_steps(e132xs_t *c, uint32_t A)
{
	if (!s_dpk_built)
		dpk_build();
	const uint32_t fp = GET_FP, L = A + 0xe;
	uint32_t *const l = c->l, pc = PC, sr = SR, op = 0, ilen = 0;
	int32_t ic = c->icount;
	int ran = 0;
#define DR(n) l[((n) + fp) & 0x3f]
	while (ic > 0 && pc != L && pc - A < DPK_END) {
		const dpk_u *u = &s_dpk_u[(pc - A) >> 1];
		if (u->op == 0x97b6 && !s_nodpkc) {
			// a match's copy (LDBU.N L11, L6, 1 / STBU.N L9, L6, 1 / ADDI L7, -1 / BNE back): the whole rounds whose BNE
			// is taken and that leave cycles, at once (a long match is most of a token's steps: it never fits a segment)
			const uint32_t o = pc - A;
			const dpk_u *const ub = &s_dpk_u[(o + 10) >> 1];
			if (s_dpk_u[(o + 4) >> 1].op == 0x9f96 && s_dpk_u[(o + 8) >> 1].op == 0x6b7f && ub->op == 0xf375 &&
			    A + ub->imm == pc) {
				uint32_t *const p11 = &DR(0xb), *const p6 = &DR(6), *const p9 = &DR(9), *const p7 = &DR(7);
				const uint32_t per = 3 * c->cc1 + c->cc2;
				uint32_t r = *p7 - 1;   // (the rounds whose ADDI leaves L7 not 0)
				const uint32_t m = (uint32_t)(ic - 1) / per;
				if (r > m)
					r = m;
				if (r && dpk_pages(c->rd, *p11, r) && dpk_pages(c->wr, *p9, r)) {
					const uint32_t s0 = *p11, d0 = *p9;
					uint32_t v = 0;
					for (uint32_t i = 0; i < r; i++) {   // (in order: a match may read what it just wrote)
						v = rd8(c, s0 + i);
						wr8(c, d0 + i, (uint8_t)v);
					}
					*p6 = v;
					*p11 = s0 + r;
					*p9 = d0 + r;
					const uint32_t a = *p7 - (r - 1), res = a - 1;   // (the last ADDI: a + 0xffffffff, not 0)
					const uint64_t t = (uint64_t)a + 0xffffffffu;
					*p7 = res;
					sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK);   // (BNE taken: M cleared)
					sr |= (uint32_t)(t >> 32) & 1;
					sr |= (uint32_t)((((uint32_t)t ^ 0xffffffffu) & ((uint32_t)t ^ a) & 0x80000000u) >> 28);
					sr |= SIGN_TO_N(res);
					op = 0xf375;
					ilen = 1u << ILC_SHIFT;
					ic -= (int32_t)(r * per);
					ran = 1;
					continue;
				}
			}
		}
		uint32_t *const rd = &DR(u->d), *const rs = &DR(u->s);
		int32_t cyc = (int32_t)c->cc1;
		uint32_t npc = pc + 2 * u->len;
		switch (u->k) {
		case DK_MOV: {   // (locals: H cleared)
			const uint32_t v = *rs;
			sr &= ~(H_MASK | Z_MASK | N_MASK);
			sr |= (v ? 0 : Z_MASK) | SIGN_TO_N(v);
			*rd = v;
			break;
		}
		case DK_ADD: case DK_ADDI: {
			const uint32_t a = *rd, b = u->k == DK_ADD ? *rs : u->imm;
			const uint64_t t = (uint64_t)a + b;
			sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
			sr |= (uint32_t)(t >> 32) & 1;
			sr |= (uint32_t)(((b ^ t) & (a ^ t) & 0x80000000u) >> 28);
			*rd = (uint32_t)t;
			sr |= (*rd ? 0 : Z_MASK) | SIGN_TO_N(*rd);
			break;
		}
		case DK_SUB: {
			const uint32_t a = *rd, b = *rs;
			const uint64_t t = (uint64_t)a - b;
			sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
			sr |= (uint32_t)((t & 0x100000000ull) >> 32);
			sr |= (uint32_t)(((t ^ a) & (a ^ b) & 0x80000000u) >> 28);
			*rd = a - b;
			sr |= (*rd ? 0 : Z_MASK) | SIGN_TO_N(*rd);
			break;
		}
		case DK_ADDC: {
			const uint32_t b = *rs, a = *rd, cc = sr & C_MASK;
			const int oz = (sr & Z_MASK) != 0;
			sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
			const uint64_t t = (uint64_t)b + a + cc;
			sr |= (uint32_t)(((b ^ t) & (a ^ t) & t & 0x80000000u) >> 28);
			sr |= (uint32_t)((t & 0x100000000ull) >> 32);
			*rd = a + b + cc;
			sr |= (*rd == 0 && oz ? Z_MASK : 0) | SIGN_TO_N(*rd);
			break;
		}
		case DK_OR: case DK_XOR: case DK_ANDNI: {
			const uint32_t v = u->k == DK_OR ? *rd | *rs : u->k == DK_XOR ? *rd ^ *rs : *rd & ~u->imm;
			sr = v ? sr & ~Z_MASK : sr | Z_MASK;
			*rd = v;
			break;
		}
		case DK_ANDNISR: case DK_ORISR: {   // (SET_LOW_SR, bit 6 cleared; its L bit kept: no privilege error)
			const uint32_t v = u->k == DK_ORISR ? sr | u->imm : sr & ~u->imm;
			sr = ((sr & 0xffff0000u) | (v & 0xffffu)) & ~0x40u;
			break;
		}
		case DK_CMPI: {
			const uint32_t a = *rd, b = u->imm;
			const uint64_t t = (uint64_t)a - b;
			sr &= ~(V_MASK | Z_MASK | N_MASK | C_MASK);
			sr |= (uint32_t)(((t ^ a) & (a ^ b) & 0x80000000u) >> 28);
			sr |= a < b ? C_MASK : a == b ? Z_MASK : 0;
			sr |= (int32_t)a < (int32_t)b ? N_MASK : 0;
			break;
		}
		case DK_MOVI:
			sr &= ~(H_MASK | Z_MASK | N_MASK | V_MASK);
			sr |= (u->imm ? 0 : Z_MASK) | SIGN_TO_N(u->imm);
			*rd = u->imm;
			break;
		case DK_SHRI: {
			uint32_t v = *rd;
			const uint32_t n = u->imm;
			sr &= ~(C_MASK | Z_MASK | N_MASK);
			if (n)
				sr |= (v >> (n - 1)) & 1;
			v >>= n;
			sr |= (v ? 0 : Z_MASK) | SIGN_TO_N(v);
			*rd = v;
			break;
		}
		case DK_SHLI: {   // (shl_common)
			const uint32_t base = *rd, n = u->imm, mask = n ? (0xffffffffu << (32 - n)) : 0, v = base << n;
			sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
			sr |= (n && ((base << (n - 1)) & 0x80000000u)) ? C_MASK : 0;
			if (!(v & 0x80000000u) ? (base & mask) : ((base & mask) ^ mask))
				sr |= V_MASK;
			sr |= (v ? 0 : Z_MASK) | SIGN_TO_N(v);
			*rd = v;
			break;
		}
		case DK_LDBU: {   // LDBU.N Ld (the pointer), Ls, disp
			const uint32_t p = *rd;
			if (!p || !pg_rd(c, p))
				goto out;
			*rs = rd8(c, p);
			if (rs != rd)
				*rd = p + u->imm;
			break;
		}
		case DK_STBU: {
			const uint32_t p = *rd, v = *rs;
			if (!p || !c->wr[p >> E132XS_PAGE_SHIFT].base)
				goto out;
			wr8(c, p, (uint8_t)v);
			*rd = p + u->imm;
			break;
		}
		case DK_B:
			if (((sr & s_condition_masks[u->s]) != 0) != (u->d != 0))
				break;
			/* fall through */
		case DK_BR:
			npc = A + u->imm;
			sr &= ~M_MASK;
			cyc = (int32_t)c->cc2;
			break;
		default:
			goto out;
		}
		op = u->op;
		ilen = (uint32_t)u->len << ILC_SHIFT;
		ic -= cyc;
		pc = npc;
		ran = 1;
	}
out:
#undef DR
	if (!ran)
		return 0;
	SR = (sr & 0xffe7ffffu) | ilen | P_MASK;
	OP = op;
	c->instruction_length = ilen;
	c->icount = ic;
	PC = pc;
	return 1;
}
// one token (1: done, PC at L)
static int dpk_token(e132xs_t *c)
{
	const uint32_t T = PC;
	const uint32_t fp = GET_FP;
	uint32_t *const l = c->l;
#define DPK_L(n) l[((n) + fp) & 0x3f]
	uint32_t L0 = DPK_L(0), L5 = DPK_L(5), L7 = DPK_L(7), L8 = DPK_L(8), L9 = DPK_L(9), L10 = DPK_L(10), L11 = DPK_L(11);
	uint32_t L12 = DPK_L(12);
	uint32_t n1 = 0, n2 = 0, bit = 0;   // (the cycles: CC1s, CC2s)
	// (a bit as the 19 words: L8 shifted, a byte read when it empties (BN never taken: N of CMPI L8, 0x100 equal), C)
#define DPK_BIT() do { \
		L8 = (L8 & 0xffu) << 1; \
		if (L8 != 0x100) \
			n1 += 4, n2 += 1; \
		else { \
			if (!L0 || !pg_rd(c, L0)) \
				return 0; \
			L8 = 2u * rd8(c, L0) + 1; \
			L0++; \
			n1 += 9, n2 += 1; \
		} \
		bit = L8 > 0xff; \
		n1 += bit ? 2 : 1; \
		n2 += 1; \
	} while (0)
#define DPK_RD(p, v) do { if (!(p) || !pg_rd(c, p)) return 0; (v) = rd8(c, p); } while (0)
	uint32_t sr = SR & ~(C_MASK | V_MASK | Z_MASK | N_MASK | M_MASK | 0x40u);   // (bit 6: ORI / ANDNI SR clear it)
	uint32_t op = 0xfcff, copy = 0, src = 0, loop = 0;   // (the last instruction; a copy of `copy` bytes from src, its loop - A)
	DPK_BIT();
	if (!bit) {   // BNC A: a literal
		n2++;
		if (!L0 || !pg_rd(c, L0) || !pg_wr(c, L9) || !L9 || !c->wr[L9 >> E132XS_PAGE_SHIFT].base)
			return 0;
		n1 += 4;
		if ((int64_t)c->icount - (int64_t)(n1 * c->cc1 + n2 * c->cc2) < 1)
			return 0;
		L12 = rd8(c, L0);
		L0++;
		L5 = (L5 & ~0xffu) | L12;
		wr8(c, L9, (uint8_t)L12);
		L9++;
		// (C: ANDNI SR, 1; N V: CMPI L8, 0xff; Z: OR)
		sr |= (int32_t)L8 < 0xff ? N_MASK : 0;
		sr |= L5 ? 0 : Z_MASK;
		op = 0x9f9c;
		goto done;
	}
	n1++;
	DPK_BIT();
	if (bit) {
		n1++;
		L5 = 0;   // XOR L5, L5
		n1++;
		DPK_BIT();
		if (bit) {   // four bits: a byte at that offset back, or 0
			n1++;
			for (int i = 0; i < 4; i++) {
				DPK_BIT();
				L5 = 2 * L5 + bit;   // ADDC L5, L5
				n1++;
			}
			n1++;   // CMPI L5, 0
			if (L5) {
				n1++;   // BE not taken
				L11 = L9 - L5;   // MOV L11, L9; SUB L11, L5 (C V N: the SUB's)
				sr |= (uint32_t)(((uint64_t)L9 - L5) >> 32) & 1;
				sr |= ((L11 ^ L9) & (L9 ^ L5) & 0x80000000u) >> 28;
				sr |= SIGN_TO_N(L11);
				DPK_RD(L11, L12);   // LDBU.N L11, L12, 0
				n1 += 3, n2 += 1;   // (BR)
			} else {
				n2++;   // BE taken
				L12 = 0;   // MOV L12, L5; ANDNI L12, 0xffffff00 (C V: the CMPI's, N: the MOV's, all 0)
				n1 += 2;
			}
			if (!L9 || !c->wr[L9 >> E132XS_PAGE_SHIFT].base)
				return 0;
			n1 += 3, n2 += 1;   // STBU.N L9, L12, 1; ANDNI L5, 0xff; OR L5, L12; BR L
			if ((int64_t)c->icount - (int64_t)(n1 * c->cc1 + n2 * c->cc2) < 1)
				return 0;
			wr8(c, L9, (uint8_t)L12);
			L9++;
			L5 = (L5 & ~0xffu) | L12;
			sr |= L5 ? 0 : Z_MASK;
			goto done;
		}
		// a short match: a byte (7 bits of offset, 1 of length; 0: the end)
		n2++;
		DPK_RD(L0, L12);   // LDBU.N L0, L12, 1
		L0++;
		L5 = (L5 & ~0xffu) | L12;   // ANDNI L5, 0xff; OR L5, L12
		L11 = 2;   // MOVI L11, 2
		const uint32_t cb = L12 & 1;   // XOR L7, L7; SHRI L12, 1
		L12 >>= 1;
		n1 += 6;
		if (!L12)
			return 0;   // (BE: the end)
		n1++;
		L7 = 2 + cb;   // ADDC L7, L11
		L5 = (L5 & ~0xffu) | L12;
		L10 = L5;   // MOV L10, L5
		src = L9 - L5;   // MOV L11, L9; SUB L11, L5
		n1 += 6;
		copy = L7;
		loop = 0x2da;
	} else {   // a gamma: 2 for the last offset again, else the offset's high part
		n2++;
		L5 = 1;   // MOVI L5, 1
		n1++;
		do {
			DPK_BIT();
			L5 = 2 * L5 + bit;   // ADDC L5, L5
			n1++;
			DPK_BIT();
			bit ? n2++ : n1++;   // BC
		} while (bit);
		L5 -= 2;   // ADDI L5, -2
		n1++;
		if (!L5) {
			n1++;   // BNE not taken
			L7 = 1;   // MOVI L7, 1
			n1++;
			do {
				DPK_BIT();
				L7 = 2 * L7 + bit;
				n1++;
				DPK_BIT();
				bit ? n2++ : n1++;
			} while (bit);
			src = L9 - L10;   // MOV L11, L9; SUB L11, L10
			n1 += 2;
			copy = L7;
			loop = 0x20a;
		} else {
			n2++;   // BNE taken
			L5 = (L5 - 1) << 8;   // ADDI L5, -1; SHLI L5, 8
			DPK_RD(L0, L12);   // LDBU.N L0, L12, 1
			L0++;
			L5 = (L5 & ~0xffu) | L12;
			L10 = L5;   // MOV L10, L5
			L7 = 1;   // MOVI L7, 1
			n1 += 7;
			do {
				DPK_BIT();
				L7 = 2 * L7 + bit;
				n1++;
				DPK_BIT();
				bit ? n2++ : n1++;
			} while (bit);
			n1++;   // CMPI L5, 0x7d00
			if (L5 >= 0x7d00) {
				n2++;   // BNC taken
				L7 += 2;   // ADDI L7, 2
				n1++;
			} else {
				n1 += 2;   // BNC not taken; CMPI L5, 0x500
				if (L5 >= 0x500) {
					n1++;   // BC not taken
					L7 += 1;   // ADDI L7, 1
					n1++;
				} else {
					n2++;   // BC taken
					n1++;   // CMPI L5, 0x7f
					if (L5 > 0x7f)
						n2++;   // BHT taken
					else {
						n1++;
						L7 += 2;
						n1++;
					}
				}
			}
			src = L9 - L5;   // MOV L11, L9; SUB L11, L5
			n1 += 2;
			copy = L7;
			loop = L5 >= 0x500 && L5 < 0x7d00 ? 0x28e : 0x2aa;
		}
	}
	// the copy: LDBU.N L11, L6, 1; STBU.N L9, L6, 1; ADDI L7, -1; BNE (taken but the last), then BR L
	if (!copy || !dpk_pages(c->rd, src, copy) || !dpk_pages(c->wr, L9, copy))
		return 0;
	const int64_t pre = (int64_t)((uint64_t)n1 * c->cc1 + (uint64_t)n2 * c->cc2);   // (up to the copy's loop)
	n1 += 3 * copy + 1, n2 += copy;
	if ((int64_t)c->icount - (int64_t)((uint64_t)n1 * c->cc1 + (uint64_t)n2 * c->cc2) < 1) {
		// the copy past the segment's end (a long match): the bits here, PC at its loop after MOV L11, L9 / SUB L11, Lo
		// (Lo: L10 for the last offset again, else L5), the loop's rounds by dpk_steps
		if (s_nodpkc || (int64_t)c->icount - pre < 1)
			return 0;
		const uint32_t b = L9 - src;   // (the SUB's operand)
		const uint64_t t = (uint64_t)L9 - b;
		sr &= ~(C_MASK | V_MASK | Z_MASK | N_MASK);
		sr |= (uint32_t)(t >> 32) & 1;
		sr |= (uint32_t)(((src ^ L9) & (L9 ^ b) & 0x80000000u) >> 28);
		sr |= (src ? 0 : Z_MASK) | SIGN_TO_N(src);
		DPK_L(0) = L0, DPK_L(5) = L5, DPK_L(7) = copy, DPK_L(8) = L8, DPK_L(9) = L9, DPK_L(10) = L10, DPK_L(11) = src;
		DPK_L(12) = L12;
		SR = (sr & 0xffe7ffffu) | (1u << ILC_SHIFT) | P_MASK;
		OP = loop == 0x20a ? 0x4bba : 0x4bb5;
		c->instruction_length = 1u << ILC_SHIFT;
		c->icount -= (int32_t)pre;
		PC = T - DPK_T + loop;
		dpk_steps(c, T - DPK_T);
		return 1;
	}
	{
		uint32_t v = 0;
		for (uint32_t i = 0; i < copy; i++) {
			v = rd8(c, src + i);
			wr8(c, L9 + i, (uint8_t)v);
		}
		DPK_L(6) = v;
	}
	L11 = src + copy;
	L9 += copy;
	L7 = 0;
	sr = (sr & ~(C_MASK | V_MASK | Z_MASK | N_MASK)) | C_MASK | Z_MASK;   // (ADDI L7, -1 to 0)
done:
#undef DPK_BIT
#undef DPK_RD
	DPK_L(0) = L0, DPK_L(5) = L5, DPK_L(7) = L7, DPK_L(8) = L8, DPK_L(9) = L9, DPK_L(10) = L10, DPK_L(11) = L11;
	DPK_L(12) = L12;
#undef DPK_L
	SR = (sr & 0xffe7ffffu) | (2u << ILC_SHIFT) | P_MASK;
	OP = op;
	c->instruction_length = 2u << ILC_SHIFT;
	c->icount -= (int32_t)(n1 * c->cc1 + n2 * c->cc2);
	PC = T - DPK_T + 0xe;   // (L)
	return 1;
}
// PC at T (a token) or (the JIT's run loop) elsewhere in the words: the token at once, or (its cycles past the
// segment's end, or a place inside it) the steps to L or to the segment's end (1: something run)
static int lib_depack(e132xs_t *c)
{
	const uint32_t P = PC;
	if (s_nodpk || !LIB_OK(c))
		return 0;
	const uint32_t A = s_dpk_at != ~0u && P - s_dpk_at < DPK_END ? s_dpk_at : P - DPK_T;
	if (!dpk_code(c, A + DPK_T))
		return 0;
	if (P == A + DPK_T && dpk_token(c))
		return 1;
	return dpk_steps(c, A);
}

// ---------------------------------------------------------------- the execution loop


#ifdef E132XS_PCPROF
// (harness builds with -DE132XS_PCPROF, E1_PCH=1: the instructions run at each address and their words, printed at
// the exit: tools e1grp.py / e1dis.py in out/)
static uint32_t *e1_pch;
static uint64_t *e1_opw;
#define E1_PCPROF(c, op) do { if (e1_pch) { const uint32_t i_ = ((PC - 2) >> 1) & 0x3fffff; e1_pch[i_]++; \
	e1_opw[i_] = (op) | (uint64_t)pr16((c), PC) << 16 | (uint64_t)pr16((c), PC + 2) << 32; } } while (0)
#else
#define E1_PCPROF(c, op) ((void)0)
#endif
#define G 1
#define L 0
// (the sampled profile: the loops' time apart, RBX_PA_CPU + 8 "e1 loops", e132xs_jit.inc)
#if defined(__arm__) && !defined(E132XS_PCPROF)
#include "../../rbx_prof.h"
static uint64_t s_e1_loopn[16];   // (E1_JITFRAME: the loops' calls)
#define LOOP_MARK(i, call) do { const unsigned m_ = rbx_prof_enter(RBX_PA_CPU + (i)); s_e1_loopn[i]++; call; rbx_prof_leave(m_); } while (0)
#else
#define LOOP_MARK(i, call) call
#endif
// one instruction's work after its fetch (OP set, PC past its first word, instruction_length one word): 1 when ILC and
// P are not to be updated (RET)
FI int exec_op(e132xs_t *c, const uint32_t hi)
{
	switch (hi) {
	case 0x00: op_chk(c, G, G); break;
	case 0x01: op_chk(c, G, L); break;
	case 0x02: op_chk(c, L, G); break;
	case 0x03: op_chk(c, L, L); break;
	case 0x04:
		op_movd(c, G, G);
		if ((OP & 0xf0) == 0 && (OP & 0x010e))
			return 1;   // RET: ILC and P not updated
		break;
	case 0x05:
		op_movd(c, G, L);
		if ((OP & 0xf0) == 0 && (OP & 0x010e))
			return 1;
		break;
	case 0x06: op_movd(c, L, G); break;
	case 0x07: op_movd(c, L, L); break;
	case 0x08: op_divsu(c, G, G, 0); break;
	case 0x09: op_divsu(c, G, L, 0); break;
	case 0x0a: op_divsu(c, L, G, 0); break;
	case 0x0b: op_divsu(c, L, L, 0); break;
	case 0x0c: op_divsu(c, G, G, 1); break;
	case 0x0d: op_divsu(c, G, L, 1); break;
	case 0x0e: op_divsu(c, L, G, 1); break;
	case 0x0f: op_divsu(c, L, L, 1); break;
	case 0x10: op_xm(c, G, G); break;
	case 0x11: op_xm(c, G, L); break;
	case 0x12: op_xm(c, L, G); break;
	case 0x13: op_xm(c, L, L); break;
	case 0x14: op_mask(c, G, G); break;
	case 0x15: op_mask(c, G, L); break;
	case 0x16: op_mask(c, L, G); break;
	case 0x17: op_mask(c, L, L); break;
	case 0x18: op_sum(c, G, G); break;
	case 0x19: op_sum(c, G, L); break;
	case 0x1a: op_sum(c, L, G); break;
	case 0x1b: op_sum(c, L, L); break;
	case 0x1c: op_sums(c, G, G); break;
	case 0x1d: op_sums(c, G, L); break;
	case 0x1e: op_sums(c, L, G); break;
	case 0x1f: op_sums(c, L, L); break;
	case 0x20: op_cmp(c, G, G); break;
	case 0x21: op_cmp(c, G, L); break;
	case 0x22: op_cmp(c, L, G); break;
	case 0x23: op_cmp(c, L, L); break;
	case 0x24: op_mov(c, G, G); break;
	case 0x25: op_mov(c, G, L); break;
	case 0x26: op_mov(c, L, G); break;
	case 0x27: op_mov(c, L, L); break;
	case 0x28: op_add(c, G, G); break;
	case 0x29: op_add(c, G, L); break;
	case 0x2a: op_add(c, L, G); break;
	case 0x2b: op_add(c, L, L); break;
	case 0x2c: op_adds(c, G, G); break;
	case 0x2d: op_adds(c, G, L); break;
	case 0x2e: op_adds(c, L, G); break;
	case 0x2f: op_adds(c, L, L); break;
	case 0x30: op_cmpb(c, G, G); break;
	case 0x31: op_cmpb(c, G, L); break;
	case 0x32: op_cmpb(c, L, G); break;
	case 0x33: op_cmpb(c, L, L); break;
	case 0x34: op_logic(c, G, G, 1); break;
	case 0x35: op_logic(c, G, L, 1); break;
	case 0x36: op_logic(c, L, G, 1); break;
	case 0x37: op_logic(c, L, L, 1); break;
	case 0x38: op_logic(c, G, G, 2); break;
	case 0x39: op_logic(c, G, L, 2); break;
	case 0x3a: op_logic(c, L, G, 2); break;
	case 0x3b: op_logic(c, L, L, 2); break;
	case 0x3c: op_logic(c, G, G, 3); break;
	case 0x3d: op_logic(c, G, L, 3); break;
	case 0x3e: op_logic(c, L, G, 3); break;
	case 0x3f: op_logic(c, L, L, 3); break;
	case 0x40: op_subc(c, G, G); break;
	case 0x41: op_subc(c, G, L); break;
	case 0x42: op_subc(c, L, G); break;
	case 0x43: op_subc(c, L, L); break;
	case 0x44: op_not(c, G, G); break;
	case 0x45: op_not(c, G, L); break;
	case 0x46: op_not(c, L, G); break;
	case 0x47: op_not(c, L, L); break;
	case 0x48: op_sub(c, G, G); break;
	case 0x49: op_sub(c, G, L); break;
	case 0x4a: op_sub(c, L, G); break;
	case 0x4b: op_sub(c, L, L); break;
	case 0x4c: op_subs(c, G, G); break;
	case 0x4d: op_subs(c, G, L); break;
	case 0x4e: op_subs(c, L, G); break;
	case 0x4f: op_subs(c, L, L); break;
	case 0x50: op_addc(c, G, G); break;
	case 0x51: op_addc(c, G, L); break;
	case 0x52: op_addc(c, L, G); break;
	case 0x53: op_addc(c, L, L); break;
	case 0x54: op_logic(c, G, G, 0); break;
	case 0x55: op_logic(c, G, L, 0); break;
	case 0x56: op_logic(c, L, G, 0); break;
	case 0x57: op_logic(c, L, L, 0); break;
	case 0x58: op_neg(c, G, G); break;
	case 0x59: op_neg(c, G, L); break;
	case 0x5a: op_neg(c, L, G); break;
	case 0x5b: op_neg(c, L, L); break;
	case 0x5c: op_negs(c, G, G); break;
	case 0x5d: op_negs(c, G, L); break;
	case 0x5e: op_negs(c, L, G); break;
	case 0x5f: op_negs(c, L, L); break;
	case 0x60: op_cmpi(c, G, 0); break;
	case 0x61: op_cmpi(c, G, 1); break;
	case 0x62: op_cmpi(c, L, 0); break;
	case 0x63: op_cmpi(c, L, 1); break;
	case 0x64: op_movi(c, G, 0); break;
	case 0x65: op_movi(c, G, 1); break;
	case 0x66: op_movi(c, L, 0); break;
	case 0x67: op_movi(c, L, 1); break;
	case 0x68: op_addi(c, G, 0); break;
	case 0x69: op_addi(c, G, 1); break;
	case 0x6a: op_addi(c, L, 0); break;
	case 0x6b: op_addi(c, L, 1); break;
	case 0x6c: op_addsi(c, G, 0); break;
	case 0x6d: op_addsi(c, G, 1); break;
	case 0x6e: op_addsi(c, L, 0); break;
	case 0x6f: op_addsi(c, L, 1); break;
	case 0x70: op_cmpbi(c, G, 0); break;
	case 0x71: op_cmpbi(c, G, 1); break;
	case 0x72: op_cmpbi(c, L, 0); break;
	case 0x73: op_cmpbi(c, L, 1); break;
	case 0x74: op_logici(c, G, 0, 1); break;
	case 0x75: op_logici(c, G, 1, 1); break;
	case 0x76: op_logici(c, L, 0, 1); break;
	case 0x77: op_logici(c, L, 1, 1); break;
	case 0x78: op_logici(c, G, 0, 2); break;
	case 0x79: op_logici(c, G, 1, 2); break;
	case 0x7a: op_logici(c, L, 0, 2); break;
	case 0x7b: op_logici(c, L, 1, 2); break;
	case 0x7c: op_logici(c, G, 0, 3); break;
	case 0x7d: op_logici(c, G, 1, 3); break;
	case 0x7e: op_logici(c, L, 0, 3); break;
	case 0x7f: op_logici(c, L, 1, 3); break;
	case 0x80: op_shrdi(c, 0); break;
	case 0x81: op_shrdi(c, 1); break;
	case 0x82: op_shrd(c); break;
	case 0x83: op_shr(c); break;
	case 0x84: op_sardi(c, 0); break;
	case 0x85: op_sardi(c, 1); break;
	case 0x86: op_sard(c); break;
	case 0x87: op_sar(c); break;
	case 0x88: op_shldi(c, 0); break;
	case 0x89: op_shldi(c, 1); break;
	case 0x8a: op_shld(c); break;
	case 0x8b: op_shl(c); break;
	case 0x8c: case 0x8d: break;   // reserved
	case 0x8e: op_testlz(c); break;
	case 0x8f: op_rol(c); break;
	case 0x90: op_ldxx1(c, G, G); break;
	case 0x91: op_ldxx1(c, G, L); break;
	case 0x92: op_ldxx1(c, L, G); break;
	case 0x93: op_ldxx1(c, L, L); break;
	case 0x94: op_ldxx2(c, G, G); break;
	case 0x95: op_ldxx2(c, G, L); break;
	case 0x96: op_ldxx2(c, L, G); break;
	case 0x97: op_ldxx2(c, L, L); break;
	case 0x98: op_stxx1(c, G, G); break;
	case 0x99: op_stxx1(c, G, L); break;
	case 0x9a: op_stxx1(c, L, G); break;
	case 0x9b: op_stxx1(c, L, L); break;
	case 0x9c: op_stxx2(c, G, G); break;
	case 0x9d: op_stxx2(c, G, L); break;
	case 0x9e: op_stxx2(c, L, G); break;
	case 0x9f: op_stxx2(c, L, L); break;
	case 0xa0: op_shri(c, 0, G); break;
	case 0xa1: op_shri(c, 1, G); break;
	case 0xa2: op_shri(c, 0, L); break;
	case 0xa3: op_shri(c, 1, L); break;
	case 0xa4: op_sari(c, 0, G); break;
	case 0xa5: op_sari(c, 1, G); break;
	case 0xa6: op_sari(c, 0, L); break;
	case 0xa7: op_sari(c, 1, L); break;
	case 0xa8: op_shli(c, 0, G); break;
	case 0xa9: op_shli(c, 1, G); break;
	case 0xaa: op_shli(c, 0, L); break;
	case 0xab: op_shli(c, 1, L); break;
	case 0xac: case 0xad: case 0xae: case 0xaf: break;   // reserved
	case 0xb0: op_mulsu(c, G, G, 0); break;
	case 0xb1: op_mulsu(c, G, L, 0); break;
	case 0xb2: op_mulsu(c, L, G, 0); break;
	case 0xb3: op_mulsu(c, L, L, 0); break;
	case 0xb4: op_mulsu(c, G, G, 1); break;
	case 0xb5: op_mulsu(c, G, L, 1); break;
	case 0xb6: op_mulsu(c, L, G, 1); break;
	case 0xb7: op_mulsu(c, L, L, 1); break;
	case 0xb8: op_set(c, 0, G); break;
	case 0xb9: op_set(c, 1, G); break;
	case 0xba: op_set(c, 0, L); break;
	case 0xbb: op_set(c, 1, L); break;
	case 0xbc: op_mul(c, G, G); break;
	case 0xbd: op_mul(c, G, L); break;
	case 0xbe: op_mul(c, L, G); break;
	case 0xbf: op_mul(c, L, L); break;
	case 0xc0: case 0xc1: case 0xc2: case 0xc3: case 0xc4: case 0xc5: case 0xc6: case 0xc7:
	case 0xc8: case 0xc9: case 0xca: case 0xcb: case 0xcc: case 0xcd:
		if (execute_software(c))   // fadd ... fcvtd (1: done here, as after the routine's RET)
			return 1;
		break;
	case 0xce: op_extend(c); break;
	case 0xcf: break;   // DO (MAME: fatalerror)
	case 0xd0: op_ldwr(c, G); break;
	case 0xd1: op_ldwr(c, L); break;
	case 0xd2: op_lddr(c, G); break;
	case 0xd3: op_lddr(c, L); break;
	case 0xd4: op_ldwp(c, G); break;
	case 0xd5: op_ldwp(c, L); break;
	case 0xd6: op_lddp(c, G); break;
	case 0xd7: op_lddp(c, L); break;
	case 0xd8: op_stwr(c, G); break;
	case 0xd9: op_stwr(c, L); break;
	case 0xda: op_stdr(c, G); break;
	case 0xdb: op_stdr(c, L); break;
	case 0xdc: op_stwp(c, G); break;
	case 0xdd: op_stwp(c, L); break;
	case 0xde: op_stdp(c, G); break;
	case 0xdf: op_stdp(c, L); break;
	case 0xe0: op_db(c, 0, 1); break;
	case 0xe1: op_db(c, 0, 0); break;
	case 0xe2: op_db(c, 1, 1); break;
	case 0xe3:
		op_db(c, 1, 0);
		if (c->delay_slot && !(OP & 0x80) && !(SR & T_MASK)) {
			if (PC - 2 - c->delay_pc <= 6) {
				if (PC - 2 - c->delay_pc == 6 && pr16(c, c->delay_pc + 2) == 0x3009) {
					if (!s_nolib && !(c->powerdown | c->timer_int_pending | (ISR & 0x7f)))
						LOOP_MARK(13, loop_dcopy(c));   // (a double-word copy: LDD.N / ADDI / DBNE / STD.N)
				} else
					LOOP_MARK(8, loop_fast(c));   // (a copy loop: LD / ADDI / DBNE / ST)
			}
			else if (!(c->powerdown | c->timer_int_pending | (ISR & 0x7f))) {
				if (PC - 2 - c->delay_pc == 0x60 && !s_nolib)
					LOOP_MARK(12, loop_blend(c));   // (the library's alpha blend)
				else if (OP == 0xe373 && PC - 2 - c->delay_pc == 0xc && !s_nolib)
					LOOP_MARK(13, loop_rect(c));   // (a rectangle of words)
				else if (!s_nolib)
					LOOP_MARK(11, loop_rows(c));   // (a rectangle: MOV / that loop / ADD / ADDI / DBNE / ADD)
			}
		}
		break;
	case 0xe4: op_db(c, 2, 1); break;
	case 0xe5: op_db(c, 2, 0); break;
	case 0xe6: op_db(c, 3, 1); break;
	case 0xe7: op_db(c, 3, 0); break;
	case 0xe8:
		op_db(c, 4, 1);
		if (OP == 0xe853 && c->delay_slot && !s_nolib && !(SR & T_MASK) &&
		    !(c->powerdown | c->timer_int_pending | (ISR & 0x7f)))
			LOOP_MARK(14, loop_csum_pair(c));   // (two sums of bytes)
		break;
	case 0xe9: op_db(c, 4, 0); break;
	case 0xea: op_db(c, 5, 1); break;
	case 0xeb: op_db(c, 5, 0); break;
	case 0xec: {
		const uint32_t a = PC - 2;
		const int in_slot = c->delay_slot;
		op_dbr(c);
		if (!in_slot && !(OP & 0x80) && !(SR & T_MASK) && !(c->powerdown | c->timer_int_pending | (ISR & 0x7f)))
			LOOP_MARK(10, loop_fast3(c, a));   // (a double-word copy: CMPI / BN / LDD.P / ADDI / DBR / STD.P)
		break;
	}
	case 0xed: op_frame(c); break;
	case 0xee: op_call(c, G); break;
	case 0xef: op_call(c, L); break;
	case 0xf0: op_b(c, 0, 1); break;
	case 0xf1: op_b(c, 0, 0); break;
	case 0xf2:
		op_b(c, 1, 1);
		if (pr16(c, PC) == 0x7783 && pr16(c, PC + 4) == 0x2b88 && pr16(c, PC - 6) == 0x62d0)
			LOOP_MARK(14, lib_depack(c));   // (the depacker's token)
		break;
	case 0xf3: {
		const uint32_t a = PC - 2;
		op_b(c, 1, 0);
		if (PC < a && !(OP & 0x80) && !(SR & T_MASK) &&
		    !(c->powerdown | (uint32_t)c->intblock | c->timer_int_pending | (ISR & 0x7f)))
			LOOP_MARK(9, loop_fast2(c, a));   // (a copy loop: LD / ST / ADDI / BNE back)
		if ((OP == 0xf337 || OP == 0xf36b) && LIB_OK(c)) {
			if (OP == 0xf337)
				LOOP_MARK(14, loop_halve(c));   // (half brightness)
			else
				LOOP_MARK(14, loop_mirror(c));   // (a mirrored row)
		}
		break;
	}
	case 0xf4: op_b(c, 2, 1); break;
	case 0xf5: op_b(c, 2, 0); break;
	case 0xf6: op_b(c, 3, 1); break;
	case 0xf7: op_b(c, 3, 0); break;
	case 0xf8:
		op_b(c, 4, 1);
		if (OP == 0xf855 && LIB_OK(c))
			LOOP_MARK(14, loop_csum4(c));   // (a checksum)
		break;
	case 0xf9: op_b(c, 4, 0); break;
	case 0xfa: op_b(c, 5, 1); break;
	case 0xfb: op_b(c, 5, 0); break;
	case 0xfc:
		op_br(c);
		if ((OP == 0xfc65 || OP == 0xfc67) && LIB_OK(c)) {
			if (OP == 0xfc65)
				LOOP_MARK(14, loop_wait(c));   // (the library's wait: a word counted up)
			else
				LOOP_MARK(14, loop_csum2(c));   // (a checksum)
		}
		break;
	case 0xfd: case 0xfe: case 0xff: op_trap(c); break;
	}
	return 0;
}

#include "e132xs_jit.inc"

static void run(e132xs_t *c)
{
	if (!c->instruction_length_valid)
		SET_ILC(get_instruction_length(c, pr16(c, PC)));
#ifdef E1_JIT
	if (UNLIKELY(s_ej_on < 0 || (s_ej_on > 0 && s_ej_c != c)))
		ej_setup(c);
	if (s_ej_on > 0)
		rbx_prof_set(EJ_PA_RUNLOOP);
#endif

	while (c->icount > 0) {
		// (one test for the usual case: no power down, no interrupt block, no line or timer interrupt pending; MAME's
		// --intblock / check_interrupts then do nothing)
		if (UNLIKELY(c->powerdown | (uint32_t)c->intblock | c->timer_int_pending | (ISR & 0x7f))) {
			if (c->powerdown) {
				c->icount = 0;
				break;
			}
			if (--c->intblock <= 0) {
				c->intblock = 0;
				check_interrupts(c, c->timer_int_pending != 0);
			}
		}
#ifdef E1_JIT
		// (a block from here: the test above done for this instruction, and it would do nothing at the next ones)
		// (an interrupt block of 1 left, after a CALL or a RET: the next instruction's test would take it to 0 and find
		// nothing, as now; taken now, the tests after go on as before. Not in a delay slot: blocks start outside one)
		if (s_ej_on > 0 && c->intblock <= 1 && !c->delay_slot && !c->powerdown &&
		    (!(c->timer_int_pending | (ISR & 0x7f)) || !irq_would_fire(c))) {
			c->intblock = 0;
			if (ej_run(c))
				continue;
		}
		if (s_ej_stat) {   // (why the interpreter: an interrupt block, an interrupt to take, no block)
			s_ej_why[c->intblock ? 0 : (c->timer_int_pending | (ISR & 0x7f)) && irq_would_fire(c) ? 1 : 2]++;
			ej_pa_count(PC, pr16(c, PC), 2);
		}
		if (s_ej_on > 0)
			rbx_prof_set(EJ_PA_INTERP);
#endif

		const uint32_t op = pr16(c, PC);
		OP = op;
		PC += 2;
		c->instruction_length = 1 << ILC_SHIFT;
		E1_PCPROF(c, op);

		if (!exec_op(c, op >> 8))   // anything other than RET updates ILC and sets P
			SR = (SR & 0xffe7ffffu) | (uint32_t)c->instruction_length | P_MASK;
#ifdef E132XS_PCPROF
		if (s_swv_pend)
			sw_verify(c);
#endif
		if (UNLIKELY(SR & T_MASK) && GET_P && !c->delay_slot) {   // Not in a Delayed Branch instructions
			c->delay_slot_taken = 0;
			execute_exception(c, TRAPNO_TRACE_EXCEPTION);
		}
	}
}
#undef G
#undef L

#ifdef E132XS_PCPROF
static void e1_pch_dump(void)
{
	uint64_t t = 0;
	for (uint32_t i = 0; i < 0x400000; i++)
		t += e1_pch[i];
	for (uint32_t i = 0; i < 0x400000; i++)
		if (e1_pch[i] * 2000 > t)
			fprintf(stderr, "e1op %06x %5.2f%% %04x %04x %04x %llu\n", i << 1, 100.0 * (double)e1_pch[i] / (double)t,
			        (unsigned)(e1_opw[i] & 0xffff), (unsigned)(e1_opw[i] >> 16 & 0xffff), (unsigned)(e1_opw[i] >> 32 & 0xffff), (unsigned long long)e1_pch[i]);
}
#endif

int e132xs_execute(e132xs_t *c, int cycles)
{
#ifdef E1_JIT
	if (s_ej_on > 0)
		rbx_prof_set(EJ_PA_EXEC);
#endif
#ifdef E132XS_PCPROF
	if (!e1_pch && getenv("E1_PCH") && (e1_pch = calloc(0x400000, 4)) && (e1_opw = calloc(0x400000, 8)))
		atexit(e1_pch_dump);
#endif
	const int64_t start = c->clock;
	c->target += cycles;
	c->abort = 0;
	while (c->clock < c->target && !c->abort) {
		if (c->timer_at <= c->clock) {
			timer_fire(c);
			continue;
		}
		int64_t end = c->target;
		if (c->timer_at < end)
			end = c->timer_at;
		c->seg_end = end;
		c->icount = (int32_t)(end - c->clock);
		c->running = 1;
		run(c);
		c->running = 0;
		c->clock = c->seg_end - c->icount;
		if (c->timer_at <= c->clock)
			timer_fire(c);
	}
	return (int)(c->clock - start);
}

void e132xs_eat(e132xs_t *c, int cycles)
{
#ifdef E1_JIT
	const unsigned m = s_ej_on > 0 ? rbx_prof_enter(EJ_PA_EAT) : 0;
#endif
	c->target += cycles;
	while (c->clock < c->target) {
		if (c->timer_at <= c->target) {
			if (c->timer_at > c->clock)
				c->clock = c->timer_at;
			timer_fire(c);
		} else {
			c->clock = c->target;
		}
	}
#ifdef E1_JIT
	if (s_ej_on > 0)
		rbx_prof_leave(m);
#endif
}

void e132xs_abort(e132xs_t *c)
{
	c->abort = 1;
	if (c->running) {
		c->seg_end -= c->icount;   // (the segment ends now: the clock stays where it is)
		c->icount = 0;
	}
}

void e132xs_burn(e132xs_t *c, int cycles)
{
	if (!c->running)
		return;
	if (cycles > c->icount)
		cycles = c->icount;
	if (cycles > 0)
		c->icount -= cycles;
}

int e132xs_skip_rounds(e132xs_t *c, int round)
{
	if (!c->running || round <= 0 || c->intblock || c->timer_int_pending || (c->g[ISR_REGISTER] & 0x7f))
		return 0;   // (an interrupt to look at between the rounds: the interpreter)
	// (this round's `round` cycles are still to be counted; the rounds after it that end with cycles left in the
	// segment are taken, the interpreter runs the rest as it would)
	const int32_t n = (c->icount - round - 1) / round;
	if (n <= 0)
		return 0;
	c->icount -= n * round;
	return n * round;
}

int64_t e132xs_tr_reach(const e132xs_t *c, uint32_t v)
{
	const int64_t t = now(c);
	const uint64_t ticks = (uint64_t)(t - c->tr_base_cycles) >> c->clck_scale;
	const uint64_t tn = ticks / c->tr_clocks_per_tick;
	if (t < c->tr_base_cycles || (uint64_t)c->tr_base_value + tn > 0xffffffffu || v < c->tr_base_value)
		return -1;
	return c->tr_base_cycles + (int64_t)(((uint64_t)(v - c->tr_base_value) * c->tr_clocks_per_tick) << c->clck_scale);
}

// ---------------------------------------------------------------- init / reset / state

// (the cheats' access to this CPU's program space: cheat_cpu.h; big-endian, as MAME's cheat addresses)
static uint8_t cheat_rd(void *c, uint32_t a) { return rd8((e132xs_t *)c, a); }
static void cheat_wr(void *c, uint32_t a, uint8_t v) { wr8((e132xs_t *)c, a, v); }

int e132xs_init(e132xs_t *c, int type, int bus16)
{
	memset(c, 0, sizeof(*c));
	rbx_cheat_offer("e132xs", cheat_rd, cheat_wr, c, 1, 1);
	s_nolib = getenv("E1_NOLIB") != NULL;
	s_nolrh = getenv("E1_NOLRH") != NULL;
	s_nof2end = getenv("E1_NOF2END") != NULL;
	s_nof2add = getenv("E1_NOF2ADD") != NULL;
	s_noodd = getenv("E1_NOF2ODD") != NULL;
#if defined(__ARM_NEON) || defined(__ARM_NEON__)
	s_nof2pld = getenv("E1_NOF2PLD") != NULL;
#endif
	s_norect2 = getenv("E1_NORECT2") != NULL;
	s_nodpk = getenv("E1_NODPK") != NULL;
	s_nodpkc = getenv("E1_NODPKC") != NULL;
	s_dpk_at = ~0u;
	c->rd =(e132xs_page *)calloc(E132XS_PAGES, sizeof(e132xs_page));
	c->wr = (e132xs_page *)calloc(E132XS_PAGES, sizeof(e132xs_page));
	if (!c->rd || !c->wr) {
		e132xs_exit(c);
		return -1;
	}
	c->type = type;
	c->bus16 = bus16;
	c->clock_scale_mask = type == E132XS_E1XS ? 7 : type == E132XS_E1X ? 3 : 0;
	c->power_down_req = 1;
	c->timer_at = E132XS_NEVER;
	c->fetch_page = ~0u;
	c->tr_clocks_per_tick = 2;
	return 0;
}

void e132xs_exit(e132xs_t *c)
{
#ifdef E1_JIT
	if (s_ej_c == c)
		ej_exit();
#endif
	free(c->rd);
	free(c->wr);
	free(c->wq);
	free(c->rdj);
	c->rd = c->wr = c->wq = c->rdj = NULL;
	c->jr_npc = 0;
}

void e132xs_reset(e132xs_t *c)
{
	// TODO: Add different reset initializations for BCR, MCR, FCR, TPR
	c->tr_clocks_per_tick = 2;
	c->trap_entry = s_trap_entries[7];   // default entry point @ MEM3
	c->g[BCR_REGISTER] = ~0u;
	c->g[MCR_REGISTER] = ~0u;
	update_memory_control(c);
	set_global_register(c, FCR_REGISTER, ~0u);
	set_global_register(c, TPR_REGISTER, 0xc000000);
	PC = get_trap_addr(c, TRAPNO_RESET);
	SET_FP(0);
	SET_FL(2);
	SET_M(0);
	SET_T(0);
	SET_L(1);
	SET_S(1);
	SET_ILC(1 << ILC_SHIFT);
	c->l[(0 + GET_FP) & 0x3f] = (PC & 0xfffffffeu) | GET_S;
	c->l[(1 + GET_FP) & 0x3f] = SR;
	c->clock += c->cc2;   // (MAME: m_core->icount -= clock_cycles_2)
	c->fetch_page = ~0u;
}

// (E1_JITFRAME=1: the JIT's counts over each frame to stderr, called by the driver at its frame's end)
void e132xs_frame_stat(void)
{
	s_sw_epoch++;
#ifdef E1_JIT
	s_ej_framed = 1;   // (the blocks made in a frame counted from here)
	s_ej_mframe = 0;
#ifdef RBX_ENABLE_LOG
	if (s_ejt_fmade > s_ejt_fmax)
		s_ejt_fmax = s_ejt_fmade;
	s_ejt_fmade = 0;
	if (s_ej_on > 0 && ++s_ejt_frames >= 300) {   // (log builds: the blocks' making over 300 frames)
		rbx_log("e1 jit make: %llu blocks (frame max %u, over budget %llu), %llu us (max %llu): gen %llu us (max %llu), "
		        "copy %llu us (max %llu), sync %llu calls %llu us (max %llu) %llu KB, pending found %llu",
		        (unsigned long long)s_ejt_make.n, s_ejt_fmax, (unsigned long long)s_ejt_over,
		        (unsigned long long)s_ejt_make.us, (unsigned long long)s_ejt_make.max, (unsigned long long)s_ejt_gen.us,
		        (unsigned long long)s_ejt_gen.max, (unsigned long long)s_ejt_copy.us, (unsigned long long)s_ejt_copy.max,
		        (unsigned long long)s_ejt_sync.n, (unsigned long long)s_ejt_sync.us, (unsigned long long)s_ejt_sync.max,
		        (unsigned long long)(s_ejt_bytes >> 10), (unsigned long long)s_ejt_pendrun);
		memset(&s_ejt_make, 0, sizeof s_ejt_make);
		memset(&s_ejt_gen, 0, sizeof s_ejt_gen);
		memset(&s_ejt_copy, 0, sizeof s_ejt_copy);
		memset(&s_ejt_sync, 0, sizeof s_ejt_sync);
		s_ejt_bytes = s_ejt_pendrun = s_ejt_over = 0;
		s_ejt_frames = s_ejt_fmax = 0;
	}
#endif
	static int on = -1;
	static unsigned fr;
	static uint64_t p[24];
	if (on < 0)
		on = getenv("E1_JITFRAME") != NULL;
	if (!on)
		return;
	uint64_t steps = 0;
	for (int i = 0; i < 256; i++)
		steps += s_ej_hop[i];
	const uint64_t v[24] = { s_ej_runs, s_ej_made, s_ej_remade, s_ej_flushes, s_ej_cmps, s_ej_fails, steps,
		s_ej_why[0] + s_ej_why[1] + s_ej_why[2], s_ej_why0[0], s_ej_why0[1], s_ej_ins, s_ej_nat, s_e1_loopn[8], s_e1_loopn[9],
		s_e1_loopn[10], s_e1_loopn[11], s_e1_loopn[12], s_e1_loopn[13], s_e1_loopn[14], s_ej_chains, s_lrh_px, 0, 0, 0 };
	fprintf(stderr, "e1f %u", ++fr);
	for (int i = 0; i < 21; i++)
		fprintf(stderr, " %llu", (unsigned long long)(v[i] - p[i]));
	fprintf(stderr, "\n");
	memcpy(p, v, sizeof(p));
#endif
}

void e132xs_post_load(e132xs_t *c)
{
#ifdef E1_JIT
	if (s_ej_c == c && s_ej_on > 0)
		ej_flush();   // (the memory replaced)
#endif
	s_dpk_at = ~0u;   // (the depacker's words looked at again)
	c->fetch_page = ~0u;
	c->running = 0;
	c->abort = 0;
	if (c->tr_clocks_per_tick < 2)
		c->tr_clocks_per_tick = 2;
}
