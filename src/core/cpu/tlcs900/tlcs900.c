/*  Toshiba TLCS-900 / TMP95C061: see tlcs900.h.
    From MAME 0.289 src/devices/cpu/tlcs900/tlcs900.cpp, 900tbl.hxx, 900htbl.hxx (license: BSD-3-Clause,
    copyright-holders: Wilbert Pol) and tmp95c061.cpp (license: BSD-3-Clause, copyright-holders: Wilbert Pol,
    Felipe Sanches).
    This file is part of ReBOX. GPL-2.0-or-later.

    Differences from MAME (structure only): the device framework is gone (callbacks for the bus, ports and analog
    inputs; the internal registers are a switch in front of the bus instead of an address map merged with the
    external one); words and longs on the bus are byte accesses (MAME's read/write_*_unaligned on a little-endian
    bus give the same bytes); the debugger hooks and the register names for the disassembler are left out.
*/
#include "tlcs900.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#ifndef VITA
#include <stdio.h>
#endif

#ifdef RBX_TLCS900_LOG
#include <stdio.h>
#define TLCS900_LOG(...) fprintf(stderr, "tlcs900: " __VA_ARGS__)
#else
#define TLCS900_LOG(...) ((void)0)
#endif

#define CLEAR_LINE 0
#define ASSERT_LINE 1

#define FLAG_CF 0x01
#define FLAG_NF 0x02
#define FLAG_VF 0x04
#define FLAG_HF 0x10
#define FLAG_ZF 0x40
#define FLAG_SF 0x80

// ---- the TMP95C061's internal registers (MAME tmp95c061_device::internal_mem) ----
static int tmp95c061_read(tlcs900 *c, uint32_t a, uint8_t *v);
static int tmp95c061_write(tlcs900 *c, uint32_t a, uint8_t v);
static void vector_irq_fill(void);
static int irq_to_take(const tlcs900 *c);
static int ad_idle(const tlcs900 *c);

// the port data registers (their reads and writes: the port callbacks, the latches; for the idle pass, the board's
// part in idle_board). Any other access but a RAM window's, and a window write changing a byte: m_wchg counts it
static const uint8_t s_port_reg[0x80] = {
	[0x01] = 1, [0x06] = 1, [0x0d] = 1, [0x12] = 1, [0x13] = 1, [0x18] = 1, [0x19] = 1, [0x1e] = 1, [0x1f] = 1,
};

// (the RAM windows first, inline; the internal registers at 0x00-0x7f are never in them)
static __attribute__((noinline)) uint8_t rdmem_slow(tlcs900 *c, uint32_t addr)
{
	uint8_t v;
	if (!(addr < 0x80 && s_port_reg[addr]))
		c->m_wchg++;
	if (addr < 0x80 && tmp95c061_read(c, addr, &v))
		return v;
	return c->read8 ? c->read8(c->userdata, addr) : 0;
}

static __attribute__((noinline)) void wrmem_slow(tlcs900 *c, uint32_t addr, uint8_t data)
{
	if (!(addr < 0x80 && s_port_reg[addr]))
		c->m_wchg++;
	if (addr < 0x80 && tmp95c061_write(c, addr, data))
		return;
	if (c->write8)
		c->write8(c->userdata, addr, data);
}

static inline __attribute__((always_inline)) uint8_t RDMEM(tlcs900 *c, uint32_t addr)
{
	addr &= 0xffffff;
	if (addr - c->win0_lo < c->win0_size)   // (ADR-438: window 0 first, the windows never overlap: as RDMEMW)
		return c->win0[addr - c->win0_lo];
	const uint32_t m = (addr & c->win1_mask) - c->win1_lo;
	if (m < c->win1_size)
		return c->win1[m];
	return rdmem_slow(c, addr);
}

static inline __attribute__((always_inline)) void WRMEM(tlcs900 *c, uint32_t addr, uint8_t data)
{
	addr &= 0xffffff;
	if (addr - c->win0_lo < c->win0_size) {
		c->m_wchg += c->win0[addr - c->win0_lo] != data;
		c->win0[addr - c->win0_lo] = data;
		return;
	}
	const uint32_t m = (addr & c->win1_mask) - c->win1_lo;
	if (m < c->win1_size) {
		c->m_wchg += c->win1[m] != data;
		c->win1[m] = data;
		return;
	}
	wrmem_slow(c, addr, data);
}

static uint16_t RDMEMW(tlcs900 *c, uint32_t addr)
{
	const uint32_t m = (addr & 0xffffff) - c->win0_lo;   // (a word inside window 0: both bytes direct)
	if (m < c->win0_size && m + 1 < c->win0_size)
		return (uint16_t)(c->win0[m] | (c->win0[m + 1] << 8));
	if (c->read16 && !(addr & 1) && (addr & 0xffffff) >= 0x80) {   // (a 16-bit bus: an aligned word in one access)
		c->m_wchg++;
		return c->read16(c->userdata, addr & 0xffffff);
	}
	const uint16_t l = RDMEM(c, addr);
	return (uint16_t)(l | (RDMEM(c, addr + 1) << 8));
}

static uint32_t RDMEML(tlcs900 *c, uint32_t addr)
{
	const uint32_t m = (addr & 0xffffff) - c->win0_lo;   // (ADR-438: a long inside window 0: its bytes direct)
	if (m < c->win0_size && m + 3 < c->win0_size)
		return (uint32_t)c->win0[m] | ((uint32_t)c->win0[m + 1] << 8) | ((uint32_t)c->win0[m + 2] << 16) |
		       ((uint32_t)c->win0[m + 3] << 24);
	const uint32_t l = RDMEMW(c, addr);
	return l | ((uint32_t)RDMEMW(c, addr + 2) << 16);
}

static void WRMEMW(tlcs900 *c, uint32_t addr, uint16_t data)
{
	const uint32_t m = (addr & 0xffffff) - c->win0_lo;
	if (m < c->win0_size && m + 1 < c->win0_size) {
		c->m_wchg += (c->win0[m] | (c->win0[m + 1] << 8)) != data;
		c->win0[m] = (uint8_t)data;
		c->win0[m + 1] = (uint8_t)(data >> 8);
		return;
	}
	if (c->write16 && !(addr & 1) && (addr & 0xffffff) >= 0x80) {
		c->m_wchg++;
		c->write16(c->userdata, addr & 0xffffff, data);
		return;
	}
	WRMEM(c, addr, (uint8_t)data);
	WRMEM(c, addr + 1, (uint8_t)(data >> 8));
}

static void WRMEML(tlcs900 *c, uint32_t addr, uint32_t data)
{
	WRMEMW(c, addr, (uint16_t)data);
	WRMEMW(c, addr + 2, (uint16_t)(data >> 16));
}

// MAME tlcs900_device::RDOP
static inline uint8_t RDOP(tlcs900 *c)
{
	uint8_t data;

	if (c->m_prefetch_clear) {
		for (int i = 0; i < 4; i++)
			c->m_prefetch[i] = RDMEM(c, c->m_pc.d + i);
		c->m_prefetch_index = 0;
		c->m_prefetch_clear = false;
	} else {
		c->m_prefetch[c->m_prefetch_index] = RDMEM(c, c->m_pc.d + 3);
		c->m_prefetch_index = (c->m_prefetch_index + 1) & 0x03;
	}
	data = c->m_prefetch[c->m_prefetch_index];
	c->m_pc.d++;
	return data;
}

// the cycle counts (MAME tlcs900_device / tlcs900h_device virtuals)
static inline int tlcs900_gpr_cycles(tlcs900 *c) { (void)c; return 1; }
static inline int tlcs900_mem_index_cycles(tlcs900 *c) { return c->h ? 1 : 2; }
static inline int tlcs900_mem_absolute_8_cycles(tlcs900 *c) { return c->h ? 1 : 2; }
static inline int tlcs900_mem_absolute_16_cycles(tlcs900 *c) { (void)c; return 2; }
static inline int tlcs900_mem_absolute_24_cycles(tlcs900 *c) { (void)c; return 3; }
static inline int tlcs900_mem_gpr_indirect_cycles(tlcs900 *c) { return c->h ? 1 : 5; }
static inline int tlcs900_mem_gpr_index_cycles(tlcs900 *c) { return c->h ? 3 : 5; }
static inline int tlcs900_mem_gpr_reg_index_cycles(tlcs900 *c) { return c->h ? 3 : 8; }
static inline int tlcs900_mem_indirect_prepost_cycles(tlcs900 *c) { return c->h ? 1 : 3; }
static inline int tlcs900_ldxx_repeat_cycles(tlcs900 *c) { return c->h ? -1 : 4; }
static inline int tlcs900_jp_true_cycles(tlcs900 *c) { return c->h ? 3 : 4; }
static inline int tlcs900_call_true_cycles(tlcs900 *c) { return c->h ? 8 : 6; }
static inline int tlcs900_djnz_true_cycles(tlcs900 *c) { return c->h ? 2 : 4; }
static inline int tlcs900_shift_cycles(tlcs900 *c, uint8_t n) { return c->h ? n / 4 : 2 * n; }

// the chip's hooks (the TMP95C061's, below)
static void tlcs900_check_hdma(tlcs900 *c);
static void tlcs900_check_irqs(tlcs900 *c);
static void tlcs900_handle_ad(tlcs900 *c);
static void tlcs900_handle_timers(tlcs900 *c);

#define PAIR tlcs900_pair   // (MAME's name, in the generated code)
#include "tlcs900_ops.inc"
#include "tlcs900_htbl.inc"

// ---- the core (MAME tlcs900_device / tlcs900h_device) ----
static void tmp95c061_reset(tlcs900 *c);

void tlcs900_init(tlcs900 *c, int type)
{
	memset(c, 0, sizeof(*c));
	vector_irq_fill();
	c->type = type;
	c->h = 1;   // (the TMP95C061 is a tlcs900h_device)
	c->m_mnemonic_80 = s_h_mnemonic_80;
	c->m_mnemonic_88 = s_h_mnemonic_88;
	c->m_mnemonic_90 = s_h_mnemonic_90;
	c->m_mnemonic_98 = s_h_mnemonic_98;
	c->m_mnemonic_a0 = s_h_mnemonic_a0;
	c->m_mnemonic_b0 = s_h_mnemonic_b0;
	c->m_mnemonic_b8 = s_h_mnemonic_b8;
	c->m_mnemonic_c0 = s_h_mnemonic_c0;
	c->m_mnemonic_c8 = s_h_mnemonic_c8;
	c->m_mnemonic_d0 = s_h_mnemonic_d0;
	c->m_mnemonic_d8 = s_h_mnemonic_d8;
	c->m_mnemonic_e0 = s_h_mnemonic_e0;
	c->m_mnemonic_e8 = s_h_mnemonic_e8;
	c->m_mnemonic_f0 = s_h_mnemonic_f0;
	c->m_mnemonic = s_h_mnemonic;
	(void)s_mnemonic_80; (void)s_mnemonic_88; (void)s_mnemonic_90; (void)s_mnemonic_98; (void)s_mnemonic_a0;
	(void)s_mnemonic_b0; (void)s_mnemonic_b8; (void)s_mnemonic_c0; (void)s_mnemonic_c8; (void)s_mnemonic_d0;
	(void)s_mnemonic_d8; (void)s_mnemonic_e0; (void)s_mnemonic_e8; (void)s_mnemonic_f0; (void)s_mnemonic;
	// device_resolve_objects (the lines clear); the registers as device_start / the constructor leave them
	c->m_nmi_state = CLEAR_LINE;
}

void tlcs900_reset(tlcs900 *c)
{
	// tlcs900h_device::device_reset
	c->m_pc.b.l = RDMEM(c, 0xffff00);
	c->m_pc.b.h = RDMEM(c, 0xffff01);
	c->m_pc.b.h2 = RDMEM(c, 0xffff02);
	c->m_pc.b.h3 = 0;
	// system mode, iff set to 111, max mode, register bank 0
	c->m_sr.d = 0xf800;
	c->m_regbank = 0;
	c->m_xssp.d = 0x0100;
	c->m_halted = 0;
	c->m_check_irqs = 0;
	c->m_prefetch_clear = true;
	c->m_irq_inhibit = false;
	tmp95c061_reset(c);
}

// ---- the idle pass (ReBOX; idle_pc in tlcs900.h) ----
// the state compared: all but the counts (the prescaler, the timers' counts, the A/D's, the run's clocks) and the
// instructions' scratch (m_dummy .. m_cycles)
#define SOFF(f) (offsetof(tlcs900, f) - TLCS900_STATE_OFFSET)
_Static_assert(TLCS900_STATE_SIZE <= sizeof(((tlcs900 *)0)->idle_snap), "idle_snap");
static int idle_same(const tlcs900 *c)
{
	const uint8_t *a = (const uint8_t *)c + TLCS900_STATE_OFFSET, *b = c->idle_snap;
	return !memcmp(a, b, SOFF(m_timer_pre)) &&
	       !memcmp(a + SOFF(m_timer_change), b + SOFF(m_timer_change), SOFF(m_ad_cycles_left) - SOFF(m_timer_change)) &&
	       !memcmp(a + SOFF(m_nmi_state), b + SOFF(m_nmi_state), SOFF(m_dummy) - SOFF(m_nmi_state)) &&
	       !memcmp(a + SOFF(m_halted), b + SOFF(m_halted), SOFF(m_icount) - SOFF(m_halted)) &&
	       !memcmp(a + SOFF(m_regbank), b + SOFF(m_regbank), TLCS900_STATE_SIZE - SOFF(m_regbank));
}

// (ADR-437) counts for the boards' profile lines (any core: the sums of all; the board clears them)
uint32_t tlcs900_prof_inst, tlcs900_prof_idle, tlcs900_prof_hle;
uint64_t tlcs900_prof_idle_cl;
#ifndef VITA
int tlcs900_trace_n;
uint32_t *tlcs900_pch;   // (diagnostics: the interpreted instructions' PCs counted, [pc & 0xffff], the rest in [0x10000])
#endif

// at the head: a pass just recorded (idle_st 1) or known (2) that left everything as it was: the next ones that fit
// in the quiet clocks counted (1); else a pass recorded from here (0: the interpreter goes on)
static int idle_head(tlcs900 *c)
{
	if (c->idle_st)
		c->idle_st = (c->idle_n > 0 && c->m_wchg == c->idle_w && idle_same(c) &&
		              (!c->idle_board || c->idle_board(c->userdata, 0))) ? 2 : 0;
	if (c->idle_st == 2) {
		int adp;
		const int q = tlcs900_hle_quiet(c, &adp);
		if (q <= c->idle_sum)
			return 0;   // (not a whole pass: the interpreter, the pass still known)
		const int k = (q - 1) / c->idle_sum;
		if (adp) {   // (the A/D's count at each instruction's end, as the interpreter's)
			int ad = c->m_ad_cycles_left, adl = 0;
			for (int i = 0; i < k; i++)
				for (int j = 0; j < c->idle_n; j++) {
					adl = (ad -= c->idle_cl[j]) <= 0;
					if (adl)
						ad = adp;
				}
			tlcs900_hle_ad(c, ad, adl);
		}
		tlcs900_hle_advance(c, k * c->idle_sum, adp);
		tlcs900_prof_idle += (uint32_t)k;
		tlcs900_prof_idle_cl += (uint64_t)k * (uint32_t)c->idle_sum;
		c->m_cycles = c->idle_cl[c->idle_n - 1];
		return 1;
	}
	memcpy(c->idle_snap, (const uint8_t *)c + TLCS900_STATE_OFFSET, TLCS900_STATE_SIZE);
	c->idle_w = c->m_wchg;
	if (c->idle_board)
		c->idle_board(c->userdata, 1);
	c->idle_n = 0;
	c->idle_sum = 0;
	c->idle_st = 1;
	return 0;
}

int tlcs900_execute(tlcs900 *c, int cycles)
{
	c->m_icount = cycles;
	c->idle_st = 0;   // (the board may have changed things since the last run)
	do {
		const tlcs900inst *inst;

		c->m_cycles = 0;

		if (c->m_check_irqs) {
			if (c->m_irq_inhibit) {
				// interrupt shadow after EI/RETI: acceptance waits for the next instruction (MAME)
				c->m_irq_inhibit = false;
			} else {
				tlcs900_check_irqs(c);
				c->m_check_irqs = 0;
			}
		} else
			c->m_irq_inhibit = false;

		if (c->m_halted)
			c->m_cycles += 8;
		else if (c->m_pc.d == c->idle_pc && c->idle_pc && idle_head(c))
			continue;   // (idle passes counted, at the head again)
		else if ((c->m_pc.d - c->hle_pc < c->hle_len || c->m_pc.d - c->hle2_pc < c->hle2_len) && c->hle(c->userdata, c)) {
			c->idle_st &= ~1;   // (a pass with a native routine in it: not recorded)
			tlcs900_prof_hle++;
			continue;   // (a native routine: its instructions' ends done, at an instruction's start)
		} else {
			tlcs900_prof_inst++;
#ifndef VITA
			if (tlcs900_pch)
				tlcs900_pch[(c->m_pc.d >> 16) == 0xff ? c->m_pc.d & 0xffff : 0x10000]++;
#endif
#ifndef VITA
			const uint32_t tr_pc = c->m_pc.d;
#endif
			c->m_op = RDOP(c);
			inst = &c->m_mnemonic[c->m_op];
			prepare_operands(c, inst);
			inst->opfunc(c);
			c->m_cycles += inst->cycles;
#ifndef VITA
			if (tlcs900_trace_n > 0) {
				tlcs900_trace_n--;
				fprintf(stderr, "T %06x c%d sr%02x a%d i%d wa%08x bc%08x de%08x hl%08x ix%08x iy%08x iz%08x sp%08x pf%d%d %02x%02x%02x%02x\n",
				        tr_pc, c->m_cycles, c->m_sr.b.l, c->m_ad_cycles_left, c->m_icount, c->m_xwa[c->m_regbank].d,
				        c->m_xbc[c->m_regbank].d, c->m_xde[c->m_regbank].d, c->m_xhl[c->m_regbank].d, c->m_xix.d,
				        c->m_xiy.d, c->m_xiz.d, c->m_xssp.d, c->m_prefetch_clear, c->m_prefetch_index,
				        c->m_prefetch[0], c->m_prefetch[1], c->m_prefetch[2], c->m_prefetch[3]);
			}
#endif
			if (c->idle_st == 1) {   // (recording a pass: each instruction's clocks)
				if (c->idle_n < (int)sizeof(c->idle_cl) && c->m_cycles < 256) {
					c->idle_cl[c->idle_n++] = (uint8_t)c->m_cycles;
					c->idle_sum += c->m_cycles;
				} else
					c->idle_st = 0;
			}
		}

		// (each only when it has something to do: the A/D converting, a timer or the prescaler running, an HDMA
		// channel with a start vector; the same as calling them every time; the A/D's count and the prescaler's
		// early out here, the handlers when a conversion ends or a count is due)
		if (c->m_ad_cycles_left > 0) {
			if (c->m_ad_cycles_left > c->m_cycles)
				c->m_ad_cycles_left -= c->m_cycles;
			else
				tlcs900_handle_ad(c);
		}
		if (c->m_trun) {
			const uint32_t pre = (c->m_trun & 0x80) ? c->m_timer_pre + (uint32_t)c->m_cycles : c->m_timer_pre;
			if (((pre ^ c->m_timer_pre) >> 7) ||
			    (c->m_timer_change[0] | c->m_timer_change[1] | c->m_timer_change[2] | c->m_timer_change[3]))
				tlcs900_handle_timers(c);
			else
				c->m_timer_pre = pre;
		}
		if ((c->m_dma_vector[0] | c->m_dma_vector[1] | c->m_dma_vector[2] | c->m_dma_vector[3]) & 0x1f)
			tlcs900_check_hdma(c);

		c->m_icount -= c->m_cycles;
	} while (c->m_icount > 0);
	return cycles - c->m_icount;
}

uint8_t tlcs900_rd8(tlcs900 *c, uint32_t addr) { return RDMEM(c, addr); }
void tlcs900_wr8(tlcs900 *c, uint32_t addr, uint8_t v) { WRMEM(c, addr, v); }
uint16_t tlcs900_rd16(tlcs900 *c, uint32_t addr) { return RDMEMW(c, addr); }
uint32_t tlcs900_rd32(tlcs900 *c, uint32_t addr) { return RDMEML(c, addr); }
void tlcs900_wr16(tlcs900 *c, uint32_t addr, uint16_t v) { WRMEMW(c, addr, v); }
void tlcs900_wr32(tlcs900 *c, uint32_t addr, uint32_t v) { WRMEML(c, addr, v); }

// (RDOP to + 1 - from times; only the last four reads stay in the queue: those, each in its slot)
void tlcs900_fetch(tlcs900 *c, uint32_t from, uint32_t to, int clear)
{
	const uint32_t m = to + 1 - from;
	if (clear) {   // (RDOP r = 1: the slots s <- from + s, index 0; r >= 2: slot (r - 2) & 3 <- from + r + 2)
		for (uint32_t s = 0; s < 4; s++)
			c->m_prefetch[s] = RDMEM(c, from + s + 4 * ((m + 2 - s) / 4));
		c->m_prefetch_index = (uint8_t)((m - 1) & 3);
		c->m_prefetch_clear = false;
	} else {   // (RDOP r = 1..m: slot (index + r - 1) & 3 <- from + r + 2)
		const uint32_t i0 = c->m_prefetch_index;
		for (uint32_t r = m > 4 ? m - 3 : 1; r <= m; r++)
			c->m_prefetch[(i0 + r - 1) & 3] = RDMEM(c, from + r + 2);
		c->m_prefetch_index = (uint8_t)((i0 + m) & 3);
	}
	c->m_pc.d = to + 1;
}

// the prescaler shift each 8-bit timer counts on (0: not running or not on the prescaler: its counts come only with
// another timer's match, an event)
static void timer_shifts(const tlcs900 *c, int sh[4])
{
	static const uint8_t s0[4] = {0, 7, 9, 11}, s1[4] = {0, 7, 11, 15}, s2[4] = {7, 7, 9, 11};
	sh[0] = (c->m_trun & 0x01) ? s0[c->m_t8_mode[0] & 3] : 0;
	sh[1] = (c->m_trun & 0x02) ? s1[(c->m_t8_mode[0] >> 2) & 3] : 0;
	sh[2] = (c->m_trun & 0x04) ? s2[c->m_t8_mode[1] & 3] : 0;
	sh[3] = (c->m_trun & 0x08) ? s1[(c->m_t8_mode[1] >> 2) & 3] : 0;
}

int tlcs900_hle_quiet(const tlcs900 *c, int *ad_period)
{
	*ad_period = 0;
	if (c->m_check_irqs || ((c->m_dma_vector[0] | c->m_dma_vector[1] | c->m_dma_vector[2] | c->m_dma_vector[3]) & 0x1f))
		return 0;
	int q = c->m_icount;   // (the run goes on while the clocks left stay above 0)
	if (c->m_ad_cycles_left > 0) {
		if (ad_idle(c))
			*ad_period = (c->m_ad_mode & 0x08) ? 320 : 160;   // (counted by the caller)
		else if (c->m_ad_cycles_left < q)   // (the conversion ends when its count reaches 0)
			q = c->m_ad_cycles_left;
	}
	if (c->m_trun) {
		if (c->m_timer_change[0] | c->m_timer_change[1] | c->m_timer_change[2] | c->m_timer_change[3])
			return 0;
		if (c->m_trun & 0x80) {   // (up to the clock before a timer's next match: until then the counts only count)
			int sh[4];
			timer_shifts(c, sh);
			const uint32_t pre = c->m_timer_pre;
			for (int k = 0; k < 4; k++) {
				if (!sh[k])
					continue;
				uint32_t need = (uint8_t)(c->m_t8_reg[k] - c->m_timer_8[k]);
				if (!need)
					need = 256;
				const uint32_t t = ((((pre >> sh[k]) + need) << sh[k]) - pre);
				if (t < (uint32_t)q)
					q = (int)t;
			}
		}
	}
	return q > 0 ? q : 0;
}

void tlcs900_hle_advance(tlcs900 *c, int clocks, int ad_counted)
{
	if (!ad_counted && c->m_ad_cycles_left > 0)
		c->m_ad_cycles_left -= clocks;
	if (c->m_trun & 0x80) {   // (handle_timers' counts in one go: the same sums, no match in them)
		const uint32_t old = c->m_timer_pre, pre = old + (uint32_t)clocks;
		if ((old ^ pre) >> 7) {
			int sh[4];
			timer_shifts(c, sh);
			for (int k = 0; k < 4; k++)
				if (sh[k])
					c->m_timer_8[k] = (uint8_t)(c->m_timer_8[k] + ((pre >> sh[k]) - (old >> sh[k])));
		}
		c->m_timer_pre = pre & 0xffffff;
	}
	c->m_icount -= clocks;
}

void tlcs900_hle_ad(tlcs900 *c, int left, int completed)
{
	c->m_ad_cycles_left = left;
	if (completed)
		c->m_check_irqs = 1;
}

int tlcs900_hle_step(tlcs900 *c, int clocks)
{
	c->m_cycles = clocks;
	if (c->m_ad_cycles_left > 0)
		tlcs900_handle_ad(c);
	if (c->m_trun)
		tlcs900_handle_timers(c);
	if ((c->m_dma_vector[0] | c->m_dma_vector[1] | c->m_dma_vector[2] | c->m_dma_vector[3]) & 0x1f)
		tlcs900_check_hdma(c);
	c->m_icount -= c->m_cycles;
	if (c->m_icount <= 0)
		return 1;
	// the next instruction's start (tlcs900_execute's): a check due finding nothing does nothing; one taking an
	// interrupt, the interpreter's
	if (c->m_check_irqs) {
		if (c->m_irq_inhibit)
			c->m_irq_inhibit = false;
		else if (irq_to_take(c))
			return 1;
		else
			c->m_check_irqs = 0;
	} else
		c->m_irq_inhibit = false;
	return 0;
}

// ---- TMP95C061 (MAME tmp95c061_device) ----
enum { PORT_1 = TMP95C061_PORT_1, PORT_2, PORT_5, PORT_6, PORT_7, PORT_8, PORT_9, PORT_A, PORT_B, NUM_PORTS };

static void tmp95c061_reset(tlcs900 *c)
{
	c->m_to1 = 0;
	c->m_to3 = 0;

	c->m_ad_cycles_left = 0;
	c->m_timer_pre = 0;
	c->m_timer_change[0] = 0;
	c->m_timer_change[1] = 0;
	c->m_timer_change[2] = 0;
	c->m_timer_change[3] = 0;

	c->m_port_latch[PORT_1] = 0x00;
	c->m_port_latch[PORT_2] = 0xff;
	c->m_port_latch[PORT_5] = 0x3d;
	c->m_port_latch[PORT_6] = 0x3b;
	c->m_port_latch[PORT_7] = 0xff;
	c->m_port_latch[PORT_8] = 0x3f;
	c->m_port_latch[PORT_A] = 0x0f;
	c->m_port_latch[PORT_B] = 0xff;
	memset(c->m_port_control, 0, NUM_PORTS);
	memset(c->m_port_function, 0, NUM_PORTS);
	c->m_port_control[PORT_A] = 0x0c;   // HACK ngpc needs this but should be zero (MAME)
	c->m_port_function[PORT_A] = 0x0c;  // HACK ngpc needs this but should be zero (MAME)
	c->m_trun = 0x00;
	c->m_t8_mode[0] = c->m_t8_mode[1] = 0x00;
	c->m_t8_invert = 0xcc;
	c->m_trdc = 0x00;
	c->m_t16_mode[0] = c->m_t16_mode[1] = 0x20;
	c->m_t16_invert[0] = c->m_t16_invert[1] = 0x00;
	c->m_t45cr = 0x00;
	c->m_pgreg[0] &= 0x0f;
	c->m_pgreg[1] &= 0x0f;
	c->m_pg01cr = 0x00;
	c->m_watchdog_mode = 0x80;
	for (int i = 0; i < 2; i++) {
		c->m_serial_control[i] &= 0x80;
		c->m_serial_mode[i] &= 0x80;
		c->m_baud_rate[i] = 0x00;
	}
	c->m_od_enable = 0x00;
	c->m_ad_mode = 0x00;
	memset(c->m_int_reg, 0, 0xb);
	c->m_iimc = 0x00;
	memset(c->m_dma_vector, 0, 4);
	c->m_block_cs[0] = 0x00;
	c->m_block_cs[1] = 0x00;
	c->m_block_cs[2] = 0x10;
	c->m_block_cs[3] = 0x00;
	c->m_external_cs = 0x00;
	memset(c->m_mem_start_reg, 0xff, 4);
	memset(c->m_mem_start_mask, 0xff, 4);
	c->m_dram_refresh = 0x00;
	c->m_dram_access = 0x80;
}

enum { INTE0AD, INTE45, INTE67, INTET10, INTET32, INTET54, INTET76, INTES0, INTES1, INTETC10, INTETC32 };

static const struct {
	uint8_t reg;
	uint8_t iff;
	uint8_t vector;
} tmp95c061_irq_vector_map[] = {
	{ INTETC32, 0x80, 0x80 },   // INTTC3
	{ INTETC32, 0x08, 0x7c },   // INTTC2
	{ INTETC10, 0x80, 0x78 },   // INTTC1
	{ INTETC10, 0x08, 0x74 },   // INTTC0
	{ INTE0AD,  0x80, 0x70 },   // INTAD
	{ INTES1,   0x80, 0x6c },   // INTTX1
	{ INTES1,   0x08, 0x68 },   // INTRX1
	{ INTES0,   0x80, 0x64 },   // INTTX0
	{ INTES0,   0x08, 0x60 },   // INTRX0
	{ INTET76,  0x80, 0x5c },   // INTTR7
	{ INTET76,  0x08, 0x58 },   // INTTR6
	{ INTET54,  0x80, 0x54 },   // INTTR5
	{ INTET54,  0x08, 0x50 },   // INTTR4
	{ INTET32,  0x80, 0x4c },   // INTT3
	{ INTET32,  0x08, 0x48 },   // INTT2
	{ INTET10,  0x80, 0x44 },   // INTT1
	{ INTET10,  0x08, 0x40 },   // INTT0
	                            // 0x3c - reserved
	{ INTE67,   0x80, 0x38 },   // INT7
	{ INTE67,   0x08, 0x34 },   // INT6
	{ INTE45,   0x80, 0x30 },   // INT5
	{ INTE45,   0x08, 0x2c },   // INT4
	{ INTE0AD,  0x08, 0x28 }    // INT0
};
#define NUM_MASKABLE_IRQS ((int)(sizeof(tmp95c061_irq_vector_map) / sizeof(tmp95c061_irq_vector_map[0])))

// a vector / 4 (0..0x1f) to its entry in tmp95c061_irq_vector_map, NUM_MASKABLE_IRQS when none (the first match, as
// MAME's search); filled by tlcs900_init (constant)
static uint8_t s_vector_irq[0x20];
static void vector_irq_fill(void)
{
	for (int v = 0; v < 0x20; v++) {
		int irq = 0;
		while (irq < NUM_MASKABLE_IRQS && tmp95c061_irq_vector_map[irq].vector != (v << 2))
			irq++;
		s_vector_irq[v] = (uint8_t)irq;
	}
}

static int tlcs900_process_hdma(tlcs900 *c, int channel)
{
	uint8_t vector = (uint8_t)((c->m_dma_vector[channel] & 0x1f) << 2);

	// Check if any HDMA actions should be performed
	if (vector >= 0x28 && vector != 0x3c && vector < 0x74) {
		// (the vector's interrupt: MAME's search of the map, by table)
		const int irq = s_vector_irq[vector >> 2];

		// Check if our interrupt flip-flop is set
		if (irq < NUM_MASKABLE_IRQS && c->m_int_reg[tmp95c061_irq_vector_map[irq].reg] & tmp95c061_irq_vector_map[irq].iff) {
			tlcs900_pair *s = &c->m_dmas[channel], *d = &c->m_dmad[channel];
			switch (c->m_dmam[channel].b.l & 0x1f) {
			case 0x00: WRMEM(c, d->d, RDMEM(c, s->d)); d->d += 1; c->m_cycles += 8; break;
			case 0x01: WRMEMW(c, d->d, RDMEMW(c, s->d)); d->d += 2; c->m_cycles += 8; break;
			case 0x02: WRMEML(c, d->d, RDMEML(c, s->d)); d->d += 4; c->m_cycles += 12; break;
			case 0x04: WRMEM(c, d->d, RDMEM(c, s->d)); d->d -= 1; c->m_cycles += 8; break;
			case 0x05: WRMEMW(c, d->d, RDMEMW(c, s->d)); d->d -= 2; c->m_cycles += 8; break;
			case 0x06: WRMEML(c, d->d, RDMEML(c, s->d)); d->d -= 4; c->m_cycles += 12; break;
			case 0x08: WRMEM(c, d->d, RDMEM(c, s->d)); s->d += 1; c->m_cycles += 8; break;
			case 0x09: WRMEMW(c, d->d, RDMEMW(c, s->d)); s->d += 2; c->m_cycles += 8; break;
			case 0x0a: WRMEML(c, d->d, RDMEML(c, s->d)); s->d += 4; c->m_cycles += 12; break;
			case 0x0c: WRMEM(c, d->d, (uint8_t)RDMEMW(c, s->d)); s->d -= 1; c->m_cycles += 8; break;   // (MAME: a word read)
			case 0x0d: WRMEMW(c, d->d, RDMEMW(c, s->d)); s->d -= 2; c->m_cycles += 8; break;
			case 0x0e: WRMEML(c, d->d, RDMEML(c, s->d)); s->d -= 4; c->m_cycles += 12; break;
			case 0x10: WRMEM(c, d->d, (uint8_t)RDMEMW(c, s->d)); c->m_cycles += 8; break;              // (MAME: a word read)
			case 0x11: WRMEMW(c, d->d, RDMEMW(c, s->d)); c->m_cycles += 8; break;
			case 0x12: WRMEML(c, d->d, RDMEML(c, s->d)); c->m_cycles += 12; break;
			case 0x14: s->d += 1; c->m_cycles += 5; break;
			}

			c->m_dmac[channel].w.l -= 1;

			if (c->m_dmac[channel].w.l == 0) {
				c->m_dma_vector[channel] = 0;
				switch (channel) {
				case 0: c->m_int_reg[INTETC10] |= 0x08; break;
				case 1: c->m_int_reg[INTETC10] |= 0x80; break;
				case 2: c->m_int_reg[INTETC32] |= 0x08; break;
				case 3: c->m_int_reg[INTETC32] |= 0x80; break;
				}
			}

			// Clear the interrupt flip-flop
			c->m_int_reg[tmp95c061_irq_vector_map[irq].reg] &= (uint8_t)~tmp95c061_irq_vector_map[irq].iff;

			return 1;
		}
	}
	return 0;
}

static void tlcs900_check_hdma(tlcs900 *c)
{
	// HDMA can only be performed if interrupts are allowed
	if ((c->m_sr.b.h & 0x70) != 0x70) {
		if (!tlcs900_process_hdma(c, 0))
			if (!tlcs900_process_hdma(c, 1))
				if (!tlcs900_process_hdma(c, 2))
					tlcs900_process_hdma(c, 3);
	}
}

// (tlcs900_check_irqs without its effects: 1 when it would take an interrupt)
static int irq_to_take(const tlcs900 *c)
{
	if (c->m_nmi_state == ASSERT_LINE)
		return 1;
	int irq_vectors[9] = { -1, -1, -1, -1, -1, -1, -1, -1, -1 };
	for (int i = 0; i < NUM_MASKABLE_IRQS; i++) {
		if (c->m_int_reg[tmp95c061_irq_vector_map[i].reg] & tmp95c061_irq_vector_map[i].iff) {
			switch (tmp95c061_irq_vector_map[i].iff) {
			case 0x80:
				irq_vectors[(c->m_int_reg[tmp95c061_irq_vector_map[i].reg] >> 4) & 0x07] = i;
				break;
			case 0x08:
				irq_vectors[c->m_int_reg[tmp95c061_irq_vector_map[i].reg] & 0x07] = i;
				break;
			}
		}
	}
	const int lo = (c->m_sr.b.h & 0x70) >> 4;
	for (int i = lo > 1 ? lo : 1; i < 7; i++)
		if (irq_vectors[i] >= 0)
			return 1;
	return 0;
}

static void tlcs900_check_irqs(tlcs900 *c)
{
	// Check for NMI
	if (c->m_nmi_state == ASSERT_LINE) {
		c->m_xssp.d -= 4;
		WRMEML(c, c->m_xssp.d, c->m_pc.d);
		c->m_xssp.d -= 2;
		WRMEMW(c, c->m_xssp.d, c->m_sr.w.l);
		c->m_pc.d = RDMEML(c, 0xffff00 + 0x20);
		c->m_cycles += 18;
		c->idle_st = 0;   // (an interrupt taken: no idle pass)
		c->m_prefetch_clear = true;

		c->m_halted = 0;

		c->m_nmi_state = CLEAR_LINE;

		return;
	}

	// Check regular irqs
	int irq_vectors[9] = { -1, -1, -1, -1, -1, -1, -1, -1, -1 };
	for (int i = 0; i < NUM_MASKABLE_IRQS; i++) {
		if (c->m_int_reg[tmp95c061_irq_vector_map[i].reg] & tmp95c061_irq_vector_map[i].iff) {
			switch (tmp95c061_irq_vector_map[i].iff) {
			case 0x80:
				irq_vectors[(c->m_int_reg[tmp95c061_irq_vector_map[i].reg] >> 4) & 0x07] = i;
				break;
			case 0x08:
				irq_vectors[c->m_int_reg[tmp95c061_irq_vector_map[i].reg] & 0x07] = i;
				break;
			}
		}
	}

	// Check highest allowed priority irq
	int irq = -1;
	int level = 0;
	const int lo = (c->m_sr.b.h & 0x70) >> 4;
	for (int i = lo > 1 ? lo : 1; i < 7; i++) {
		if (irq_vectors[i] >= 0) {
			irq = irq_vectors[i];
			level = i + 1;
		}
	}

	// Take irq
	if (irq >= 0) {
		uint8_t vector = tmp95c061_irq_vector_map[irq].vector;

		c->m_xssp.d -= 4;
		WRMEML(c, c->m_xssp.d, c->m_pc.d);
		c->m_xssp.d -= 2;
		WRMEMW(c, c->m_xssp.d, c->m_sr.w.l);

		// Mask off any lower priority interrupts
		c->m_sr.b.h = (uint8_t)((c->m_sr.b.h & 0x8f) | (level << 4));

		c->m_pc.d = RDMEML(c, 0xffff00 + vector);
		c->m_cycles += 18;
		c->idle_st = 0;   // (an interrupt taken: no idle pass)
		c->m_prefetch_clear = true;

		c->m_halted = 0;

		// Clear taken IRQ
		c->m_int_reg[tmp95c061_irq_vector_map[irq].reg] &= (uint8_t)~tmp95c061_irq_vector_map[irq].iff;
	}
}

static uint16_t an_read(tlcs900 *c, int ch) { return c->an_r ? c->an_r(c->userdata, ch) : 0; }

static void tlcs900_handle_ad(tlcs900 *c)
{
	if (c->m_ad_cycles_left > 0) {
		c->m_ad_cycles_left -= c->m_cycles;
		if (c->m_ad_cycles_left <= 0) {
			// Store A/D converted value
			if ((c->m_ad_mode & 0x10) == 0) {
				// conversion channel fixed
				c->m_ad_result[c->m_ad_mode & 0x03] = an_read(c, c->m_ad_mode & 0x03) & 0x3ff;
			} else {
				// conversion channel sweep
				switch (c->m_ad_mode & 0x03) {
				case 0x03: c->m_ad_result[3] = an_read(c, 3) & 0x3ff; // fall through
				case 0x02: c->m_ad_result[2] = an_read(c, 2) & 0x3ff; // fall through
				case 0x01: c->m_ad_result[1] = an_read(c, 1) & 0x3ff; // fall through
				case 0x00: c->m_ad_result[0] = an_read(c, 0) & 0x3ff; break;
				}
			}

			// Clear BUSY flag, set END flag
			c->m_ad_mode &= (uint8_t)~0x40;
			c->m_ad_mode |= 0x80;

			c->m_int_reg[INTE0AD] |= 0x80;
			c->m_check_irqs = 1;

			// AD repeat mode
			if (c->m_ad_mode & 0x20)
				c->m_ad_cycles_left = (c->m_ad_mode & 0x08) ? 320 : 160;
		}
	}
}

// the A/D repeating with nothing changing: each completion would store the same results, the flags already so, its
// interrupt request already pending and not taken (the completion's interrupt check finds nothing)
static int ad_idle(const tlcs900 *c)
{
	if (!(c->m_ad_mode & 0x20) || (c->m_ad_mode & 0xc0) != 0x80 || !(c->m_int_reg[INTE0AD] & 0x80) || irq_to_take(c))
		return 0;
	tlcs900 *w = (tlcs900 *)c;   // (an_read: the callback, a plain read)
	if ((c->m_ad_mode & 0x10) == 0)
		return c->m_ad_result[c->m_ad_mode & 3] == (an_read(w, c->m_ad_mode & 3) & 0x3ff);
	for (int ch = 0; ch <= (c->m_ad_mode & 3); ch++)
		if (c->m_ad_result[ch] != (an_read(w, ch) & 0x3ff))
			return 0;
	return 1;
}

enum { FF_CLEAR, FF_SET, FF_INVERT };

static void port_write(tlcs900 *c, int port, uint8_t v)
{
	if (c->port_w)
		c->port_w(c->userdata, port, v);
}

static void update_porta(tlcs900 *c)
{
	int fc = (c->m_to1 << 2) | (c->m_to3 << 3);

	port_write(c, PORT_A, (uint8_t)(((fc & c->m_port_function[PORT_A]) |
	                                 (c->m_port_latch[PORT_A] & ~c->m_port_function[PORT_A])) & c->m_port_control[PORT_A]));
}

static void tlcs900_change_tff(tlcs900 *c, int which, int change)
{
	uint8_t *t = which == 1 ? &c->m_to1 : which == 3 ? &c->m_to3 : NULL;
	if (t) {
		switch (change) {
		case FF_CLEAR: *t = 0; break;
		case FF_SET: *t = 1; break;
		case FF_INVERT: *t ^= 1; break;
		}
	}
	update_porta(c);
}

static void tlcs900_handle_timers(tlcs900 *c)
{
	uint32_t old_pre = c->m_timer_pre;

	// Is the pre-scaler active
	if (c->m_trun & 0x80)
		c->m_timer_pre += c->m_cycles;

	// (ReBOX: every timer source is the prescaler's bit 7 or above, or a count already owed: none of either, nothing
	// to do; the same as the code below)
	if (!((old_pre ^ c->m_timer_pre) >> 7) &&
	    !(c->m_timer_change[0] | c->m_timer_change[1] | c->m_timer_change[2] | c->m_timer_change[3]))
		return;

	// Timer 0
	if (c->m_trun & 0x01) {
		switch (c->m_t8_mode[0] & 0x03) {
		case 0x00: break;   // TIO
		case 0x01: c->m_timer_change[0] += (c->m_timer_pre >> 7) - (old_pre >> 7); break;     // T1
		case 0x02: c->m_timer_change[0] += (c->m_timer_pre >> 9) - (old_pre >> 9); break;     // T4
		case 0x03: c->m_timer_change[0] += (c->m_timer_pre >> 11) - (old_pre >> 11); break;   // T16
		}

		for (; c->m_timer_change[0] > 0; c->m_timer_change[0]--) {
			c->m_timer_8[0] += 1;
			if (c->m_timer_8[0] == c->m_t8_reg[0]) {
				if ((c->m_trun & 0x02) && (c->m_t8_mode[0] & 0x0c) == 0x00)
					c->m_timer_change[1] += 1;

				// In 16bit timer mode the timer should not be reset
				if ((c->m_t8_mode[0] & 0xc0) != 0x40) {
					c->m_timer_8[0] = 0;
					c->m_int_reg[INTET10] |= 0x08;
				}
			}
		}
	}

	// Timer 1
	if (c->m_trun & 0x02) {
		switch ((c->m_t8_mode[0] >> 2) & 0x03) {
		case 0x00: break;   // TO0TRG
		case 0x01: c->m_timer_change[1] += (c->m_timer_pre >> 7) - (old_pre >> 7); break;     // T1
		case 0x02: c->m_timer_change[1] += (c->m_timer_pre >> 11) - (old_pre >> 11); break;   // T16
		case 0x03: c->m_timer_change[1] += (c->m_timer_pre >> 15) - (old_pre >> 15); break;   // T256
		}

		for (; c->m_timer_change[1] > 0; c->m_timer_change[1]--) {
			c->m_timer_8[1] += 1;
			if (c->m_timer_8[1] == c->m_t8_reg[1]) {
				c->m_timer_8[1] = 0;
				c->m_int_reg[INTET10] |= 0x80;

				if (c->m_t8_invert & 0x02)
					tlcs900_change_tff(c, 1, FF_INVERT);

				// In 16bit timer mode also reset timer 0
				if ((c->m_t8_mode[0] & 0xc0) == 0x40)
					c->m_timer_8[0] = 0;
			}
		}
	}

	// Timer 2
	if (c->m_trun & 0x04) {
		switch (c->m_t8_mode[1] & 0x03) {
		case 0x00:   // invalid
		case 0x01: c->m_timer_change[2] += (c->m_timer_pre >> 7) - (old_pre >> 7); break;     // T1
		case 0x02: c->m_timer_change[2] += (c->m_timer_pre >> 9) - (old_pre >> 9); break;     // T4
		case 0x03: c->m_timer_change[2] += (c->m_timer_pre >> 11) - (old_pre >> 11); break;   // T16
		}

		for (; c->m_timer_change[2] > 0; c->m_timer_change[2]--) {
			c->m_timer_8[2] += 1;
			if (c->m_timer_8[2] == c->m_t8_reg[2]) {
				if ((c->m_trun & 0x08) && (c->m_t8_mode[1] & 0x0c) == 0x00)
					c->m_timer_change[3] += 1;

				// In 16bit timer mode the timer should not be reset
				if ((c->m_t8_mode[1] & 0xc0) != 0x40) {
					c->m_timer_8[2] = 0;
					c->m_int_reg[INTET32] |= 0x08;
				}
			}
		}
	}

	// Timer 3
	if (c->m_trun & 0x08) {
		switch ((c->m_t8_mode[1] >> 2) & 0x03) {
		case 0x00: break;   // TO2TRG
		case 0x01: c->m_timer_change[3] += (c->m_timer_pre >> 7) - (old_pre >> 7); break;     // T1
		case 0x02: c->m_timer_change[3] += (c->m_timer_pre >> 11) - (old_pre >> 11); break;   // T16
		case 0x03: c->m_timer_change[3] += (c->m_timer_pre >> 15) - (old_pre >> 15); break;   // T256
		}

		for (; c->m_timer_change[3] > 0; c->m_timer_change[3]--) {
			c->m_timer_8[3] += 1;
			if (c->m_timer_8[3] == c->m_t8_reg[3]) {
				c->m_timer_8[3] = 0;
				c->m_int_reg[INTET32] |= 0x80;

				if (c->m_t8_invert & 0x20)
					tlcs900_change_tff(c, 3, FF_INVERT);

				// In 16bit timer mode also reset timer 2
				if ((c->m_t8_mode[1] & 0xc0) == 0x40)
					c->m_timer_8[2] = 0;
			}
		}
	}

	c->m_timer_pre &= 0xffffff;
}

void tlcs900_set_input(tlcs900 *c, int input, int level)
{
	switch (input) {
	case TLCS900_NMI:
		if (c->m_level[TLCS900_NMI] == CLEAR_LINE && level == ASSERT_LINE)
			c->m_nmi_state = level;
		c->m_level[TLCS900_NMI] = level;
		break;

	case TLCS900_INTWD:
		break;

	case TLCS900_INT0:
		// Is INT0 functionality enabled?
		if (c->m_iimc & 0x04) {
			if (c->m_iimc & 0x02) {
				// Rising edge detect
				if (c->m_level[TLCS900_INT0] == CLEAR_LINE && level == ASSERT_LINE) {
					// Leave HALT state
					c->m_halted = 0;
					c->m_int_reg[INTE0AD] |= 0x08;
				}
			} else {
				// Level detect
				if (level == ASSERT_LINE)
					c->m_int_reg[INTE0AD] |= 0x08;
				else
					c->m_int_reg[INTE0AD] &= (uint8_t)~0x08;
			}
		}
		c->m_level[TLCS900_INT0] = level;
		break;

	case TLCS900_INT4:
		if (!(c->m_port_control[PORT_B] & 0x01)) {
			if (c->m_level[TLCS900_INT4] == CLEAR_LINE && level == ASSERT_LINE)
				c->m_int_reg[INTE45] |= 0x08;
		}
		c->m_level[TLCS900_INT4] = level;
		break;

	case TLCS900_INT5:
		if (!(c->m_port_control[PORT_B] & 0x02)) {
			if (c->m_level[TLCS900_INT5] == CLEAR_LINE && level == ASSERT_LINE)
				c->m_int_reg[INTE45] |= 0x80;
		}
		c->m_level[TLCS900_INT5] = level;
		break;

	case TLCS900_TIO:   // External timer input for timer 0
		if ((c->m_trun & 0x01) && (c->m_t8_mode[0] & 0x03) == 0x00) {
			if (c->m_level[TLCS900_TIO] == CLEAR_LINE && level == ASSERT_LINE)
				c->m_timer_change[0] += 1;
		}
		c->m_level[TLCS900_TIO] = level;
		break;
	}
	c->m_check_irqs = 1;
}

// the internal map: 1 = handled (v set for reads)
static uint8_t port_read(tlcs900 *c, int port) { return c->port_r ? c->port_r(c->userdata, port) : 0; }

static void port_w(tlcs900 *c, int p, uint8_t data)
{
	c->m_port_latch[p] = data;
	if (p == PORT_A)
		update_porta(c);
	else
		port_write(c, p, data);
}

static void port_cr_w(tlcs900 *c, int p, uint8_t data)
{
	c->m_port_control[p] = data;
	if (p == PORT_A)
		update_porta(c);
}

static void port_fc_w(tlcs900 *c, int p, uint8_t data)
{
	c->m_port_function[p] = data;
	if (p == PORT_A)
		update_porta(c);
}

static int tmp95c061_read(tlcs900 *c, uint32_t a, uint8_t *v)
{
	switch (a) {
	case 0x01: *v = port_read(c, PORT_1); return 1;
	case 0x06: *v = port_read(c, PORT_2); return 1;
	case 0x0d: *v = port_read(c, PORT_5); return 1;
	case 0x12: *v = port_read(c, PORT_6); return 1;
	case 0x13: *v = port_read(c, PORT_7); return 1;
	case 0x18: *v = port_read(c, PORT_8); return 1;
	case 0x19: *v = port_read(c, PORT_9); return 1;
	case 0x1e: *v = port_read(c, PORT_A); return 1;
	case 0x1f: *v = port_read(c, PORT_B); return 1;
	case 0x20: *v = c->m_trun; return 1;
	case 0x25: *v = c->m_t8_invert; return 1;
	case 0x29: *v = c->m_trdc; return 1;
	case 0x34: case 0x35: case 0x36: case 0x37: {   // cap12_r
		const uint32_t o = a - 0x34;
		*v = (uint8_t)((o & 1) ? c->m_t16_cap[o >> 1] >> 8 : c->m_t16_cap[o >> 1] & 0xff);
		return 1;
	}
	case 0x38: *v = c->m_t16_mode[0]; return 1;
	case 0x39: *v = c->m_t16_invert[0]; return 1;
	case 0x3a: *v = c->m_t45cr; return 1;
	case 0x3c: case 0x3d: case 0x3e: case 0x3f: {   // msar01_r
		const uint32_t o = a - 0x3c;
		*v = (o & 1) ? c->m_mem_start_mask[o >> 1] : c->m_mem_start_reg[o >> 1];
		return 1;
	}
	case 0x44: case 0x45: case 0x46: case 0x47: {   // cap34_r
		const uint32_t o = a - 0x44;
		*v = (uint8_t)((o & 1) ? c->m_t16_cap[(o >> 1) + 2] >> 8 : c->m_t16_cap[(o >> 1) + 2] & 0xff);
		return 1;
	}
	case 0x48: *v = c->m_t16_mode[1]; return 1;
	case 0x49: *v = c->m_t16_invert[1]; return 1;
	case 0x4c: case 0x4d: *v = c->m_pgreg[a - 0x4c]; return 1;
	case 0x4e: *v = c->m_pg01cr; return 1;
	case 0x50: case 0x54: *v = 0; return 1;   // sc0buf_r / sc1buf_r
	case 0x51: case 0x55: {                   // sc0cr_r / sc1cr_r
		const int i = a == 0x55;
		*v = c->m_serial_control[i];
		c->m_serial_control[i] &= 0xe3;
		return 1;
	}
	case 0x52: *v = c->m_serial_mode[0]; return 1;
	case 0x53: *v = c->m_baud_rate[0]; return 1;
	case 0x56: *v = c->m_serial_mode[1]; return 1;
	case 0x57: *v = c->m_baud_rate[1]; return 1;
	case 0x58: *v = c->m_od_enable; return 1;
	case 0x5a: *v = c->m_dram_refresh; return 1;
	case 0x5b: *v = c->m_dram_access; return 1;
	case 0x5c: case 0x5d: case 0x5e: case 0x5f: {   // msar23_r
		const uint32_t o = a - 0x5c;
		*v = (o & 1) ? c->m_mem_start_mask[(o >> 1) + 2] : c->m_mem_start_reg[(o >> 1) + 2];
		return 1;
	}
	case 0x60: case 0x61: case 0x62: case 0x63: case 0x64: case 0x65: case 0x66: case 0x67: {   // adreg_r
		const uint32_t o = a - 0x60;
		// ADMOD EOCF is cleared to 0 when reading any ADREG0..3
		c->m_ad_mode &= (uint8_t)~0x80;
		if (o & 1) {
			*v = (uint8_t)(c->m_ad_result[o >> 1] >> 2);
			return 1;
		}
		// Reading data from the upper 8 bits clears INTE0AD IADC
		c->m_int_reg[INTE0AD] &= (uint8_t)~0x80;
		*v = (uint8_t)(c->m_ad_result[o >> 1] << 6 | 0x3f);
		return 1;
	}
	case 0x6d: *v = c->m_ad_mode; return 1;
	case 0x6e: *v = c->m_watchdog_mode; return 1;
	case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x76: case 0x77: case 0x78: case 0x79:
	case 0x7a: *v = c->m_int_reg[a - 0x70]; return 1;
	// write-only registers (MAME maps only their write side: the read is unmapped)
	case 0x04: case 0x09: case 0x10: case 0x11: case 0x15: case 0x16: case 0x17: case 0x1a: case 0x1b: case 0x22:
	case 0x23: case 0x24: case 0x26: case 0x27: case 0x28: case 0x2c: case 0x2d: case 0x2e: case 0x2f: case 0x30:
	case 0x31: case 0x32: case 0x33: case 0x40: case 0x41: case 0x42: case 0x43: case 0x68: case 0x69: case 0x6a:
	case 0x6b: case 0x6c: case 0x6f: case 0x7b: case 0x7c: case 0x7d: case 0x7e: case 0x7f:
		*v = 0;
		return 1;
	}
	return 0;
}

static int tmp95c061_write(tlcs900 *c, uint32_t a, uint8_t data)
{
	switch (a) {
	case 0x01: port_w(c, PORT_1, data); return 1;
	case 0x04: port_cr_w(c, PORT_1, data); return 1;
	case 0x06: port_w(c, PORT_2, data); return 1;
	case 0x09: port_fc_w(c, PORT_2, data); return 1;
	case 0x0d: port_w(c, PORT_5, data); return 1;
	case 0x10: port_cr_w(c, PORT_5, data); return 1;
	case 0x11: port_fc_w(c, PORT_5, data); return 1;
	case 0x12: port_w(c, PORT_7, data); return 1;   // (MAME maps port_w<PORT_7> here)
	case 0x13: port_w(c, PORT_7, data); return 1;
	case 0x15: port_fc_w(c, PORT_6, data); return 1;
	case 0x16: port_cr_w(c, PORT_7, data); return 1;
	case 0x17: port_fc_w(c, PORT_7, data); return 1;
	case 0x18: port_w(c, PORT_8, data); return 1;
	case 0x1a: port_cr_w(c, PORT_8, data); return 1;
	case 0x1b: port_fc_w(c, PORT_8, data); return 1;
	case 0x1e: port_w(c, PORT_A, data); return 1;
	case 0x1f: port_w(c, PORT_B, data); return 1;
	case 0x20:   // trun_w
		for (int i = 0; i < 4; i++)
			if (!(data & (1 << i))) {
				c->m_timer_8[i] = 0;
				c->m_timer_change[i] = 0;
			}
		if (!(data & 0x10))
			c->m_timer_8[4] = 0;
		if (!(data & 0x20))
			c->m_timer_8[5] = 0;
		c->m_trun = data;
		return 1;
	case 0x22: case 0x23: c->m_t8_reg[a - 0x22] = data; return 1;
	case 0x24: c->m_t8_mode[0] = data; return 1;
	case 0x25:   // tffcr_w
		switch (data & 0x0c) {
		case 0x00: tlcs900_change_tff(c, 1, FF_INVERT); break;
		case 0x04: tlcs900_change_tff(c, 1, FF_SET); break;
		case 0x08: tlcs900_change_tff(c, 1, FF_CLEAR); break;
		}
		switch (data & 0xc0) {
		case 0x00: tlcs900_change_tff(c, 3, FF_INVERT); break;
		case 0x40: tlcs900_change_tff(c, 3, FF_SET); break;
		case 0x80: tlcs900_change_tff(c, 3, FF_CLEAR); break;
		}
		c->m_t8_invert = data | 0xcc;
		return 1;
	case 0x26: case 0x27: c->m_t8_reg[a - 0x26 + 2] = data; return 1;
	case 0x28: c->m_t8_mode[1] = data; return 1;
	case 0x29: c->m_trdc = data; return 1;
	case 0x2c: port_cr_w(c, PORT_A, data); return 1;
	case 0x2d: port_fc_w(c, PORT_A, data); return 1;
	case 0x2e: port_cr_w(c, PORT_B, data); return 1;
	case 0x2f: port_fc_w(c, PORT_B, data); return 1;
	case 0x30: case 0x31: case 0x32: case 0x33: {   // treg45_w
		const uint32_t o = a - 0x30;
		uint16_t *r = &c->m_t16_reg[o >> 1];
		*r = (o & 1) ? (uint16_t)((*r & 0x00ff) | data << 8) : (uint16_t)((*r & 0xff00) | data);
		return 1;
	}
	case 0x38: c->m_t16_mode[0] = data | 0x20; return 1;
	case 0x39: c->m_t16_invert[0] = data | 0xc3; return 1;
	case 0x3a: c->m_t45cr = data; return 1;
	case 0x3c: case 0x3d: case 0x3e: case 0x3f: {   // msar01_w
		const uint32_t o = a - 0x3c;
		if (o & 1)
			c->m_mem_start_mask[o >> 1] = data;
		else
			c->m_mem_start_reg[o >> 1] = data;
		return 1;
	}
	case 0x40: case 0x41: case 0x42: case 0x43: {   // treg67_w
		const uint32_t o = a - 0x40;
		uint16_t *r = &c->m_t16_reg[(o >> 1) + 2];
		*r = (o & 1) ? (uint16_t)((*r & 0x00ff) | data << 8) : (uint16_t)((*r & 0xff00) | data);
		return 1;
	}
	case 0x48: c->m_t16_mode[1] = data | 0x20; return 1;
	case 0x49: c->m_t16_invert[1] = data | 0xc3; return 1;
	case 0x4c: case 0x4d: c->m_pgreg[a - 0x4c] = data; return 1;
	case 0x4e: c->m_pg01cr = data; return 1;
	case 0x50:   // sc0buf_w: fake finish sending data (MAME)
		c->m_int_reg[INTES0] |= 0x80;
		c->m_check_irqs = 1;
		return 1;
	case 0x51: c->m_serial_control[0] = data; return 1;
	case 0x52: c->m_serial_mode[0] = data; return 1;
	case 0x53: c->m_baud_rate[0] = data; return 1;
	case 0x54:   // sc1buf_w
		c->m_int_reg[INTES1] |= 0x80;
		c->m_check_irqs = 1;
		return 1;
	case 0x55: c->m_serial_control[1] = data; return 1;
	case 0x56: c->m_serial_mode[1] = data; return 1;
	case 0x57: c->m_baud_rate[1] = data; return 1;
	case 0x58: c->m_od_enable = data; return 1;
	case 0x5a: c->m_dram_refresh = data; return 1;
	case 0x5b: c->m_dram_access = data; return 1;
	case 0x5c: case 0x5d: case 0x5e: case 0x5f: {   // msar23_w
		const uint32_t o = a - 0x5c;
		if (o & 1)
			c->m_mem_start_mask[(o >> 1) + 2] = data;
		else
			c->m_mem_start_reg[(o >> 1) + 2] = data;
		return 1;
	}
	case 0x68: case 0x69: case 0x6a: case 0x6b: c->m_block_cs[a - 0x68] = data; return 1;
	case 0x6c: c->m_external_cs = data; return 1;
	case 0x6d:   // admod_w
		// Preserve read-only bits
		data = (uint8_t)((c->m_ad_mode & 0xc0) | (data & 0x3f));
		// Check for A/D request start
		if (data & 0x04) {
			data &= (uint8_t)~0x04;
			data |= 0x40;
			c->m_ad_cycles_left = (data & 0x08) ? 320 : 160;
		}
		c->m_ad_mode = data;
		return 1;
	case 0x6e: c->m_watchdog_mode = data; return 1;
	case 0x6f: return 1;   // wdcr_w
	case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x76: case 0x77: case 0x78: case 0x79:
	case 0x7a: {   // inte_w
		const uint32_t o = a - 0x70;
		if (data & 0x80)
			data = (uint8_t)((data & 0x7f) | (c->m_int_reg[o] & 0x80));
		if (data & 0x08)
			data = (uint8_t)((data & 0xf7) | (c->m_int_reg[o] & 0x08));
		c->m_int_reg[o] = data;
		c->m_check_irqs = 1;
		return 1;
	}
	case 0x7b: c->m_iimc = data; c->m_check_irqs = 1; return 1;
	case 0x7c: case 0x7d: case 0x7e: case 0x7f: c->m_dma_vector[a - 0x7c] = data; return 1;
	// read-only registers (MAME maps only their read side: the write is unmapped)
	case 0x19: case 0x34: case 0x35: case 0x36: case 0x37: case 0x44: case 0x45: case 0x46: case 0x47: case 0x60:
	case 0x61: case 0x62: case 0x63: case 0x64: case 0x65: case 0x66: case 0x67:
		return 1;
	}
	return 0;
}
