/*  Toshiba TLCS-900/L and TLCS-900/H CPUs and the TMP95C061 MCU (TLCS-900/H core), ported to C99 from MAME 0.289
    src/devices/cpu/tlcs900/tlcs900.cpp, tlcs900.h, 900tbl.hxx, 900htbl.hxx (license: BSD-3-Clause, copyright-holders:
    Wilbert Pol) and tmp95c061.cpp, tmp95c061.h (license: BSD-3-Clause, copyright-holders: Wilbert Pol, Felipe Sanches).
    This file is part of ReBOX. GPL-2.0-or-later.

    The instructions are MAME's, converted by tools/gen_tlcs900.py (tlcs900_ops.inc, tlcs900_htbl.inc). The
    TMP95C061's internal registers (0x000000-0x00007f: ports, 8-bit timers, interrupt controller, micro DMA, A/D,
    serial (as MAME: sending finishes at once, nothing is received), chip select / DRAM registers kept) are tmp95c061_*
    in tlcs900.c; every other address goes to read8 / write8 (24-bit, the bus is little-endian: words and longs are
    read and written a byte at a time, lowest address first, as MAME's unaligned accesses).

    Time unit: tlcs900_execute() takes and returns clock cycles as MAME's icount (the instruction table cycles).

    Save state: the bytes from TLCS900_STATE_OFFSET for TLCS900_STATE_SIZE (the configuration part before it holds
    the callbacks and tables).
*/
#ifndef RBX_TLCS900_H
#define RBX_TLCS900_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// chip types
enum { TLCS900_TMP95C061 };

// input lines for tlcs900_set_input (MAME tlcs900_inputs)
enum {
	TLCS900_NMI = 0, TLCS900_INTWD, TLCS900_INT0, TLCS900_INTAD, TLCS900_INT1, TLCS900_INT2, TLCS900_INT3,
	TLCS900_INT4, TLCS900_INT5, TLCS900_INT6, TLCS900_INT7, TLCS900_INT8, TLCS900_INT9, TLCS900_INTA,
	TLCS900_INTB, TLCS900_TIO, TLCS900_NUM_INPUTS
};

// the TMP95C061's ports for port_r / port_w (MAME tmp95c061_device PORT_1 ..)
enum { TMP95C061_PORT_1 = 0, TMP95C061_PORT_2, TMP95C061_PORT_5, TMP95C061_PORT_6, TMP95C061_PORT_7,
       TMP95C061_PORT_8, TMP95C061_PORT_9, TMP95C061_PORT_A, TMP95C061_PORT_B, TMP95C061_NUM_PORTS };

// MAME's tlcs900_pair (little-endian hosts)
typedef union {
	uint32_t d;
	int32_t sd;
	struct { uint16_t l, h; } w;
	struct { int16_t l, h; } sw;
	struct { uint8_t l, h, h2, h3; } b;
	struct { int8_t l, h, h2, h3; } sb;
} tlcs900_pair;

typedef struct tlcs900 tlcs900;
typedef struct {
	void (*opfunc)(tlcs900 *c);
	int operand1;
	int operand2;
	int cycles;
} tlcs900inst;

struct tlcs900 {
	// ---- configuration (tlcs900_init, then the callbacks; not part of the saved state) ----
	void *userdata;
	uint8_t (*read8)(void *user, uint32_t addr);              // 24-bit address; NULL = 0
	void (*write8)(void *user, uint32_t addr, uint8_t v);
	// optional plain RAM windows read and written directly, before read8 / write8 (the same bytes as through them):
	// win0 = addresses win0_lo .. win0_lo + win0_size - 1, win1 = addresses whose (addr & win1_mask) is in
	// win1_lo .. win1_lo + win1_size - 1 (a mirrored RAM). NULL = none
	uint8_t *win0;
	uint32_t win0_lo, win0_size;
	uint8_t *win1;
	uint32_t win1_mask, win1_lo, win1_size;
	uint8_t (*port_r)(void *user, int port);                   // MAME m_port_read (NULL = 0)
	void (*port_w)(void *user, int port, uint8_t v);           // MAME m_port_write
	uint16_t (*an_r)(void *user, int ch);                      // MAME m_an_read: AN0..AN3, 10 bits (NULL = 0)
	// a 16-bit data bus (MAME's TMP95C061 default): an aligned word outside the internal registers in one access
	// (NULL: two byte accesses, the 8-bit bus as before; a word inside win0 is read directly before it)
	uint16_t (*read16)(void *user, uint32_t addr);
	void (*write16)(void *user, uint32_t addr, uint16_t v);
	// an optional native routine (ReBOX): at the start of an instruction at hle_pc .. hle_pc + hle_len - 1 (after the
	// interrupt check) hle may run the instructions from there itself, each one's clocks through tlcs900_hle_quiet /
	// tlcs900_hle_advance / tlcs900_hle_step, and leave the state as they would at an instruction's start; it
	// returns 1 (0: not run, the instruction runs)
	uint32_t hle_pc, hle_len;
	uint32_t hle2_pc, hle2_len;   // (a second range for the same hle: 0 none)
	int (*hle)(void *user, tlcs900 *c);
	// an idle loop's head (ReBOX; 0: none): when one pass from it by the interpreter came back to it with the same
	// state (the registers, flags, prefetch queue, internal registers but the counts: timers, prescaler, A/D, run's
	// clocks), no write changing a byte, no access with other effects (only the RAM windows and the port registers),
	// and the board's state the port callbacks touch the same (idle_board: save 1 keeps it, 0 compares, 1 = the same;
	// NULL: none), the next passes would do the same: as many as fit in tlcs900_hle_quiet's clocks are counted instead
	// (each instruction's clocks, the A/D's count, the timers in one go). The same results. A pass is tried again at
	// each tlcs900_execute (the board may change the RAM between)
	uint32_t idle_pc;
	int (*idle_board)(void *user, int save);
	uint32_t m_wchg;      // (writes changing a byte, accesses with other effects: counted)
	int idle_st, idle_n, idle_sum;
	uint32_t idle_w;
	uint8_t idle_cl[256];
	uint8_t idle_snap[768];
	int type, h;
	const tlcs900inst *m_mnemonic_80, *m_mnemonic_88, *m_mnemonic_90, *m_mnemonic_98, *m_mnemonic_a0,
		*m_mnemonic_b0, *m_mnemonic_b8, *m_mnemonic_c0, *m_mnemonic_c8, *m_mnemonic_d0, *m_mnemonic_d8,
		*m_mnemonic_e0, *m_mnemonic_e8, *m_mnemonic_f0, *m_mnemonic;
	// (during an instruction: operand pointers into this struct)
	uint8_t *m_p1_reg8, *m_p2_reg8;
	uint16_t *m_p1_reg16, *m_p2_reg16;
	uint32_t *m_p1_reg32, *m_p2_reg32;

	// ---- state (from here to the end: plain data) ----
	uint8_t state_begin;
	// tlcs900_device
	tlcs900_pair m_xwa[4], m_xbc[4], m_xde[4], m_xhl[4];
	tlcs900_pair m_xix, m_xiy, m_xiz, m_xssp, m_xnsp, m_pc, m_sr, m_f2;
	tlcs900_pair m_dmas[4], m_dmad[4], m_dmac[4], m_dmam[4];
	uint32_t m_timer_pre;
	uint8_t m_timer_8[6];
	int m_timer_change[8];
	uint8_t m_prefetch_clear, m_irq_inhibit;
	uint8_t m_prefetch_index;
	uint8_t m_prefetch[4];
	int m_level[TLCS900_NUM_INPUTS];
	int m_check_irqs;
	int m_ad_cycles_left;
	int m_nmi_state;
	tlcs900_pair m_dummy;
	uint8_t m_op;
	tlcs900_pair m_ea1, m_ea2, m_imm1, m_imm2;
	int m_cycles;
	int m_halted;
	int m_icount;
	int m_regbank;
	// tmp95c061_device
	uint8_t m_port_latch[TMP95C061_NUM_PORTS], m_port_control[TMP95C061_NUM_PORTS], m_port_function[TMP95C061_NUM_PORTS];
	uint8_t m_trun, m_t8_reg[4], m_t8_mode[2], m_t8_invert, m_trdc, m_to1, m_to3;
	uint16_t m_t16_reg[4], m_t16_cap[4];
	uint8_t m_t16_mode[2], m_t16_invert[2], m_t45cr;
	uint8_t m_pgreg[2], m_pg01cr, m_watchdog_mode;
	uint8_t m_serial_control[2], m_serial_mode[2], m_baud_rate[2], m_od_enable;
	uint16_t m_ad_result[4];
	uint8_t m_ad_mode;
	uint8_t m_int_reg[0xb], m_iimc, m_dma_vector[4];
	uint8_t m_block_cs[4], m_external_cs, m_mem_start_reg[4], m_mem_start_mask[4];
	uint8_t m_dram_refresh, m_dram_access;
};

#define TLCS900_STATE_OFFSET offsetof(tlcs900, state_begin)
#define TLCS900_STATE_SIZE (sizeof(tlcs900) - offsetof(tlcs900, state_begin))

// clears the struct and sets the chip type (MAME device_start and the constructor's values); then set the
// callbacks and call tlcs900_reset
void tlcs900_init(tlcs900 *c, int type);
void tlcs900_reset(tlcs900 *c);
// run for at least 'cycles' clocks (always at least one instruction / halted step); returns the clocks run
int tlcs900_execute(tlcs900 *c, int cycles);
// an input line (MAME execute_set_input; level 1 = asserted)
void tlcs900_set_input(tlcs900 *c, int line, int level);

// ---- for an hle routine (ReBOX) ----
// a byte read / write as the instructions' (the internal registers, the windows, the callbacks)
uint8_t tlcs900_rd8(tlcs900 *c, uint32_t addr);
void tlcs900_wr8(tlcs900 *c, uint32_t addr, uint8_t v);
// words and longs as the instructions' (a 16-bit bus: an aligned word outside the internal registers in one access)
uint16_t tlcs900_rd16(tlcs900 *c, uint32_t addr);
uint32_t tlcs900_rd32(tlcs900 *c, uint32_t addr);
void tlcs900_wr16(tlcs900 *c, uint32_t addr, uint16_t v);
void tlcs900_wr32(tlcs900 *c, uint32_t addr, uint32_t v);
// the opcode fetches of the bytes from .. to (m_pc = to + 1, the prefetch queue as they leave it): after a jump to
// 'from' (clear) or going on from the queue as it is at 'from'
void tlcs900_fetch(tlcs900 *c, uint32_t from, uint32_t to, int clear);
// the clocks of instructions that may run from here with nothing but counting (the A/D's count, the prescaler and
// the timers' counts up to the clock before a match, the run's clocks: their sum below it); 0: each instruction
// through tlcs900_hle_step. *ad_period > 0: the A/D repeats with nothing changing (an_r a plain read), not in the
// sum: the caller counts it for each instruction (count -= its clocks; at 0 or below: completed, the count = the
// period) from m_ad_cycles_left and gives it back with tlcs900_hle_ad
int tlcs900_hle_quiet(const tlcs900 *c, int *ad_period);
// such instructions' clocks counted (ad_counted: the A/D's by the caller)
void tlcs900_hle_advance(tlcs900 *c, int clocks, int ad_counted);
// the A/D's count back; completed: in the last instruction (the interrupt check it asks for, due at the next start)
void tlcs900_hle_ad(tlcs900 *c, int left, int completed);
// an instruction's end as tlcs900_execute's (the A/D, the timers, HDMA, the clocks) and the next one's start: 1 when
// the routine stops before it (the run's clocks used up, an interrupt check due: tlcs900_execute goes on)
int tlcs900_hle_step(tlcs900 *c, int clocks);

// (ADR-437) profile counts of all cores: instructions interpreted, idle passes counted (and their clocks), native
// routine runs; cleared by the board that prints them
extern uint32_t tlcs900_prof_inst, tlcs900_prof_idle, tlcs900_prof_hle;
extern uint64_t tlcs900_prof_idle_cl;
#ifndef VITA
extern uint32_t *tlcs900_pch;
extern int tlcs900_trace_n;   // (diagnostics: lines left of the interpreted instructions' trace to stderr)
#endif

#ifdef __cplusplus
}
#endif

#endif
