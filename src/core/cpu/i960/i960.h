/*  Intel i960KB interpreter. Ported from MAME src/devices/cpu/i960/i960.cpp (BSD-3-Clause, copyright-holders:
    Farfetch'd, R. Belmont).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_I960_H
#define RBX_I960_H

#include <stdint.h>

enum { I960_PFP = 0, I960_SP = 1, I960_RIP = 2, I960_FP = 31 };
enum { I960_RCACHE_SIZE = 4 };

typedef struct {
	uint32_t r[32];
	uint32_t rcache[I960_RCACHE_SIZE][16];
	uint32_t rcache_frame_addr[I960_RCACHE_SIZE];
	int32_t rcache_pos;       // depth of the call stack: past I960_RCACHE_SIZE the frames are in memory
	double fp[4];
	uint32_t SAT, PRCB, PC, AC, IP, PIP, ICR;
	int32_t immediate_irq, immediate_vector, immediate_pri;
	int32_t irq_line_state[4];
	int32_t stalled;
	struct { uint32_t t1, t2; int32_t index, size, burst_mode, iswriteop; } stall_state;
	int32_t state_end;        // (the save state's part ends here)
	int32_t icount, given;    // cycles left of i960_run's, and how many it was given (less those handed back)
} i960_state;
extern i960_state i960;

// the bus: 64 KB pages of little-endian host memory; a NULL page goes to the handlers, which take a dword address and
// the byte lanes used (MAME's mem_mask). Direct pages are MAME's BURST ones; burst() tells for a handled address
typedef struct {
	uint8_t *rd[0x10000], *wr[0x10000];
	uint32_t (*read)(uint32_t a, uint32_t mask);
	void (*write)(uint32_t a, uint32_t v, uint32_t mask);
	int (*burst)(uint32_t a);
	int (*steady)(uint32_t a);   // 1: reading a has no effect and gives the same value for the rest of the slice; NULL: none
	int (*store)(uint32_t a, int size, int n, const uint32_t *v);   // (a quicker way, may be NULL) n aligned values of
	                             // size bytes to a handled address which is only memory: 1, or 0: nothing was done
} i960_bus_t;
extern i960_bus_t *i960_bus;   // (the board's, allocated by it)

void i960_reset(void);
void i960_exit(void);
extern unsigned i960_jit_us, i960_jit_n;   // the time and the blocks translated since the board last cleared them
void i960_program_changed(void);   // the memory below 0x200000, taken for a ROM, was written, or all of the RAM was
void i960_poke(uint32_t a, uint8_t v);   // a byte of RAM from outside (it may be the program's)
int i960_run(int cycles);          // the cycles really used
void i960_set_line(int line, int state);
void i960_stall(void);             // from a handler: the instruction is run again
void i960_end_slice(int left);     // from a handler: stop after about `left` more cycles
// the cycles used since i960_run was called (from a handler)
static inline int i960_elapsed(void) { return i960.given - i960.icount; }
static inline void i960_eat(int cycles) { i960.icount -= cycles; }

#endif
