/*  Intel i960KB interpreter. Ported from MAME src/devices/cpu/i960/i960.cpp (BSD-3-Clause, copyright-holders:
    Farfetch'd, R. Belmont). The 80-bit registers are doubles, as there.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "i960.h"
#include "../../rbx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

i960_state i960;
i960_bus_t *i960_bus;

static void bad(const char *fmt, ...)
{
	static int s_n;
	if (s_n++ < 20)
		rbx_log("i960: %x: unhandled opcode or mode (%s)", i960.PIP, fmt);
}

static inline double u2f(uint32_t v) { float f; memcpy(&f, &v, 4); return f; }
static inline uint32_t f2u(double d) { const float f = (float)d; uint32_t v; memcpy(&v, &f, 4); return v; }
static inline double u2d(uint64_t v) { double d; memcpy(&d, &v, 8); return d; }
static inline uint64_t d2u(double d) { uint64_t v; memcpy(&v, &d, 8); return v; }

// ---- the bus ----
#if defined(__arm__)
// the program in RAM (0x500000-0x5fffff) that was translated: its pages' wr[] is NULL, the page kept here; a bit a word
// tells which are translated. Another value stored there throws the translations away (i960_jit.h)
static uint8_t *s_trap[16];
static uint32_t s_trap_word[0x100000 / 4 / 32];
static int s_ij_dirty = 1;
static int trap_store(uint32_t a, const void *v, int size)   // within the page; 0: not such a page
{
	uint8_t *p = (a >> 20) == 5 ? s_trap[a >> 16 & 15] : NULL;
	if (!p)
		return 0;
	p += a & 0xffff;
	for (uint32_t w = (a & 0xfffff) >> 2, end = ((a & 0xfffff) + (uint32_t)size - 1) >> 2; w <= end; w++)
		if (s_trap_word[w >> 5] >> (w & 31) & 1) {
			s_ij_dirty |= memcmp(p, v, (size_t)size) != 0;
			break;
		}
	memcpy(p, v, (size_t)size);
	return 1;
}
#else
static inline int trap_store(uint32_t a, const void *v, int size) { (void)a; (void)v; (void)size; return 0; }
#endif
static inline uint8_t rd8(uint32_t a)
{
	const uint8_t *p = i960_bus->rd[a >> 16];
	if (p)
		return p[a & 0xffff];
	const int sh = (int)(a & 3) * 8;
	return (uint8_t)(i960_bus->read(a & ~3u, 0xffu << sh) >> sh);
}
static inline uint16_t rd16(uint32_t a)
{
	const uint8_t *p = i960_bus->rd[a >> 16];
	if (p && (a & 0xffff) != 0xffff) {
		uint16_t v;
		memcpy(&v, p + (a & 0xffff), 2);
		return v;
	}
	if (a & 1)
		return (uint16_t)(rd8(a) | rd8(a + 1) << 8);
	const int sh = (int)(a & 2) * 8;
	return (uint16_t)(i960_bus->read(a & ~3u, 0xffffu << sh) >> sh);
}
static inline uint32_t rd32(uint32_t a)
{
	const uint8_t *p = i960_bus->rd[a >> 16];
	if (p && (a & 0xffff) <= 0xfffc) {
		uint32_t v;
		memcpy(&v, p + (a & 0xffff), 4);
		return v;
	}
	if (a & 3)
		return rd8(a) | (uint32_t)rd8(a + 1) << 8 | (uint32_t)rd8(a + 2) << 16 | (uint32_t)rd8(a + 3) << 24;
	return i960_bus->read(a, 0xffffffffu);
}
static inline uint32_t fetch(uint32_t a) { return rd32(a); }
static inline void wr8(uint32_t a, uint8_t v)
{
	uint8_t *p = i960_bus->wr[a >> 16];
	if (p) {
		p[a & 0xffff] = v;
		return;
	}
	if (trap_store(a, &v, 1))
		return;
	const int sh = (int)(a & 3) * 8;
	i960_bus->write(a & ~3u, (uint32_t)v << sh, 0xffu << sh);
}
static inline void wr16(uint32_t a, uint16_t v)
{
	uint8_t *p = i960_bus->wr[a >> 16];
	if (p && (a & 0xffff) != 0xffff) {
		memcpy(p + (a & 0xffff), &v, 2);
		return;
	}
	if ((a & 0xffff) != 0xffff && trap_store(a, &v, 2))
		return;
	if (a & 1) {
		wr8(a, (uint8_t)v);
		wr8(a + 1, (uint8_t)(v >> 8));
		return;
	}
	const int sh = (int)(a & 2) * 8;
	i960_bus->write(a & ~3u, (uint32_t)v << sh, 0xffffu << sh);
}
static inline void wr32(uint32_t a, uint32_t v)
{
	uint8_t *p = i960_bus->wr[a >> 16];
	if (p && (a & 0xffff) <= 0xfffc) {
		memcpy(p + (a & 0xffff), &v, 4);
		return;
	}
	if ((a & 0xffff) <= 0xfffc && trap_store(a, &v, 4))
		return;
	if (a & 3) {
		wr8(a, (uint8_t)v);
		wr8(a + 1, (uint8_t)(v >> 8));
		wr8(a + 2, (uint8_t)(v >> 16));
		wr8(a + 3, (uint8_t)(v >> 24));
		return;
	}
	i960_bus->write(a, v, 0xffffffffu);
}
static inline int is_burst(uint32_t a) { return i960_bus->rd[a >> 16] || i960_bus->wr[a >> 16] || i960_bus->burst(a); }

static void check_pending_irqs(void);
static void do_call(uint32_t adr, int type, uint32_t stack);

static void send_iac(uint32_t adr)
{
	uint32_t iac[4];
	iac[0] = rd32(adr);
	iac[1] = rd32(adr+4);
	iac[2] = rd32(adr+8);
	iac[3] = rd32(adr+12);

	switch(iac[0]>>24) {
	case 0x40:  // generate irq
		break;
	case 0x41:  // test for pending interrupts
		check_pending_irqs();
		break;
	case 0x80:  // store SAT & PRCB in memory
		wr32(iac[1], i960.SAT);
		wr32(iac[1]+4, i960.PRCB);
		break;
	case 0x89:  // invalidate internal instruction cache
		// we do not emulate the instruction cache, so this is safe to ignore
		break;
	case 0x8f:  // enable/disable breakpoints
		// processor breakpoints are not emulated, safe to ignore
		break;
	case 0x91:  // stop processor
		break;
	case 0x92:  // continue initialization
		break;
	case 0x93: // reinit
		i960.SAT  = iac[1];
		i960.PRCB = iac[2];
		i960.IP   = iac[3];
		break;
	default:
		bad("I960: %x: IAC %08x %08x %08x %08x\n", i960.PIP, iac[0], iac[1], iac[2], iac[3]);
	}
}

static uint32_t get_ea(uint32_t opcode)
{
	int abase = (opcode >> 14) & 0x1f;
	if(!(opcode & 0x00001000)) { // MEMA
		uint32_t offset = opcode & 0x1fff;
		if(!(opcode & 0x2000))
			return offset;
		else
			return i960.r[abase]+offset;
	} else {                     // MEMB
		int index = opcode & 0x1f;
		int scale = (opcode >> 7) & 0x7;
		int mode  = (opcode >> 10) & 0xf;
		uint32_t ret;

		switch(mode) {
		case 0x4:
			return i960.r[abase];

		case 0x5:   // address of this instruction + the offset dword + 8
			// which in reality is "address of next instruction + the offset dword"
			ret = fetch(i960.IP);
			i960.IP += 4;
			ret += i960.IP;
			return ret;

		case 0x7:
			return i960.r[abase] + (i960.r[index] << scale);

		case 0xc:
			ret = fetch(i960.IP);
			i960.IP += 4;
			return ret;

		case 0xd:
			ret = fetch(i960.IP) + i960.r[abase];
			i960.IP += 4;
			return ret;

		case 0xe:
			ret = fetch(i960.IP) + (i960.r[index] << scale);
			i960.IP += 4;
			return ret;

		case 0xf:
			ret = fetch(i960.IP) + i960.r[abase] + (i960.r[index] << scale);
			i960.IP += 4;
			return ret;

		default:
			bad("I960: %x: unhandled MEMB mode %x\n", i960.PIP, mode);
			return 0;
		}
	}
}

static inline uint32_t get_1_ri(uint32_t opcode)
{
	if(!(opcode & 0x00000800))
		return i960.r[opcode & 0x1f];
	else
		return opcode & 0x1f;
}

static uint32_t get_2_ri(uint32_t opcode)
{
	if(!(opcode & 0x00001000))
		return i960.r[(opcode>>14) & 0x1f];
	else
		return (opcode>>14) & 0x1f;
}

static uint64_t get_2_ri64(uint32_t opcode)
{
	if(!(opcode & 0x00001000))
		return i960.r[(opcode>>14) & 0x1f] | ((uint64_t)i960.r[((opcode>>14) & 0x1f)+1]<<32);
	else
		return (opcode>>14) & 0x1f;
}

static void set_ri(uint32_t opcode, uint32_t val)
{
	if(!(opcode & 0x00002000))
		i960.r[(opcode>>19) & 0x1f] = val;
	else {
		bad("I960: %x: set_ri on literal?\n", i960.PIP);
	}
}

static void set_ri2(uint32_t opcode, uint32_t val, uint32_t val2)
{
	if(!(opcode & 0x00002000))
	{
		i960.r[(opcode>>19) & 0x1f] = val;
		i960.r[((opcode>>19) & 0x1f)+1] = val2;
	}
	else {
		bad("I960: %x: set_ri2 on literal?\n", i960.PIP);
	}
}

static void set_ri64(uint32_t opcode, uint64_t val)
{
	if(!(opcode & 0x00002000)) {
		i960.r[(opcode>>19) & 0x1f] = val;
		i960.r[((opcode>>19) & 0x1f)+1] = val >> 32;
	} else
		bad("I960: %x: set_ri64 on literal?\n", i960.PIP);
}

static double get_1_rif(uint32_t opcode)
{
	if(!(opcode & 0x00000800))
		return u2f(i960.r[opcode & 0x1f]);
	else {
		int idx = opcode & 0x1f;
		if(idx < 4)
			return i960.fp[idx];
		if(idx == 0x16)
			return 1.0;
		return 0.0;
	}
}

static double get_2_rif(uint32_t opcode)
{
	if(!(opcode & 0x00001000))
		return u2f(i960.r[(opcode>>14) & 0x1f]);
	else {
		int idx = (opcode>>14) & 0x1f;
		if(idx < 4)
			return i960.fp[idx];
		if(idx == 0x16)
			return 1.0;
		return 0.0;
	}
}

static void set_rif(uint32_t opcode, double val)
{
	if(!(opcode & 0x00002000))
		i960.r[(opcode>>19) & 0x1f] = f2u(val);
	else if(!(opcode & 0x00e00000))
		i960.fp[(opcode>>19) & 3] = val;
	else
		bad("I960: %x: set_rif on literal?\n", i960.PIP);
}

static double get_1_rifl(uint32_t opcode)
{
	if(!(opcode & 0x00000800)) {
		uint64_t v = i960.r[opcode & 0x1e];
		v |= ((uint64_t)(i960.r[(opcode & 0x1e)+1]))<<32;
		return u2d(v);
	} else {
		int idx = opcode & 0x1f;
		if(idx < 4)
			return i960.fp[idx];
		if(idx == 0x16)
			return 1.0;
		return 0.0;
	}
}

static double get_2_rifl(uint32_t opcode)
{
	if(!(opcode & 0x00001000)) {
		uint64_t v = i960.r[(opcode >> 14) & 0x1e];
		v |= ((uint64_t)(i960.r[((opcode>>14) & 0x1e)+1]))<<32;
		return u2d(v);
	} else {
		int idx = (opcode>>14) & 0x1f;
		if(idx < 4)
			return i960.fp[idx];
		if(idx == 0x16)
			return 1.0;
		return 0.0;
	}
}

static void set_rifl(uint32_t opcode, double val)
{
	if(!(opcode & 0x00002000)) {
		uint64_t v = d2u(val);
		i960.r[(opcode>>19) & 0x1e] = v;
		i960.r[((opcode>>19) & 0x1e)+1] = v>>32;
	} else if(!(opcode & 0x00e00000))
		i960.fp[(opcode>>19) & 3] = val;
	else
		bad("I960: %x: set_rifl on literal?\n", i960.PIP);
}

static uint32_t get_1_ci(uint32_t opcode)
{
	if(!(opcode & 0x00002000))
		return i960.r[(opcode >> 19) & 0x1f];
	else
		return (opcode >> 19) & 0x1f;
}

static uint32_t get_2_ci(uint32_t opcode)
{
	return i960.r[(opcode >> 14) & 0x1f];
}

static uint32_t get_disp(uint32_t opcode)
{
	return (uint32_t)((int32_t)(opcode << 8) >> 8) - 4;
}

static uint32_t get_disp_s(uint32_t opcode)
{
	return (uint32_t)((int32_t)(opcode << 19) >> 19) - 4;
}

static void cmp_s(int32_t v1, int32_t v2)
{
	i960.AC &= ~7;
	if(v1<v2)
		i960.AC |= 4;
	else if(v1 == v2)
		i960.AC |= 2;
	else
		i960.AC |= 1;
}

static void cmp_u(uint32_t v1, uint32_t v2)
{
	i960.AC &= ~7;
	if(v1<v2)
		i960.AC |= 4;
	else if(v1 == v2)
		i960.AC |= 2;
	else
		i960.AC |= 1;
}

static void concmp_s(int32_t v1, int32_t v2)
{
	i960.AC &= ~7;
	if(v1 <= v2)
		i960.AC |= 2;
	else
		i960.AC |= 1;
}

static void concmp_u(uint32_t v1, uint32_t v2)
{
	i960.AC &= ~7;
	if(v1 <= v2)
		i960.AC |= 2;
	else
		i960.AC |= 1;
}

static void cmp_d(double v1, double v2)
{
	i960.AC &= ~7;
	if(v1<v2)
		i960.AC |= 4;
	else if(v1 == v2)
		i960.AC |= 2;
	else if(v1 > v2)
		i960.AC |= 1;
}

static void bxx(uint32_t opcode, int mask)
{
	if(i960.AC & mask) {
		i960.IP += get_disp(opcode);
		i960.IP &= ~3;
	}
}

static void fxx(uint32_t opcode, int mask)
{
	(void)opcode;
	if(i960.AC & mask) {
		bad("Taking the fault on a FAULT insn not yet supported\n");
	}
}

static void bxx_s(uint32_t opcode, int mask)
{
	if(i960.AC & mask) {
		i960.IP += get_disp_s(opcode);
		i960.IP &= ~3;
	}
}

static void test(uint32_t opcode, int mask)
{
	if(i960.AC & mask)
		i960.r[(opcode>>19) & 0x1f] = 1;
	else
		i960.r[(opcode>>19) & 0x1f] = 0;
}

static double round_to_int(double val)
{
	// apply rounding mode
	switch ((i960.AC >> 30) & 3)
	{
	case 0: return round(val);
	case 1: return floor(val);
	case 2: return ceil(val);
	default: return trunc(val);
	}
}


// interrupt dispatch
static void take_interrupt(int vector, int lvl)
{
	int int_tab =  rd32(i960.PRCB+20);    // interrupt table
	int int_SP  =  rd32(i960.PRCB+24);    // interrupt stack
	int SP;
	uint32_t IRQV;

	IRQV = rd32(int_tab + 36 + (vector-8)*4);

	// start the process
	if(!(i960.PC & 0x2000))    // if this is a nested interrupt, don't re-get int_SP
	{
		SP = int_SP;
	}
	else
	{
		SP = i960.r[I960_SP];
	}

	SP = (SP + 63) & ~63;
	SP += 64;   // add padding to prevent buffer underflow when saving processor state

	do_call(IRQV, 7, SP);

	// save the processor state
	wr32(i960.r[I960_FP]-16, i960.PC);
	wr32(i960.r[I960_FP]-12, i960.AC);
	// store the vector
	wr32(i960.r[I960_FP]-8, vector-8);

	i960.PC &= ~0x1f00;    // clear priority, state, trace-fault pending, and trace enable
	i960.PC |= (lvl<<16);  // set CPU level to current IRQ level
	i960.PC |= 0x2002; // set supervisor mode & interrupt flag
}

static void check_immediate_irqs(void)
{
	const int cpu_pri = (i960.PC >> 16) & 0x1f;

	if ((i960.immediate_irq) && ((cpu_pri < i960.immediate_pri) || (i960.immediate_pri == 31)))
	{
		take_interrupt(i960.immediate_vector, i960.immediate_pri);
		i960.immediate_irq = 0;
	}
}

static void check_pending_irqs(void)
{
	int int_tab = rd32(i960.PRCB + 20);    // interrupt table
	const int cpu_pri = (i960.PC >> 16) & 0x1f;
	int pending_pri = rd32(int_tab);    // read pending priorities
	int take = -1;
	static const uint32_t lvlmask[4] = { 0x000000ff, 0x0000ff00, 0x00ff0000, 0xff000000 };

	for (int lvl = 31; lvl >= 0; lvl--) {
		if ((pending_pri & (1u << lvl)) && ((cpu_pri < lvl) || (lvl == 31))) {
			int word, wordl, wordh;

			// figure out which word contains this level's priorities
			word = ((lvl / 4) * 4) + 4; // (lvl/4) = word address, *4 for byte address, +4 to skip pending priorities
			wordl = (lvl % 4) * 8;
			wordh = (wordl + 8) - 1;

			int vword = rd32(int_tab + word);

			// take the first vector we find for this level
			for (int irq = wordh; irq >= wordl; irq--) {
				if (vword & (1u << irq)) {
					// clear pending bit
					vword &= ~(1u << irq);
					wr32(int_tab + word, vword);
					take = irq;
					break;
				}
			}

			// if no vectors were found at our level, it's an error
			if (take == -1) {

				// try to recover...
				pending_pri &= ~(1u << lvl);
				wr32(int_tab, pending_pri);
				return;
			}

			// if no vectors are waiting for this level, clear the level bit
			if (!(vword & lvlmask[lvl % 4])) {
				pending_pri &= ~(1u << lvl);
				wr32(int_tab, pending_pri);
			}

			take += ((lvl / 4) * 32);

			take_interrupt(take, lvl);
			return;
		}
	}
}

static void do_call(uint32_t adr, int type, uint32_t stack)
{
	int i;
	uint32_t FP;

	// call and callx take 9 cycles base
	i960.icount -= 9;

	// set the new RIP
	i960.r[I960_RIP] = i960.IP;
//  osd_printf_debug("CALL (type %d): FP %x, %x => %x, stack %x, rcache_pos %d\n", type, i960.r[I960_FP], i960.r[I960_RIP], adr, stack, i960.rcache_pos);

	// are we out of cache entries?
	if (i960.rcache_pos >= I960_RCACHE_SIZE) {
		// flush the current register set to the current frame
		FP = i960.r[I960_FP] & ~0x3f;
		for (i = 0; i < 16; i++) {
			wr32(FP + (i*4), i960.r[i]);
		}
	}
	else    // a cache entry is available, use it
	{
		memcpy(&i960.rcache[i960.rcache_pos][0], i960.r, 0x10 * sizeof(uint32_t));
		i960.rcache_frame_addr[i960.rcache_pos] = i960.r[I960_FP] & ~0x3f;
	}
	i960.rcache_pos++;

	i960.IP = adr;
	i960.r[I960_PFP] = i960.r[I960_FP] & ~7;
	i960.r[I960_PFP] |= type;

	if(type == 7) { // interrupts need special handling
		// set the stack to the passed-in value to properly handle nested interrupts
		// (can't set it externally or the original program's SP will be lost)
		i960.r[I960_SP] = stack;
	}

	i960.r[I960_FP]  = (i960.r[I960_SP] + 63) & ~63;
	i960.r[I960_SP]  = i960.r[I960_FP] + 64;
}

static void do_ret_0(void)
{
//  int type = i960.r[I960_PFP] & 7;

	i960.r[I960_FP] = i960.r[I960_PFP] & ~0x3f;

	i960.rcache_pos--;

	// normal situation: if we're still above rcache size, we're not in cache.
	// abnormal situation (after the app does a FLUSHREG): rcache_pos will be 0
	// coming in, but we must still treat it as a not-in-cache situation.
	if ((i960.rcache_pos >= I960_RCACHE_SIZE) || (i960.rcache_pos < 0))
	{
		int i;
		for(i=0; i<0x10; i++)
			i960.r[i] = rd32(i960.r[I960_FP]+4*i);

		if (i960.rcache_pos < 0)
		{
			i960.rcache_pos = 0;
		}
	}
	else
	{
		memcpy(i960.r, i960.rcache[i960.rcache_pos], 0x10*sizeof(uint32_t));
	}

//  osd_printf_debug("RET (type %d): FP %x, %x => %x, rcache_pos %d\n", type, i960.r[I960_FP], i960.IP, i960.r[I960_RIP], i960.rcache_pos);
	i960.IP = i960.r[I960_RIP];
}

static void do_ret(void)
{
	uint32_t x, y;
	i960.icount -= 7;
	switch(i960.r[I960_PFP] & 7) {
	case 0:
		do_ret_0();
		break;

	case 7:
		x = rd32(i960.r[I960_FP]-16);
		y = rd32(i960.r[I960_FP]-12);
		do_ret_0();
		i960.AC = y;
		// #### test supervisor
		i960.PC = x;

		// check for another IRQ now that we're back
		check_pending_irqs();
		break;

	default:
		bad("I960: %x: Unsupported return mode %d\n", i960.PIP, i960.r[I960_PFP] & 7);
	}
}

// if last opcode was a multi dword burst read opcode save the data here
// i.e. Model 2 FIFO reads with ldl, ldt, ldq
static void burst_stall_save(uint32_t t1, uint32_t t2, int index, int size, int iswriteop)
{
	i960.stall_state.t1 = t1;
	i960.stall_state.t2 = t2;
	i960.stall_state.index = index;
	i960.stall_state.size = size;
	i960.stall_state.iswriteop = iswriteop;
	i960.stall_state.burst_mode = 1;
}

// resume from a burst stall opcode
static void execute_burst_stall_op(uint32_t opcode)
{
	int i;
	// in case opcode uses an operand call effective address function to fix IP register
	(void)get_ea(opcode);

	// check if our data is ready
	for(i=i960.stall_state.index ; i<i960.stall_state.size ;i++)
	{
		// count down 1 icount for every op
		i960.icount--;
		if(i960.stall_state.iswriteop )
			wr32(i960.stall_state.t1, i960.r[i960.stall_state.t2+i]);
		else
			i960.r[i960.stall_state.t2+i] = rd32(i960.stall_state.t1);

		// if the host returned stall just save the index and try again on a later moment
		if(i960.stalled )
		{
			i960.stall_state.index = i;
			return;
		}
	}

	// clear stall burst mode
	i960.stall_state.burst_mode = 0;
	// now that we are done we might as well check if there's an irq too
	check_immediate_irqs();
}

// a wait loop: ld (or ldob) address,rX, then any of addo 1,rN,rN; shro #n,rX,rX; and #bits,rX,rX; then cmpibe of rX and
// rV back to the ld. Until the slice ends each turn only adds 1 to rN: the whole turns that fit are done at once (the
// cycles the same as one by one)
static void idle_loop(uint32_t opcode)
{
	uint32_t a = i960.IP;
	const uint32_t ld = fetch(a);
	if (((ld & 0xff07ffff) != 0x90003000 && (ld & 0xff07ffff) != 0x80003000) || !i960_bus->steady || (opcode & 0x2000))
		return;
	const uint32_t x = (ld >> 19) & 0x1f, r1 = (opcode >> 19) & 0x1f, r2 = (opcode >> 14) & 0x1f, v = r1 == x ? r2 : r1;
	const uint32_t adr = fetch(a + 4);
	if ((r1 == x) == (r2 == x) || (!i960_bus->steady(adr) && !(i960_bus->rd[adr >> 16] && (adr >> 20) == 5)))
		return;
	// (this turn's value may have been read in the slice before: the next one's decides)
	uint32_t val = ld >> 24 == 0x80 ? rd8(adr) : rd32(adr);
	int n = -1, cost = 8;
	for (a += 8; a != i960.PIP; a += 4, cost++) {
		const uint32_t op = fetch(a), f = op >> 24 << 4 | ((op >> 7) & 0xf), d = (op >> 19) & 0x1f;
		const int m1 = (op >> 11) & 1, m2 = (op >> 12) & 1;
		if ((op & 0x2060) || m1 == m2)
			return;
		const uint32_t lit = m1 ? op & 0x1f : (op >> 14) & 0x1f, r = m1 ? (op >> 14) & 0x1f : op & 0x1f;
		if (r != d)
			return;
		if (f == 0x590 && lit == 1 && n < 0 && d != x && d != v)
			n = (int)d;          // addo
		else if (f == 0x598 && m1 && d == x)
			val >>= lit;         // shro
		else if (f == 0x581 && d == x)
			val &= lit;          // and
		else
			return;
	}
	if (val != i960.r[v] || i960.icount <= cost)
		return;
	const int turns = (i960.icount - 1) / cost;
	if (n >= 0)
		i960.r[n] += (uint32_t)turns;
	i960.icount -= turns * cost;
}

// Virtua Fighter 2's wait while it unpacks a scene: until a byte of the work RAM is set or the board's timer 3 is down
// to r13. Its turns take the same cycles and the timer goes down by as many: those that would go round again are done at
// once, the one that leaves runs as it is
#define TIMER_LOOP_OP 0x317b5fdc   // its last instruction, cmpobg r15,r13
#define TIMER_LOOP_CYCLES 23
static void timer_loop(void)
{
	static const uint32_t loop[] = {
		0x80703000, 0x00500000,   // ldob 0x500000,r14
		0x3503a020,               // cmpobne 0,r14,out
		0x98703000, 0x00f00008,   // ldl 0xf00008,r14
		0x8c703000, 0x000fffff,   // lda 0xfffff,r14
		0x587b808f,               // and r15,r14,r15
		0x327b8008 };             // cmpobe r15,r14,out
	const uint32_t t = i960.r[15], end = i960.r[13];
	if (i960.PIP - i960.IP != sizeof(loop) || i960.icount <= TIMER_LOOP_CYCLES || t <= end)
		return;
	for (unsigned k = 0; k < sizeof(loop) / 4; k++)
		if (fetch(i960.IP + k * 4) != loop[k])
			return;
	if (rd8(0x500000) || (rd32(0xf0000c) & 0xfffff) == t)   // (or the timer stands still)
		return;
	uint32_t turns = (uint32_t)(i960.icount - 1) / TIMER_LOOP_CYCLES;
	const uint32_t left = (t - end - 1) / TIMER_LOOP_CYCLES;
	if (left < turns)
		turns = left;
	i960.r[15] -= turns * TIMER_LOOP_CYCLES;
	i960.icount -= (int)(turns * TIMER_LOOP_CYCLES);
}

static void execute_op(uint32_t opcode)
{
	uint32_t t1, t2;
	double t1f, t2f;

	switch(opcode >> 24) {
		case 0x08: // b
			i960.icount--;
			i960.IP += get_disp(opcode);
			break;

		case 0x09: // call
			do_call(i960.IP+get_disp(opcode), 0, i960.r[I960_SP]);
			break;

		case 0x0a: // ret
			do_ret();
			break;

		case 0x0b: // bal
			i960.icount -= 5;
			i960.r[0x1e] = i960.IP;
			i960.IP += get_disp(opcode);
			break;

		case 0x10: // bno
			i960.icount--;
			if(!(i960.AC & 7)) {
				i960.IP += get_disp(opcode);
			}
			break;

		case 0x11: // bg
			i960.icount--;
			bxx(opcode, 1);
			break;

		case 0x12: // be
			i960.icount--;
			bxx(opcode, 2);
			break;

		case 0x13: // bge
			i960.icount--;
			bxx(opcode, 3);
			break;

		case 0x14: // bl
			i960.icount--;
			bxx(opcode, 4);
			break;

		case 0x15: // bne
			i960.icount--;
			bxx(opcode, 5);
			break;

		case 0x16: // ble
			i960.icount--;
			bxx(opcode, 6);
			break;

		case 0x17: // bo
			i960.icount--;
			bxx(opcode, 7);
			break;

		case 0x18: // faultno
			i960.icount--;
			if(!(i960.AC & 7)) {
				i960.IP += get_disp(opcode);
			}
			break;

		case 0x19: // faultg
			i960.icount--;
			fxx(opcode, 1);
			break;

		case 0x1a: // faulte
			i960.icount--;
			fxx(opcode, 2);
			break;

		case 0x1b: // faultge
			i960.icount--;
			fxx(opcode, 3);
			break;

		case 0x1c: // faultl
			i960.icount--;
			fxx(opcode, 4);
			break;

		case 0x1d: // faultne
			i960.icount--;
			fxx(opcode, 5);
			break;

		case 0x1e: // faultle
			i960.icount--;
			fxx(opcode, 6);
			break;

		case 0x1f: // faulto
			i960.icount--;
			fxx(opcode, 7);
			break;

		case 0x20: // testno
			i960.icount--;
			if(!(i960.AC & 7))
				i960.r[(opcode>>19) & 0x1f] = 1;
			else
				i960.r[(opcode>>19) & 0x1f] = 0;
			break;

		case 0x21: // testg
			i960.icount--;
			test(opcode, 1);
			break;

		case 0x22: // teste
			i960.icount--;
			test(opcode, 2);
			break;

		case 0x23: // testge
			i960.icount--;
			test(opcode, 3);
			break;

		case 0x24: // testl
			i960.icount--;
			test(opcode, 4);
			break;

		case 0x25: // testne
			i960.icount--;
			test(opcode, 5);
			break;

		case 0x26: // testle
			i960.icount--;
			test(opcode, 6);
			break;

		case 0x27: // testo
			i960.icount--;
			test(opcode, 7);
			break;

		case 0x30: // bbc
			i960.icount -= 4;
			t1 = get_1_ci(opcode) & 0x1f;
			t2 = get_2_ci(opcode);
			if(!(t2 & (1u << t1))) {
				i960.AC = (i960.AC & ~7) | 2;
				i960.IP += get_disp_s(opcode);
			} else
				i960.AC &= ~7;
			break;

		case 0x31: // cmp0bg
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_u(t1, t2);
			bxx_s(opcode, 1);
			if (opcode == TIMER_LOOP_OP)
				timer_loop();
			break;

		case 0x32: // cmpobe
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_u(t1, t2);
			bxx_s(opcode, 2);
			break;

		case 0x33: // cmpobge
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_u(t1, t2);
			bxx_s(opcode, 3);
			break;

		case 0x34: // cmpobl
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_u(t1, t2);
			bxx_s(opcode, 4);
			break;

		case 0x35: // cmpobne
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_u(t1, t2);
			bxx_s(opcode, 5);
			break;

		case 0x36: // cmpoble
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_u(t1, t2);
			bxx_s(opcode, 6);
			break;

		case 0x37: // bbs
			i960.icount -= 4;
			t1 = get_1_ci(opcode) & 0x1f;
			t2 = get_2_ci(opcode);
			if(t2 & (1u << t1)) {
				i960.AC = (i960.AC & ~7) | 2;
				i960.IP += get_disp_s(opcode);
			} else
				i960.AC &= ~7;
			break;

		case 0x39: // cmpibg
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_s(t1, t2);
			bxx_s(opcode, 1);
			break;

		case 0x3a: // cmpibe
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_s(t1, t2);
			bxx_s(opcode, 2);
			if(i960.PIP - i960.IP - 8 <= 12)
				idle_loop(opcode);
			break;

		case 0x3b: // cmpibge
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_s(t1, t2);
			bxx_s(opcode, 3);
			break;

		case 0x3c: // cmpibl
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_s(t1, t2);
			bxx_s(opcode, 4);
			break;

		case 0x3d: // cmpibne
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_s(t1, t2);
			bxx_s(opcode, 5);
			break;

		case 0x3e: // cmpible
			i960.icount -= 4;
			t1 = get_1_ci(opcode);
			t2 = get_2_ci(opcode);
			cmp_s(t1, t2);
			bxx_s(opcode, 6);
			break;

		case 0x58:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // notbit
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 ^ (1u << (t1 & 31)));
				break;

			case 0x1: // and
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 & t1);
				break;

			case 0x2: // andnot
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 & ~t1);
				break;

			case 0x3: // setbit
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 | (1u << (t1 & 31)));
				break;

			case 0x4: // notand
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, (~t2) & t1);
				break;

			case 0x6: // xor
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 ^ t1);
				break;

			case 0x7: // or
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 | t1);
				break;

			case 0x8: // nor
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, ((~t2) & (~t1)));
				break;

			case 0x9: // xnor
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, ~(t2 ^ t1));
				break;

			case 0xa: // not
				i960.icount--;
				t1 = get_1_ri(opcode);
				set_ri(opcode, ~t1);
				break;

			case 0xb: // ornot
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 | ~t1);
				break;

			case 0xc: // clrbit
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2 & ~(1u << (t1 & 31)));
				break;

			case 0xd: // notor
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, (~t2) | t1);
				break;

			case 0xe: // nand
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, ~t2 | ~t1);
				break;

			case 0xf: // alterbit
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				if(i960.AC & 2)
					set_ri(opcode, t2 | (1u << (t1 & 31)));
				else
					set_ri(opcode, t2 & ~(1u << (t1 & 31)));
				break;

			default:
				bad("I960: %x: Unhandled 58.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x59:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // addo
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2+t1);
				break;

			case 0x1: // addi
				// #### overflow
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2+t1);
				break;

			case 0x2: // subo
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2-t1);
				break;

			case 0x3: // subi
				// #### overflow
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2-t1);
				break;

			case 0x8: // shro
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t1 >= 32 ? 0 : t2>>t1);
				break;

			case 0xa: // shrdi
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				if(t1 >= 32)
					set_ri(opcode, 0);
				else if(((int32_t)t2) < 0) {
					if(t2 & ((1u << t1)-1))
						set_ri(opcode, (((int32_t)t2)>>t1)+1);
					else
						set_ri(opcode, ((int32_t)t2)>>t1);
				} else
					set_ri(opcode, t2>>t1);
				break;

			case 0xb: // shri
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				if(t1 >= 32)
					set_ri(opcode, (int32_t)t2 < 0 ? -1 : 0);
				else
					set_ri(opcode, ((int32_t)t2)>>t1);
				break;

			case 0xc: // shlo
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t1 >= 32 ? 0 : t2<<t1);
				break;

			case 0xd: // rotate
				i960.icount--;
				t1 = get_1_ri(opcode) & 0x1f;
				t2 = get_2_ri(opcode);
				set_ri(opcode, (t2 << t1) | (t2 >> ((32 - t1) & 31)));
				break;

			case 0xe: // shli
				// missing overflow
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				// TODO: on later models, sign is always preserved even upon overflow
				set_ri(opcode, t1 >= 32 ? 0 : t2<<t1);
				break;

			default:
				bad("I960: %x: Unhandled 59.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x5a:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // cmpo
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				cmp_u(t1, t2);
				break;

			case 0x1: // cmpi
				i960.icount--;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				cmp_s(t1, t2);
				break;

			case 0x2: // concmpo
				i960.icount--;
				if(!(i960.AC & 0x4)) {
					t1 = get_1_ri(opcode);
					t2 = get_2_ri(opcode);
					concmp_u(t1, t2);
				}
				break;

			case 0x3: // concmpi
				i960.icount--;
				if(!(i960.AC & 0x4)) {
					t1 = get_1_ri(opcode);
					t2 = get_2_ri(opcode);
					concmp_s(t1, t2);
				}
				break;

			case 0x4: // cmpinco
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				cmp_u(t1, t2);
				set_ri(opcode, t2+1);
				break;

			case 0x5: // cmpinci
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				cmp_s(t1, t2);
				set_ri(opcode, t2+1);
				break;

			case 0x6: // cmpdeco
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				cmp_u(t1, t2);
				set_ri(opcode, t2-1);
				break;

			case 0x7: // cmpdeci
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				cmp_s(t1, t2);
				set_ri(opcode, t2-1);
				break;

			case 0xc: // scanbyte
				i960.icount -= 2;
				i960.AC &= ~7;     // clear CC
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				if ((t1 & 0xff000000) == (t2 & 0xff000000) ||
					(t1 & 0x00ff0000) == (t2 & 0x00ff0000) ||
					(t1 & 0x0000ff00) == (t2 & 0x0000ff00) ||
					(t1 & 0x000000ff) == (t2 & 0x000000ff))
				{
					i960.AC |= 2;
				}
				break;

			case 0xe: // chkbit
				i960.icount -= 2;
				t1 = get_1_ri(opcode) & 0x1f;
				t2 = get_2_ri(opcode);
				if(t2 & (1u << t1))
					i960.AC = (i960.AC & ~7) | 2;
				else
					i960.AC &= ~7;
				break;

			default:
				bad("I960: %x: Unhandled 5a.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x5b:
			switch((opcode >> 7) & 0xf) {
			case 0x0:   // addc
				{
					uint64_t res;

					i960.icount -= 2;
					t1 = get_1_ri(opcode);
					t2 = get_2_ri(opcode);
					res = t2+(t1+((i960.AC>>1)&1));
					set_ri(opcode, res&0xffffffff);

					i960.AC &= ~0x3;   // clear C and V
					// set carry
					i960.AC |= ((res) & (((uint64_t)1) << 32)) ? 0x2 : 0;
					// set overflow
					i960.AC |= (((res) ^ (t1)) & ((res) ^ (t2)) & 0x80000000) ? 1: 0;
				}
				break;

			case 0x2:   // subc
				{
					uint64_t res;

					i960.icount -= 2;
					t1 = get_1_ri(opcode);
					t2 = get_2_ri(opcode);
					res = t2-(t1+((i960.AC>>1)&1));
					set_ri(opcode, res&0xffffffff);

					i960.AC &= ~0x3;   // clear C and V
					// set carry
					i960.AC |= ((res) & (((uint64_t)1) << 32)) ? 0x2 : 0;
					// set overflow
					i960.AC |= (((t2) ^ (t1)) & ((t2) ^ (res)) & 0x80000000) ? 1 : 0;
				}
				break;

			default:
				bad("I960: %x: Unhandled 5b.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x5c:
			switch((opcode >> 7) & 0xf) {
			case 0xc: // mov
				i960.icount -= 2;
				t1 = get_1_ri(opcode);
				set_ri(opcode, t1);
				break;

			default:
				bad("I960: %x: Unhandled 5c.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x5d:
			switch((opcode >> 7) & 0xf) {
			case 0xc: // movl
				i960.icount -= 2;
				t2 = (opcode>>19) & 0x1e;
				if(opcode & 0x00000800) { // litteral
					t1 = opcode & 0x1f;
					i960.r[t2] = i960.r[t2+1] = t1;
				} else
					memcpy(i960.r+t2, i960.r+(opcode & 0x1f), 2*sizeof(uint32_t));
				break;

			default:
				bad("I960: %x: Unhandled 5d.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x5e:
			switch((opcode >> 7) & 0xf) {
			case 0xc: // movt
				i960.icount -= 3;
				t2 = (opcode>>19) & 0x1c;
				if(opcode & 0x00000800) { // litteral
					t1 = opcode & 0x1f;
					i960.r[t2] = i960.r[t2+1] = i960.r[t2+2]= t1;
				} else
					memcpy(i960.r+t2, i960.r+(opcode & 0x1f), 3*sizeof(uint32_t));
				break;

			default:
				bad("I960: %x: Unhandled 5e.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x5f:
			switch((opcode >> 7) & 0xf) {
			case 0xc: // movq
				i960.icount -= 4;
				t2 = (opcode>>19) & 0x1c;
				if(opcode & 0x00000800) { // litteral
					t1 = opcode & 0x1f;
					i960.r[t2] = i960.r[t2+1] = i960.r[t2+2] = i960.r[t2+3] = t1;
				} else
					memcpy(i960.r+t2, i960.r+(opcode & 0x1f), 4*sizeof(uint32_t));
				break;

			default:
				bad("I960: %x: Unhandled 5f.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x60:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // synmov
				i960.icount -= 6;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				// interrupt control register
				if(t1 == 0xff000004)
					i960.ICR = rd32(t2);
				else
					wr32(t1,    rd32(t2));
				i960.AC = (i960.AC & ~7) | 2;
				break;

			case 0x2: // synmovq
				i960.icount -= 12;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				if(t1 == 0xff000010)
					send_iac(t2);
				else {
					wr32(t1,    rd32(t2));
					wr32(t1+4,  rd32(t2+4));
					wr32(t1+8,  rd32(t2+8));
					wr32(t1+12, rd32(t2+12));
				}
				i960.AC = (i960.AC & ~7) | 2;
				break;

			default:
				bad("I960: %x: Unhandled 60.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x64:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // spanbit
				{
					uint32_t res = 0xffffffff;
					int i;

					i960.icount -= 10;

					t1 = get_1_ri(opcode);
					i960.AC &= ~7;

					for (i = 31; i >= 0; i--)
					{
						if (!(t1 & (1u << i)))
						{
							i960.AC |= 2;
							res = i;
							break;
						}
					}

					set_ri(opcode, res);
				}
				break;

			case 0x1: // scanbit
				{
					uint32_t res = 0xffffffff;
					int i;

					i960.icount -= 10;

					t1 = get_1_ri(opcode);
					i960.AC &= ~7;

					for (i = 31; i >= 0; i--)
					{
						if (t1 & (1u << i))
						{
							i960.AC |= 2;
							res = i;
							break;
						}
					}

					set_ri(opcode, res);
				}
				break;

			case 0x4: // dmovt
				/*
				    The dmovt instruction moves a 32-bit word from one register to another
				    and tests the least-significant byte of the operand to determine if it is a
				    valid ASCII-coded decimal digit (001100002 through 001110012,
				    corresponding to the decimal digits 0 through 9). For valid digits, the
				    condition code (CC) is set to 000; otherwise the condition code is set to
				    010.
				*/
				i960.icount -= 7;
				t1 = get_1_ri(opcode);
				set_ri(opcode, t1);
				i960.AC &= 0xfff8;
				if ((t1 & 0xff) < 0x30 || (t1 & 0xff) > 0x39)
					i960.AC |= 2;
				break;

			case 0x5: // modac
				i960.icount -= 10;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, i960.AC);
				i960.AC = (i960.AC & ~t1) | (t2 & t1);
				break;

			default:
				bad("I960: %x: Unhandled 64.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x65:
			switch((opcode >> 7) & 0xf) {
			case 0x5: // modpc
				i960.icount -= 10;
				t1 = i960.PC;
				t2 = get_2_ri(opcode);
				i960.PC = (i960.PC & ~t2) | (i960.r[(opcode>>19) & 0x1f] & t2);
				set_ri(opcode, t1);
				if ((t1 >> 16 & 0x1f) > (i960.PC >> 16 & 0x1f))
					check_pending_irqs();
				break;

			default:
				bad("I960: %x: Unhandled 65.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x66:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // calls
				t1 = get_1_ri(opcode);
				t2 = rd32(i960.SAT + 152);    // get pointer to system procedure table
				t2 = rd32(t2 + 48 + (t1 * 4));
				if ((t2 & 3) != 0)
				{
					bad("I960: system calls that jump into supervisor mode aren't yet supported\n");
				}
				do_call(t2, 0, i960.r[I960_SP]);
				break;

			case 0xd: // flushreg
				if (i960.rcache_pos > 4)
				{
					i960.rcache_pos = 4;
				}
				for(t1=0; (int32_t)t1 < i960.rcache_pos; t1++)
				{
					int i;

					for (i = 0; i < 0x10; i++)
					{
						wr32(i960.rcache_frame_addr[t1] + (i * sizeof(uint32_t)), i960.rcache[t1][i]);
					}
				}
				i960.rcache_pos = 0;
				break;

			default:
				bad("I960: %x: Unhandled 66.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x67:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // emul
				i960.icount -= 37;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);

				set_ri64(opcode, (uint64_t)t1 * t2);
				break;

			case 0x1: // ediv
				i960.icount -= 37;
				{
					uint64_t src1, src2;

					src1 = get_1_ri(opcode);
					src2 = get_2_ri64(opcode);

					set_ri2(opcode, src2 % src1, src2 / src1);
				}
				break;

			case 0x4: // cvtir
				i960.icount -= 30;
				t1 = get_1_ri(opcode);
				set_rif(opcode, (double)(int32_t)t1);
				break;

			case 0x5: // cvtilr
				i960.icount -= 30;
				t1 = get_1_ri(opcode);
				set_rifl(opcode, (double)(int32_t)t1);
				break;

			case 0x6: // scalerl
				i960.icount -= 30;
				t1 = get_1_ri(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, t2f * pow(2.0, (double)(int32_t)t1));
				break;

			case 0x7: // scaler
				i960.icount -= 30;
				t1 = get_1_ri(opcode);
				t2f = get_2_rif(opcode);
			set_rif(opcode, t2f * pow(2.0, (double)(int32_t)t1));
				break;

			default:
				bad("I960: %x: Unhandled 67.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x68:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // atanr
				i960.icount -= 267;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, atan2(t2f, t1f));
				break;

			case 0x1: // logepr
				i960.icount -= 400;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, t2f*log2(t1f+1.0));
				break;

			case 0x2: // logr
				i960.icount -= 438;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, t2f*log2(t1f));
				break;

			case 0x3: // remr
				i960.icount -= 67; // (67 to 75878 depending on opcodes!!!)
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, fmod(t2f, t1f));
				break;

			case 0x5: // cmpr
				i960.icount -= 10;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				cmp_d(t1f, t2f);
				break;

			case 0x8: // sqrtr
				i960.icount -= 104;
				t1f = get_1_rif(opcode);
				set_rif(opcode, sqrt(t1f));
				break;

			case 0x9: // expr
				i960.icount -= 334; // checkme
				t1f = get_1_rif(opcode);
				set_rif(opcode, pow(2.0, t1f) - 1.0);
				break;

			case 0xa: // logbnr
				i960.icount -= 37;
				t1f = get_1_rif(opcode);
				set_rif(opcode, logb(t1f));
				break;

			case 0xb: // roundr
				i960.icount -= 69;
				t1f = get_1_rif(opcode);
				set_rif(opcode, round_to_int(t1f));
				break;

			case 0xc: // sinr
				i960.icount -= 406;
				t1f = get_1_rif(opcode);
				set_rif(opcode, sin(t1f));
				break;

			case 0xd: // cosr
				i960.icount -= 406;
				t1f = get_1_rif(opcode);
				set_rif(opcode, cos(t1f));
				break;

			case 0xe: // tanr
				i960.icount -= 293;
				t1f = get_1_rif(opcode);
				set_rif(opcode, tan(t1f));
				break;

			default:
				bad("I960: %x: Unhandled 68.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x69:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // atanrl
				i960.icount -= 350;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, atan2(t2f, t1f));
				break;

			case 0x2: // logrl
				i960.icount -= 438;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, t2f*log2(t1f));
				break;

			case 0x5: // cmprl
				i960.icount -= 12;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				cmp_d(t1f, t2f);
				break;

			case 0x8: // sqrtrl
				i960.icount -= 104;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, sqrt(t1f));
				break;

			case 0x9: // exprl
				i960.icount -= 334;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, pow(2.0, t1f)-1.0);
				break;

			case 0xa: // logbnrl
				i960.icount -= 37;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, logb(t1f));
				break;

			case 0xb: // roundrl
				i960.icount -= 70;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, round_to_int(t1f));
				break;

			case 0xc: // sinrl
				i960.icount -= 441;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, sin(t1f));
				break;

			case 0xd: // cosrl
				i960.icount -= 441;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, cos(t1f));
				break;

			case 0xe: // tanrl
				i960.icount -= 323;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, tan(t1f));
				break;

			default:
				bad("I960: %x: Unhandled 69.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x6c:
			switch((opcode >> 7) & 0xf) {
			case 0x0: // cvtri
				i960.icount -= 33;
				t1f = get_1_rif(opcode);
				set_ri(opcode, (int32_t)round_to_int(t1f));
				break;

			case 0x1: // cvtril
				i960.icount -= 35;
				t1f = get_1_rif(opcode);
				set_ri64(opcode, (int64_t)round_to_int(t1f));
				break;

			case 0x2: // cvtzri
				i960.icount -= 43;
				t1f = get_1_rif(opcode);
				set_ri(opcode, (int32_t)t1f);
				break;

			case 0x3: // cvtzril
				i960.icount -= 44;
				t1f = get_1_rif(opcode);
				set_ri64(opcode, (int64_t)t1f);
				break;

			case 0x9: // movr
				i960.icount -= 5;
				t1f = get_1_rif(opcode);
				set_rif(opcode, t1f);
				break;

			default:
				bad("I960: %x: Unhandled 6c.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x6d:
			switch((opcode >> 7) & 0xf) {
			case 0x9: // movrl
				i960.icount -= 6;
				t1f = get_1_rifl(opcode);
				set_rifl(opcode, t1f);
				break;

			default:
				bad("I960: %x: Unhandled 6d.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x6e:
			switch((opcode >> 7) & 0xf) {
			case 0x1: // movre
				{
					uint32_t *src=NULL, *dst=NULL;

					i960.icount -= 8;

					if(!(opcode & 0x00000800)) {
						src = (uint32_t *)&i960.r[opcode & 0x1e];
					} else {
						int idx = opcode & 0x1f;
						if(idx < 4)
							src = (uint32_t *)(void *)&i960.fp[idx];
					}

					if(!(opcode & 0x00002000)) {
						dst = (uint32_t *)&i960.r[(opcode>>19) & 0x1e];
					} else if(!(opcode & 0x00e00000))
						dst = (uint32_t *)(void *)&i960.fp[(opcode>>19) & 3];

					dst[0] = src[0];
					dst[1] = src[1];
					dst[2] = src[2]&0xffff;
				}
				break;
			case 0x2: // cpysre
				i960.icount -= 8;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);

				if (t2f >= 0.0)
					set_rifl(opcode, fabs(t1f));
				else
					set_rifl(opcode, -fabs(t1f));
				break;
			default:
				bad("I960: %x: Unhandled 6e.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x70:
			switch((opcode >> 7) & 0xf) {
			case 0x1: // mulo
				i960.icount -= 18;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2*t1);
				break;

			case 0x8: // remo
				i960.icount -= 37;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, t2%t1);
				break;

			case 0xb: // divo
				i960.icount -= 37;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				if (t1 == 0)    // HACK!
					set_ri(opcode, 0);
				else
					set_ri(opcode, t2/t1);
				break;

			default:
				bad("I960: %x: Unhandled 70.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x74:
			switch((opcode >> 7) & 0xf) {
			case 0x1: // muli
				i960.icount -= 18;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, ((int32_t)t2)*((int32_t)t1));
				break;

			case 0x8: // remi
				i960.icount -= 37;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, ((int32_t)t2)%((int32_t)t1));
				break;

			case 0x9:{// modi
				int32_t src1, src2, dst;
				i960.icount -= 37;
				src1 = (int32_t)get_1_ri(opcode);
				src2 = (int32_t)get_2_ri(opcode);
				dst = src2 - ((src2/src1)*src1);
				if(((src2*src1) < 0) && (dst != 0))
					dst += src1;
				set_ri(opcode, dst);
				break;
			}

			case 0xb: // divi
				i960.icount -= 37;
				t1 = get_1_ri(opcode);
				t2 = get_2_ri(opcode);
				set_ri(opcode, ((int32_t)t2)/((int32_t)t1));
				break;

			default:
				bad("I960: %x: Unhandled 74.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x78:
			switch((opcode >> 7) & 0xf) {
			case 0xb: // divr
				i960.icount -= 35;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, t2f/t1f);
				break;

			case 0xc: // mulr
				i960.icount -= 18;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, t2f*t1f);
				break;

			case 0xd: // subr
				i960.icount -= 10;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, t2f-t1f);
				break;

			case 0xf: // addr
				i960.icount -= 10;
				t1f = get_1_rif(opcode);
				t2f = get_2_rif(opcode);
				set_rif(opcode, t2f+t1f);
				break;

			default:
				bad("I960: %x: Unhandled 78.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x79:
			switch((opcode >> 7) & 0xf) {
			case 0xb: // divrl
				i960.icount -= 77;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, t2f/t1f);
				break;

			case 0xc: // mulrl
				i960.icount -= 36;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, t2f*t1f);
				break;

			case 0xd: // subrl
				i960.icount -= 13;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, t2f-t1f);
				break;

			case 0xf: // addrl
				i960.icount -= 13;
				t1f = get_1_rifl(opcode);
				t2f = get_2_rifl(opcode);
				set_rifl(opcode, t2f+t1f);
				break;

			default:
				bad("I960: %x: Unhandled 79.%x\n", i960.PIP, (opcode >> 7) & 0xf);
			}
			break;

		case 0x80: { // ldob
			i960.icount -= 4;
			uint8_t v = rd8(get_ea(opcode));
			if(!i960.stalled)
				i960.r[(opcode>>19)&0x1f] = v;
			break;
		}

		case 0x82: // stob
			i960.icount -= 2;
			wr8(get_ea(opcode), i960.r[(opcode>>19)&0x1f]);
			break;

		case 0x84: // bx
			i960.icount -= 3;
			i960.IP = get_ea(opcode);
			break;

		case 0x85: // balx
			i960.icount -= 5;
			t1 = get_ea(opcode);
			i960.r[(opcode>>19)&0x1f] = i960.IP;
			i960.IP = t1;
			break;

		case 0x86: // callx
			t1 = get_ea(opcode);
			do_call(t1, 0, i960.r[I960_SP]);
			break;

		case 0x88: { // ldos
			i960.icount -= 4;
			uint16_t v = rd16(get_ea(opcode));
			if(!i960.stalled)
				i960.r[(opcode>>19)&0x1f] = v;
			break;
		}

		case 0x8a: // stos
			i960.icount -= 2;
			wr16(get_ea(opcode), i960.r[(opcode>>19)&0x1f]);
			break;

		case 0x8c: // lda
			i960.icount--;
			i960.r[(opcode>>19)&0x1f] = get_ea(opcode);
			break;

		case 0x90: { // ld
			i960.icount -= 4;
			uint32_t v = rd32(get_ea(opcode));
			if(!i960.stalled)
				i960.r[(opcode>>19)&0x1f] = v;
			break;
		}

		case 0x92: // st
			i960.icount -= 2;
			wr32(get_ea(opcode), i960.r[(opcode>>19)&0x1f]);
			break;

		case 0x98:{// ldl
			int i;
			i960.icount -= 5;
			t1 = get_ea(opcode);
			t2 = (opcode>>19)&0x1e;
			for(i=0; i<2; i++) {
				const uint32_t v = rd32(t1);
				if(i960.stalled)
				{
					burst_stall_save(t1,t2,i,2,0);
					return;
				}
				i960.r[t2+i] = v;
				if(is_burst(t1))
					t1 += 4;
			}
			break;
		}

		case 0x9a:{// stl
			int i;
			i960.icount -= 3;
			t1 = get_ea(opcode);
			t2 = (opcode>>19)&0x1e;
			for(i=0; i<2; i++) {
				wr32(t1, i960.r[t2+i]);
				if(i960.stalled)
				{
					burst_stall_save(t1,t2,i,2,1);
					return;
				}
				if(is_burst(t1))
					t1 += 4;
			}
			break;
		}

		case 0xa0:{// ldt
			int i;
			i960.icount -= 6;
			t1 = get_ea(opcode);
			t2 = (opcode>>19)&0x1c;
			for(i=0; i<3; i++) {
				const uint32_t v = rd32(t1);
				if(i960.stalled)
				{
					burst_stall_save(t1,t2,i,3,0);
					return;
				}
				i960.r[t2+i] = v;
				if(is_burst(t1))
					t1 += 4;
			}
			break;
		}

		case 0xa2:{// stt
			int i;
			i960.icount -= 4;
			t1 = get_ea(opcode);
			t2 = (opcode>>19)&0x1c;
			for(i=0; i<3; i++) {
				wr32(t1, i960.r[t2+i]);
				if(i960.stalled)
				{
					burst_stall_save(t1,t2,i,3,1);
					return;
				}
				if(is_burst(t1))
					t1 += 4;
			}
			break;
		}

		case 0xb0:{// ldq
			int i;
			i960.icount -= 7;
			t1 = get_ea(opcode);
			t2 = (opcode>>19)&0x1c;
			for(i=0; i<4; i++) {
				const uint32_t v = rd32(t1);
				if(i960.stalled)
				{
					burst_stall_save(t1,t2,i,4,0);
					return;
				}
				i960.r[t2+i] = v;
				if(is_burst(t1))
					t1 += 4;
			}
			break;
		}

		case 0xb2:{// stq
			int i;
			i960.icount -= 5;
			t1 = get_ea(opcode);
			t2 = (opcode>>19)&0x1c;
			for(i=0; i<4; i++) {
				wr32(t1, i960.r[t2+i]);
				if(i960.stalled)
				{
					burst_stall_save(t1,t2,i,4,1);
					return;
				}
				if(is_burst(t1))
					t1 += 4;
			}
			break;
		}

		case 0xc0: { // ldib
			i960.icount -= 4;
			int8_t v = rd8(get_ea(opcode));
			if(!i960.stalled)
				i960.r[(opcode>>19)&0x1f] = v;
			break;
		}

		case 0xc2: // stib
			i960.icount -= 2;
			wr8(get_ea(opcode), i960.r[(opcode>>19)&0x1f]);
			break;

		case 0xc8: { // ldis
			i960.icount -= 4;
			int16_t v = rd16(get_ea(opcode));
			if(!i960.stalled)
				i960.r[(opcode>>19)&0x1f] = v;
			break;
		}

		case 0xca: // stis
			i960.icount -= 2;
			wr16(get_ea(opcode), i960.r[(opcode>>19)&0x1f]);
			break;

		default:
			bad("I960: %x: Unhandled %02x\n", i960.PIP, opcode >> 24);
	}

}

void i960_set_line(int irqline, int state)
{
	if (i960.irq_line_state[irqline] == state)
		return;

	i960.irq_line_state[irqline] = state;

	int int_tab =  rd32(i960.PRCB+20);    // interrupt table
	const int cpu_pri = (i960.PC>>16)&0x1f;
	int vector =0;
	int priority;
	uint32_t pend, word, wordofs;

	// We support the 4 external IRQ lines in "normal" mode only.
	// The i960's interrupt support is a bit more complete than that,
	// but Namco and Sega both went for the cheapest solution.

	switch (irqline)
	{
		case 0:
			vector = i960.ICR & 0xff;
			break;

		case 1:
			vector = (i960.ICR>>8)&0xff;
			break;

		case 2:
			vector = (i960.ICR>>16)&0xff;
			break;

		case 3:
			vector = (i960.ICR>>24)&0xff;
			break;
	}

	if(!vector)
	{
		return;
	}


	priority = vector / 8;

	if(state) {
		// check if we can take this "right now"
		if (((cpu_pri < priority) || (priority == 31)) && (i960.immediate_irq == 0))
		{
			i960.immediate_irq = 1;
			i960.immediate_vector = vector;
			i960.immediate_pri = priority;
		}
		else
		{
			// store the interrupt in the "pending" table
			pend = rd32(int_tab);
			pend |= (1u << priority);
			wr32(int_tab, pend);

			// now bitfield-ize the vector
			word = ((vector / 32) * 4) + 4;
			wordofs = vector % 32;
			pend = rd32(int_tab + word);
			pend |= (1u << wordofs);
			wr32(int_tab + word, pend);
		}

		// and ack it to the core now that it's queued
	}
}

void i960_stall(void)
{
	i960.stalled = 1;
	i960.IP = i960.PIP;
}

void i960_end_slice(int left)
{
	if (i960.icount > left) {
		i960.given -= i960.icount - left;
		i960.icount = left;
	}
}

unsigned i960_jit_us, i960_jit_n;
#if defined(__arm__)
#include "i960_jit.h"
void i960_program_changed(void) { s_ij_dirty = 1; }
void i960_exit(void) { ij_exit(); }
#else
static inline int ij_run(void) { return 0; }
void i960_program_changed(void) { }
void i960_exit(void) { }
#endif

void i960_poke(uint32_t a, uint8_t v) { wr8(a, v); }

int i960_run(int cycles)
{
	i960.icount = i960.given = cycles;
	if (!i960.stall_state.burst_mode)
		check_immediate_irqs();
	while (i960.icount > 0) {
		if (!i960.stall_state.burst_mode && ij_run())
			continue;
		i960.PIP = i960.IP;
		const uint32_t opcode = fetch(i960.IP);
		i960.IP += 4;
		i960.stalled = 0;
		if (i960.stall_state.burst_mode)
			execute_burst_stall_op(opcode);
		else
			execute_op(opcode);
	}
	const int used = i960.given - i960.icount;
	i960.icount = i960.given = 0;
	return used;
}

void i960_reset(void)
{
	memset(&i960, 0, sizeof(i960));
	i960.SAT = rd32(0);
	i960.PRCB = rd32(4);
	i960.IP = rd32(12);
	i960.PC = 0x001f2002;
	i960.ICR = 0xff000000;
	i960.r[I960_FP] = rd32(i960.PRCB + 24);
	i960.r[I960_SP] = i960.r[I960_FP] + 64;
}
