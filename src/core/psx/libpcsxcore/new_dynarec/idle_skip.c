/* ReBOX: exact skipping of polling loops in the PS1 recompiler. This file is part of ReBOX. GPL-2.0-or-later. */
//
// A polling loop is a short backward branch over code that reads one memory word and computes the branch condition
// from it and from registers the loop never writes (no stores, no other branches). Each pass is then a pure function
// of the read value. The recompiler sends the loop's back-edge cycle check to ndrc_idle_skip (through cc_idle) on
// every pass. If the next passes would read the same value (RAM, scratchpad, or the GPU status whose timing bits
// follow from the cycle count) and none of their cycle checks would reach the next event, the cycle count moves to
// the last such check. Nothing else changes: the skipped passes write only registers that the next pass writes again
// before reading them.

#include <stdlib.h>
#include <string.h>
#include "emu_if.h"
#include "../r3000a.h"
#include "../psxmem.h"
#include "../psxcounters.h"
#include "../gpu.h"

extern int last_count;

int ndrc_idle_on = -1; // -1: not read yet (RBX_S12_NOIDLESKIP=1 turns it off)
unsigned int ndrc_idle_stat[3]; // calls, skips, passes skipped

int ndrc_idle_enabled(void)
{
	if (ndrc_idle_on < 0) {
		const char *e = getenv("RBX_S12_NOIDLESKIP");
		ndrc_idle_on = !(e && atoi(e) != 0);
	}
	return ndrc_idle_on;
}

static u32 src_regs(u32 op)
{
	u32 o = op >> 26, rs = (op >> 21) & 31, rt = (op >> 16) & 31, f = op & 63;
	if (o == 0) {
		if (f == 0 || f == 2 || f == 3)
			return 1u << rt;
		return (1u << rs) | (1u << rt);
	}
	if (o == 0xf)
		return 0;
	if (o == 4 || o == 5)
		return (1u << rs) | (1u << rt);
	return 1u << rs;
}

// c[0..n-1]: the loop from its head to the branch, c[n] the delay slot. Returns the index of the load, or -1.
int ndrc_idle_shape(const u32 *c, int n)
{
	u32 written = 0, carried = 0;
	int ld = -1, k;
	if (n < 2 || n > 16 || c[n] != 0)
		return -1;
	for (k = 0; k < n; k++) {
		u32 op = c[k], o = op >> 26, rt = (op >> 16) & 31, f = op & 63, dst = 0;
		if (k == n - 1) {
			if (!(o == 4 || o == 5 || ((o == 6 || o == 7) && rt == 0) || (o == 1 && rt <= 1)))
				return -1;
			if ((s16)(op & 0xffff) != -n) // back to the head
				return -1;
		}
		else if (o == 0) {
			if (!(f == 0 || f == 2 || f == 3 || f == 4 || f == 6 || f == 7 || f == 0x21 ||
			      (f >= 0x23 && f <= 0x27) || f == 0x2a || f == 0x2b))
				return -1;
			dst = 1u << ((op >> 11) & 31);
		}
		else if (o >= 9 && o <= 0xf)
			dst = 1u << rt;
		else if (o == 0x20 || o == 0x21 || o == 0x23 || o == 0x24 || o == 0x25) {
			if (ld >= 0 || rt == 0)
				return -1;
			ld = k;
			dst = 1u << rt;
		}
		else
			return -1;
		carried |= src_regs(op) & ~written & ~1u;
		written |= dst & ~1u;
	}
	if (ld < 0 || (carried & written))
		return -1;
	// (load delay: the next instruction must not read the loaded register)
	if (src_regs(c[ld + 1]) & (1u << ((c[ld] >> 16) & 31)))
		return -1;
	return ld;
}

// runs the loop body once with the loaded value v; returns 1 if the branch goes back
static int run_pass(const u32 *c, int n, int ld, const u32 *gpr, u32 v, u32 *addr)
{
	u32 r[32];
	int k;
	memcpy(r, gpr, sizeof(r));
	r[0] = 0;
	for (k = 0; k < n - 1; k++) {
		u32 op = c[k], o = op >> 26, rs = (op >> 21) & 31, rt = (op >> 16) & 31, rd = (op >> 11) & 31;
		u32 sa = (op >> 6) & 31, f = op & 63, imm = (u32)(s32)(s16)(op & 0xffff), x = 0, d = rt;
		if (k == ld) {
			if (addr)
				*addr = r[rs] + imm;
			switch (o) {
			case 0x20: x = (u32)(s32)(s8)v; break;
			case 0x21: x = (u32)(s32)(s16)v; break;
			case 0x24: x = v & 0xff; break;
			case 0x25: x = v & 0xffff; break;
			default:   x = v; break;
			}
		}
		else if (o == 0) {
			d = rd;
			switch (f) {
			case 0x00: x = r[rt] << sa; break;
			case 0x02: x = r[rt] >> sa; break;
			case 0x03: x = (u32)((s32)r[rt] >> sa); break;
			case 0x04: x = r[rt] << (r[rs] & 31); break;
			case 0x06: x = r[rt] >> (r[rs] & 31); break;
			case 0x07: x = (u32)((s32)r[rt] >> (r[rs] & 31)); break;
			case 0x21: x = r[rs] + r[rt]; break;
			case 0x23: x = r[rs] - r[rt]; break;
			case 0x24: x = r[rs] & r[rt]; break;
			case 0x25: x = r[rs] | r[rt]; break;
			case 0x26: x = r[rs] ^ r[rt]; break;
			case 0x27: x = ~(r[rs] | r[rt]); break;
			case 0x2a: x = (s32)r[rs] < (s32)r[rt]; break;
			case 0x2b: x = r[rs] < r[rt]; break;
			}
		}
		else {
			switch (o) {
			case 0x09: x = r[rs] + imm; break;
			case 0x0a: x = (s32)r[rs] < (s32)imm; break;
			case 0x0b: x = r[rs] < imm; break;
			case 0x0c: x = r[rs] & (op & 0xffff); break;
			case 0x0d: x = r[rs] | (op & 0xffff); break;
			case 0x0e: x = r[rs] ^ (op & 0xffff); break;
			case 0x0f: x = op << 16; break;
			}
		}
		r[d] = x;
		r[0] = 0;
	}
	{
		u32 op = c[n - 1], o = op >> 26, a = r[(op >> 21) & 31], b = r[(op >> 16) & 31];
		switch (o) {
		case 4: return a == b;
		case 5: return a != b;
		case 6: return (s32)a <= 0;
		case 7: return (s32)a > 0;
		default: return ((op >> 16) & 1) ? (s32)a >= 0 : (s32)a < 0;
		}
	}
}

// the value a load of type o at addr returns at cycle cyc, and how many cycles it stays so (0x7fffffff: until an
// event). Returns 0 if unknown.
static int peek(u32 o, u32 addr, u32 cyc, u32 *val, u32 *stay)
{
	u32 p = addr & 0x1fffffff;
	const u8 *m;
	if ((o == 0x23 && (addr & 3)) || ((o == 0x21 || o == 0x25) && (addr & 1)))
		return 0;
	*stay = 0x7fffffff;
	if (p < 0x00800000)
		m = (const u8 *)psxRegs.ptrs.psxM + (p & PSX_RAM_MASK);
	else if (p >= 0x1f800000 && p < 0x1f800400)
		m = (const u8 *)psxRegs.ptrs.psxH + (p & 0x3ff);
	else if (p == 0x1f801814 && o == 0x23) {
		// as psxHwReadGpuSR (its plugin sync already done)
		u32 v = SWAP32(HW_GPU_STATUS);
		s32 busy = (s32)(psxRegs.gpuIdleAfter - cyc);
		if (busy < 0)
			v |= PSXGPU_nBUSY;
		else
			*stay = (u32)busy + 1;
		if (hSyncCount < 240 && (v & PSXGPU_ILACE_BITS) != PSXGPU_ILACE_BITS) {
			u32 t = ((cyc | 0x7ff) + 1) - cyc;
			v |= PSXGPU_LCF & (cyc << 20);
			if (t < *stay)
				*stay = t;
		}
		*val = v;
		return 1;
	}
	else
		return 0;
	switch (o) {
	case 0x20: case 0x24: *val = m[0]; break;
	case 0x21: case 0x25: *val = m[0] | (m[1] << 8); break;
	default:   *val = m[0] | (m[1] << 8) | (m[2] << 16) | ((u32)m[3] << 24); break;
	}
	return 1;
}

// ---- the PsyQ VSync wait, in two blocks:
//   A (head): lw c, d(sp); nop; addiu c, c, -1; sw c, d(sp); lw c, d(sp); nop; bne c, v, B; nop     (v holds -1)
//   B:        lui x, hi; lw x, lo(x); nop; slt x, x, y; bne x, $0, A; nop
// Each pass counts the timeout down by one and reads the VSync count, which only an event changes. When it goes back
// to A with no event due, the next passes are the same until the count reaches 0 or an event comes: the count moves
// down and the cycles on by whole passes. A pass's cycles (both blocks' checks) are those measured between two
// back-edges one pass apart with no event and no recompiler entry between.

// B's shape (c[0..5]); 1 if so (RBX_S12_NOVWAIT=1: never)
int ndrc_vwait_shape(const u32 *c)
{
	static int off = -1;
	if (off < 0) {
		const char *e = getenv("RBX_S12_NOVWAIT");
		off = e && atoi(e) != 0;
	}
	if (off)
		return 0;
	const u32 x = (c[0] >> 16) & 31, y = (c[3] >> 16) & 31;
	return (c[0] >> 26) == 0x0f && x != 0 && x != 29 && (c[1] >> 26) == 0x23 && ((c[1] >> 21) & 31) == x &&
	       ((c[1] >> 16) & 31) == x && c[2] == 0 && (c[3] >> 26) == 0 && (c[3] & 63) == 0x2a &&
	       ((c[3] >> 11) & 31) == x && ((c[3] >> 21) & 31) == x && y != x && (c[4] >> 26) == 5 &&
	       ((c[4] >> 21) & 31) == x && ((c[4] >> 16) & 31) == 0 && c[5] == 0;
}

static const u8 *ram_at(u32 a)
{
	const u32 p = a & 0x1fffffff;
	if ((a & 3) || p >= 0x00800000)
		return NULL;
	return (const u8 *)psxRegs.ptrs.psxM + (p & PSX_RAM_MASK);
}

static u32 vw_head, vw_sp, vw_cyc, vw_epoch;
static s32 vw_cnt;
static int vw_seen;

static void vwait_skip(u32 head)
{
	extern unsigned int ndrc_idle_epoch;
	const u32 x = psxRegs.cycle, *a, *b;
	u32 bstart, c, v, d, slot, g, sp, C = 0, k;
	s32 cnt;
	ndrc_idle_stat[0]++;
	if (psxRegs.pc != head || !(a = (const u32 *)ram_at(head)))
		goto forget;
	c = (a[0] >> 16) & 31;
	v = (a[6] >> 16) & 31;
	d = a[0] & 0xffff;
	if ((a[0] >> 26) != 0x23 || ((a[0] >> 21) & 31) != 29 || c == 0 || c == 29 || a[1] != 0 ||
	    a[2] != ((0x09u << 26) | (c << 21) | (c << 16) | 0xffff) || a[3] != ((0x2bu << 26) | (29u << 21) | (c << 16) | d) ||
	    a[4] != a[0] || a[5] != 0 || (a[6] >> 26) != 5 || ((a[6] >> 21) & 31) != c || v == c || v == 0 || a[7] != 0)
		goto forget;
	bstart = head + 28 + (u32)((s32)(s16)(a[6] & 0xffff) << 2);
	if (!(b = (const u32 *)ram_at(bstart)) || bstart <= head + 28 || !ndrc_vwait_shape(b) ||
	    bstart + 20 + (u32)((s32)(s16)(b[4] & 0xffff) << 2) != head)
		goto forget;
	{
		const u32 xr = (b[0] >> 16) & 31, y = (b[3] >> 16) & 31;
		if (v == xr || y == c || psxRegs.GPR.r[v] != 0xffffffffu)
			goto forget;
	}
	sp = psxRegs.GPR.r[29];
	slot = sp + (u32)(s32)(s16)d;
	g = (b[0] << 16) + (u32)(s32)(s16)(b[1] & 0xffff);
	if (!ram_at(slot) || !ram_at(g) || ram_at(slot) == ram_at(g))
		goto forget;
	memcpy(&cnt, ram_at(slot), 4);
	if (vw_seen && vw_head == head && vw_sp == sp && vw_epoch == ndrc_idle_epoch && vw_cnt >= 1 && cnt == vw_cnt - 1)
		C = x - vw_cyc;
	vw_seen = 1;
	vw_head = head;
	vw_sp = sp;
	vw_epoch = ndrc_idle_epoch;
	vw_cnt = cnt;
	vw_cyc = x;
	if (C == 0 || C > 4096 || cnt < 1 || (s32)(last_count - x) <= (s32)C)
		return;
	k = (u32)(last_count - x - 1) / C; // passes whose checks stay before the event
	if (k > (u32)cnt)
		k = (u32)cnt;                   // (and whose counts stay above the timeout)
	if (!k)
		return;
	cnt -= (s32)k;
	memcpy((u8 *)ram_at(slot), &cnt, 4);
	psxRegs.cycle = x + k * C;
	vw_cnt = cnt;
	vw_cyc = psxRegs.cycle;
	ndrc_idle_stat[1]++;
	ndrc_idle_stat[2] += k;
	return;
forget:
	vw_seen = 0;
}

// from cc_idle: the back-edge check of a polling loop found no event due. info: cycles a pass (bits 0-7), cycles from
// the head to the load (8-15), instructions from the head to the branch (16-23); bit 30: the two-block VSync wait
void ndrc_idle_skip(u32 info, u32 head)
{
	const u32 C = info & 0xff, dread = (info >> 8) & 0xff;
	const int n = (info >> 16) & 0xff;
	const u32 x = psxRegs.cycle;
	u32 code[17], addr = 0, v, stay, j, jmax, skip = 0, p = head & 0x1fffffff;
	int ld;
	if (info & (1u << 30)) {
		vwait_skip(head);
		return;
	}
	ndrc_idle_stat[0]++;
	if (psxRegs.pc != head || C == 0 || (s32)(last_count - x) <= (s32)C)
		return;
	if ((head & 3) || p >= 0x00800000 || n < 2 || n > 16)
		return;
	jmax = (u32)(last_count - x - 1) / C; // passes whose check stays before the event
	memcpy(code, (const u8 *)psxRegs.ptrs.psxM + (p & PSX_RAM_MASK), (n + 1) * 4);
	ld = ndrc_idle_shape(code, n);
	if (ld < 0)
		return;
	run_pass(code, n, ld, psxRegs.GPR.r, 0, &addr); // (the address: invariant registers only)
	if ((addr & 0x1fffffff) == 0x1f801814 && (code[ld] >> 26) == 0x23)
		gpuSyncPluginSR(); // (what the read of pass 1 does first)
	for (j = 1; j <= jmax; ) {
		const u32 r = x + (j - 1) * C + dread; // the read of pass j
		u32 jn;
		if (!peek(code[ld] >> 26, addr, r, &v, &stay))
			break;
		if (!run_pass(code, n, ld, psxRegs.GPR.r, v, NULL))
			break;
		jn = (stay >= 0x7fffffff) ? jmax + 1 : j + (stay + C - 1) / C;
		if (jn > jmax + 1)
			jn = jmax + 1;
		skip = jn - 1;
		j = jn;
	}
	if (skip) {
		psxRegs.cycle = x + skip * C;
		ndrc_idle_stat[1]++;
		ndrc_idle_stat[2] += skip;
	}
}
