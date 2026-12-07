/*  Idle rounds of a 68000 / 68EC020 skipped (m68k_idle.h). Written for ReBOX's Incredible Technologies 32-bit board.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "m68k_idle.h"
#include "m68k_bus.h"
#include "m68k/m68kcpu.h"   // (after the system headers: its uint / uint32 macros)

#define N_TPL 8
#define MAX_SAME 3           // rounds kept a pc
#define MAX_ENT 256          // words and device reads a round touches
#define HASH 1024
#define MAX_STEPS 4096       // instructions a round
#define MAX_CYC 32768        // cycles a round
#define MAX_CNT 4            // counters a round
#define ORBIT_WORDS 64       // (2048 bits: the pcs a round runs through, hashed)
#define PB M68K_PAGE_BITS
#define PM ((1u << PB) - 1)

enum { E_RAM, E_DEV };
typedef struct {
	uint32_t addr;           // E_RAM: the word's address; E_DEV: the access's
	uint16_t *p;             // E_RAM: the host word
	uint32_t start;          // E_RAM: its value before the round; E_DEV: the value read
	uint32_t pc;             // the first instruction touching it
	uint8_t kind, size, rd, wr, multi, cnt;
} ent_t;

typedef struct {
	uint32_t da[16], sp[7], vbr, sfc, dfc, cacr, caar, sr, int_level;
} regs_t;

// a counter: its word's entry (hi), a long's low word's (lo, else -1), its size, a byte's shift in its word, the
// step a round
typedef struct { int16_t hi, lo; uint8_t sz, sh; int32_t d; } cnt_t;

typedef struct {
	uint32_t pc;
	int valid, cyc, steps;
	regs_t r;
	int nent, ncnt;
	ent_t ent[MAX_ENT];
	cnt_t cnt[MAX_CNT];
	uint32_t orbit[ORBIT_WORDS];
	unsigned age;
} tpl_t;

struct m68k_idle {
	int (*pure)(uint32_t a, int size, int write);
	uint32_t clo[4], chi[4];
	int nconst;
	tpl_t t[N_TPL];
	unsigned clock;
	// the recording
	int rec, bad, int_taken, known, restarts;   // (known: a round's length from this pc before, 0 none)
	uint32_t exit_pc, exit_level;
	tpl_t cur;
	int16_t hash[HASH];
	uint32_t trace[MAX_STEPS];
	int np;
	uint16_t pg[M68K_PAGES];
	uint8_t *srd[M68K_PAGES], *swr[M68K_PAGES];
	m68k_bus_t *bus;
	uint8_t (*o_read8)(uint32_t a);
	uint16_t (*o_read16)(uint32_t a);
	uint32_t (*o_read32)(uint32_t a);
	void (*o_write8)(uint32_t a, uint8_t v);
	void (*o_write16)(uint32_t a, uint16_t v);
	void (*o_write32)(uint32_t a, uint32_t v);
	void (*o_hook)(int level);
	// the recordings at pcs no round starts from (wait, fails) and at those some do (hwait, hfails): slices left out
	unsigned wait, fails, hwait, hfails;
	long long skipped, ran;
	unsigned nrec, nfail;
	int v1;   // (RBX_IDLE_V1=1: the first policy, ADR-382: fails waited up to 2^10 * 16 slices, any round evicted)
};

static m68k_idle_t *s_act;   // (the recording the bus handlers log for)
static int s_dbg;            // (RBX_IDLE_DBG: testing)

static void regs_get(regs_t *r)
{
	memset(r, 0, sizeof(*r));
	for (int i = 0; i < 16; i++)
		r->da[i] = REG_DA[i];
	for (int i = 0; i < 7; i++)   // (but the active one's: a stale copy until the mode changes, written before read)
		r->sp[i] = REG_SP_BASE[i];
	r->sp[FLAG_S | ((FLAG_S >> 1) & FLAG_M)] = 0;
	r->vbr = REG_VBR;
	r->sfc = REG_SFC;
	r->dfc = REG_DFC;
	r->cacr = REG_CACR;
	r->caar = REG_CAAR;
	r->sr = m68ki_get_sr();
	r->int_level = CPU_INT_LEVEL;
}

static int run(int cycles, int done)
{
	rbx_m68k_next_base = done;   // (m68k_cycles_run counts the slice from its start, as one m68k_execute would)
	return m68k_execute(cycles);
}

static inline void orbit_set(tpl_t *t, uint32_t pc)
{
	const uint32_t h = (pc >> 1) & (ORBIT_WORDS * 32 - 1);
	t->orbit[h >> 5] |= 1u << (h & 31);
}
static inline int orbit_has(const tpl_t *t, uint32_t pc)
{
	const uint32_t h = (pc >> 1) & (ORBIT_WORDS * 32 - 1);
	return (t->orbit[h >> 5] >> (h & 31)) & 1;
}

// ---- the recorder: the bus handlers while a round is recorded ----
static ent_t *ent_get(m68k_idle_t *s, uint32_t a, int kind, int size, int *fresh)
{
	unsigned h = (((a >> 1) ^ (uint32_t)(kind << 23) ^ (uint32_t)size) * 2654435761u) >> (32 - 10);
	for (;;) {
		const int i = s->hash[h];
		if (i < 0)
			break;
		ent_t *e = &s->cur.ent[i];
		if (e->addr == a && e->kind == kind && e->size == size) {
			*fresh = 0;
			return e;
		}
		h = (h + 1) & (HASH - 1);
	}
	if (s->cur.nent == MAX_ENT) {
		s->bad = 1;
		return NULL;
	}
	const int i = s->cur.nent++;
	s->hash[h] = (int16_t)i;
	ent_t *e = &s->cur.ent[i];
	memset(e, 0, sizeof(*e));
	e->addr = a;
	e->kind = (uint8_t)kind;
	e->size = (uint8_t)size;
	e->pc = REG_PPC & 0xffffff;
	*fresh = 1;
	return e;
}

// a word of a RAM page (taken out of the page table) touched
static void ram_touch(m68k_idle_t *s, uint32_t a, uint8_t *pg, int wr)
{
	int fresh;
	ent_t *e = ent_get(s, a & ~1u, E_RAM, 2, &fresh);
	if (!e)
		return;
	if (fresh) {
		e->p = (uint16_t *)(pg + (a & PM & ~1u));
		e->start = *e->p;
	} else if (e->pc != (REG_PPC & 0xffffff))
		e->multi = 1;
	if (wr)
		e->wr = 1;
	else
		e->rd = 1;
}

// a device access: only the pure ones, the values read kept
static void dev_touch(m68k_idle_t *s, uint32_t a, int size, uint32_t v, int wr)
{
	if (!s->pure(a, size, wr)) {
		if (s_dbg && !s->bad)
			fprintf(stderr, "IDLEDEV %c %06x size %d at %06x\n", wr ? 'w' : 'r', a, size, REG_PPC);
		s->bad = 1;
		return;
	}
	if (wr)
		return;
	int fresh;
	ent_t *e = ent_get(s, a, E_DEV, size, &fresh);
	if (e && fresh)
		e->start = v;
	else if (e && e->start != v)
		s->bad = 1;
}

static uint8_t rec_read8(uint32_t a)
{
	m68k_idle_t *s = s_act;
	a &= 0xffffff;
	uint8_t *pg = s->srd[a >> PB];
	if (pg) {
		ram_touch(s, a, pg, 0);
		return pg[(a & PM) ^ M68K_BYTE_XOR];
	}
	const uint8_t v = s->o_read8(a);
	dev_touch(s, a, 1, v, 0);
	return v;
}
static uint16_t rec_read16(uint32_t a)
{
	m68k_idle_t *s = s_act;
	a &= 0xffffff;
	uint8_t *pg = s->srd[a >> PB];
	if (pg) {
		ram_touch(s, a, pg, 0);
		return *(const uint16_t *)(pg + (a & PM));
	}
	const uint16_t v = s->o_read16(a);
	dev_touch(s, a, 2, v, 0);
	return v;
}
static uint32_t rec_read32(uint32_t a)   // (as m68k_read_memory_32: an even address, both words on one page)
{
	m68k_idle_t *s = s_act;
	a &= 0xffffff;
	uint8_t *pg = s->srd[a >> PB];
	if (pg) {
		ram_touch(s, a, pg, 0);
		ram_touch(s, a + 2, pg, 0);
		return (uint32_t)*(const uint16_t *)(pg + (a & PM)) << 16 | *(const uint16_t *)(pg + ((a + 2) & PM));
	}
	if (s->o_read32) {
		const uint32_t v = s->o_read32(a);
		dev_touch(s, a, 4, v, 0);
		return v;
	}
	const uint32_t hi = rec_read16(a);
	return hi << 16 | rec_read16(a + 2);
}
static void rec_write8(uint32_t a, uint8_t v)
{
	m68k_idle_t *s = s_act;
	a &= 0xffffff;
	uint8_t *pg = s->swr[a >> PB];
	if (pg) {
		ram_touch(s, a, pg, 1);
		pg[(a & PM) ^ M68K_BYTE_XOR] = v;
		return;
	}
	dev_touch(s, a, 1, v, 1);
	s->o_write8(a, v);
}
static void rec_write16(uint32_t a, uint16_t v)
{
	m68k_idle_t *s = s_act;
	a &= 0xffffff;
	uint8_t *pg = s->swr[a >> PB];
	if (pg) {
		ram_touch(s, a, pg, 1);
		*(uint16_t *)(pg + (a & PM)) = v;
		return;
	}
	dev_touch(s, a, 2, v, 1);
	s->o_write16(a, v);
}
static void rec_write32(uint32_t a, uint32_t v)
{
	m68k_idle_t *s = s_act;
	a &= 0xffffff;
	uint8_t *pg = s->swr[a >> PB];
	if (pg) {
		ram_touch(s, a, pg, 1);
		ram_touch(s, a + 2, pg, 1);
		*(uint16_t *)(pg + (a & PM)) = (uint16_t)(v >> 16);
		*(uint16_t *)(pg + ((a + 2) & PM)) = (uint16_t)v;
		return;
	}
	if (s->o_write32) {
		dev_touch(s, a, 4, v, 1);
		s->o_write32(a, v);
		return;
	}
	rec_write16(a, (uint16_t)(v >> 16));
	rec_write16(a + 2, (uint16_t)v);
}
static void rec_int_hook(int level)
{
	s_act->int_taken = 1;
	if (s_act->o_hook)
		s_act->o_hook(level);
}

static int page_const(const m68k_idle_t *s, uint32_t p)
{
	const uint32_t lo = p << PB, hi = lo + PM;
	for (int i = 0; i < s->nconst; i++)
		if (lo >= s->clo[i] && hi <= s->chi[i])
			return 1;
	return 0;
}

// the pages to take out (RAM: written, or read and not constant); 0: a map the recorder cannot follow
static int rec_pages(m68k_idle_t *s)
{
	m68k_bus_t *b = m68k_bus_cur;
	for (int i = 0; i < b->nparts; i++)   // (partial ranges are reached past the handlers: only constant ones)
		if (b->part[i].wr || (b->part[i].rd && !(page_const(s, b->part[i].start >> PB) &&
		                                         page_const(s, b->part[i].end >> PB))))
			return 0;
	s->np = 0;
	for (uint32_t p = 0; p < M68K_PAGES; p++) {
		uint8_t *r = b->rd[p], *w = b->wr[p];
		if (!w && (!r || page_const(s, p)))
			continue;
		if (r && w && r != w)
			return 0;
		s->pg[s->np++] = (uint16_t)p;
	}
	s->bus = b;
	return 1;
}

static void rec_install(m68k_idle_t *s)
{
	m68k_bus_t *b = s->bus;
	for (int i = 0; i < s->np; i++) {
		const int p = s->pg[i];
		s->srd[p] = b->rd[p];
		s->swr[p] = b->wr[p];
		b->rd[p] = b->wr[p] = NULL;
	}
	s->o_read8 = b->read8;
	s->o_read16 = b->read16;
	s->o_read32 = b->read32;
	s->o_write8 = b->write8;
	s->o_write16 = b->write16;
	s->o_write32 = b->write32;
	b->read8 = rec_read8;
	b->read16 = rec_read16;
	b->read32 = rec_read32;
	b->write8 = rec_write8;
	b->write16 = rec_write16;
	b->write32 = rec_write32;
	s->o_hook = rbx_m68k_int_hook;
	rbx_m68k_int_hook = rec_int_hook;
	s_act = s;
}

static void rec_uninstall(m68k_idle_t *s)
{
	m68k_bus_t *b = s->bus;
	for (int i = 0; i < s->np; i++) {
		const int p = s->pg[i];
		b->rd[p] = s->srd[p];
		b->wr[p] = s->swr[p];
		s->srd[p] = s->swr[p] = NULL;
	}
	b->read8 = s->o_read8;
	b->read16 = s->o_read16;
	b->read32 = s->o_read32;
	b->write8 = s->o_write8;
	b->write16 = s->o_write16;
	b->write32 = s->o_write32;
	if (rbx_m68k_int_hook == rec_int_hook)
		rbx_m68k_int_hook = s->o_hook;
	else   // (a device set it again: an interrupt line moved, not an idle round)
		s->bad = 1;
	s_act = NULL;
}

// an instruction word as the CPU fetches it (recorder installed or not)
static uint32_t op_word(const m68k_idle_t *s, uint32_t a)
{
	a &= 0xffffff;
	if (m68k_bus_cur->op && a < m68k_bus_cur->op_size)
		return *(const uint16_t *)(m68k_bus_cur->op + a);
	const uint8_t *pg = s->srd[a >> PB] ? s->srd[a >> PB] : m68k_bus_cur->rd[a >> PB];
	return pg && !(a & 1) ? *(const uint16_t *)(pg + (a & PM)) : 0xffffffffu;
}

// an instruction that sets N, Z, V and C without looking at any flag: move (not movea), moveq, clr, tst
static int sets_flags(uint32_t op)
{
	if (op > 0xffff)
		return 0;
	if ((op >> 12) >= 1 && (op >> 12) <= 3)
		return ((op >> 6) & 7) != 1;
	if ((op & 0xf100) == 0x7000)
		return 1;
	if ((op & 0xff00) == 0x4200 && ((op >> 6) & 3) != 3)
		return 1;
	return (op & 0xff00) == 0x4a00 && ((op >> 6) & 3) != 3;
}

// the counter (addq / subq #k,<mem> of a word or long) whose words the entries i (and j, its low word) are
static int counter_ok(m68k_idle_t *s, int i, int j, int sz)
{
	const ent_t *e = &s->cur.ent[i];
	const uint32_t op = op_word(s, e->pc);
	const int mode = (op >> 3) & 7, reg = op & 7, osz = (op >> 6) & 3;
	if (op > 0xffff || (op & 0xf000) != 0x5000 || osz != (sz == 4 ? 2 : sz == 2 ? 1 : 0) ||
	    !(mode == 2 || mode == 5 || mode == 6 || (mode == 7 && reg <= 1)))
		return 0;
	if (!e->rd || !e->wr || e->multi || (j >= 0 && (!s->cur.ent[j].rd || !s->cur.ent[j].wr || s->cur.ent[j].multi)))
		return 0;
	const int k = ((op >> 9) & 7) ? (int)((op >> 9) & 7) : 8;
	int64_t v0 = j >= 0 ? (int64_t)((uint32_t)e->start << 16 | s->cur.ent[j].start) : (int64_t)e->start;
	int64_t v1 = j >= 0 ? (int64_t)((uint32_t)*e->p << 16 | *s->cur.ent[j].p) : (int64_t)*e->p;
	int sh = 0;
	if (sz == 1) {   // (a byte: the one that changed, the other one as it was)
		sh = ((v0 ^ v1) & 0xff00) ? 8 : 0;
		if (((v0 ^ v1) >> (8 - sh)) & 0xff)
			return 0;
		v0 = (v0 >> sh) & 0xff;
		v1 = (v1 >> sh) & 0xff;
	}
	const int64_t d = v1 - v0;
	if (d == 0 || ((op & 0x100) ? d > 0 : d < 0) || d % k || d > 0x7fffffff || d < -0x7fffffff)
		return 0;
	// each time it ran, the next instruction set the flags again (the counter's value seen nowhere)
	for (int n = 0; n < s->cur.steps; n++)
		if (s->trace[n] == e->pc && !sets_flags(op_word(s, n + 1 < s->cur.steps ? s->trace[n + 1] : REG_PC)))
			return 0;
	if (s->cur.ncnt == MAX_CNT)
		return 0;
	cnt_t *c = &s->cur.cnt[s->cur.ncnt++];
	c->hi = (int16_t)i;
	c->lo = (int16_t)j;
	c->sz = (uint8_t)sz;
	c->sh = (uint8_t)sh;
	c->d = (int32_t)d;
	s->cur.ent[i].cnt = 1;
	if (j >= 0)
		s->cur.ent[j].cnt = 1;
	return 1;
}

// back at the round's pc: the same registers and words (but for counters)
static int rec_closed(m68k_idle_t *s)
{
	regs_t r;
	regs_get(&r);
	if (memcmp(&r, &s->cur.r, sizeof(r)))
		return 0;
	tpl_t *t = &s->cur;
	for (int i = 0; i < t->nent; i++)
		t->ent[i].cnt = 0;
	t->ncnt = 0;
	for (int i = 0; i < t->nent; i++) {
		ent_t *e = &t->ent[i];
		if (e->kind != E_RAM || e->cnt || *e->p == e->start)
			continue;
		// a changed word: a counter's (a long's other word: the entry 2 bytes away touched by the same instruction)
		int hi = i, j = -1;
		const uint32_t op = op_word(s, e->pc);
		if (op <= 0xffff && ((op >> 6) & 3) == 2) {
			for (int n = 0; n < t->nent; n++)
				if (t->ent[n].kind == E_RAM && t->ent[n].pc == e->pc) {
					if (t->ent[n].addr == e->addr + 2)
						j = n;
					else if (t->ent[n].addr + 2 == e->addr)
						hi = n, j = i;
				}
			if (j < 0)
				return 0;
			if (t->ent[hi].cnt)
				continue;
		}
		if (!counter_ok(s, hi, j, j >= 0 ? 4 : op <= 0xffff && !((op >> 6) & 3) ? 1 : 2))
			return 0;
	}
	return 1;
}

static int rec_begin(m68k_idle_t *s, int known)
{
	tpl_t *t = &s->cur;
	if (CPU_INT_CYCLES || !rec_pages(s))
		return 0;
	t->pc = REG_PC & 0xffffff;
	t->valid = 0;
	t->cyc = t->steps = t->nent = t->ncnt = 0;
	regs_get(&t->r);
	memset(t->orbit, 0, sizeof(t->orbit));
	memset(s->hash, 0xff, sizeof(s->hash));
	s->bad = s->int_taken = s->restarts = 0;
	s->known = known;
	s->rec = 1;
	s->nrec++;
	return 1;
}

static void rec_fail(m68k_idle_t *s)
{
	if (s_dbg)
		fprintf(stderr, "IDLEFAIL head %06x known %d steps %d cyc %d bad %d int %d nent %d pc %06x lvl %x/%x\n", s->cur.pc, s->known,
		        s->cur.steps, s->cur.cyc, s->bad, s->int_taken, s->cur.nent, REG_PC, CPU_INT_LEVEL, s->cur.r.int_level);
	if (s_dbg && !s->bad) {
		regs_t r;
		regs_get(&r);
		for (int i = 0; i < (int)(sizeof(r) / 4); i++)
			if (((uint32_t *)&r)[i] != ((uint32_t *)&s->cur.r)[i])
				fprintf(stderr, "  reg %d %08x -> %08x\n", i, ((uint32_t *)&s->cur.r)[i], ((uint32_t *)&r)[i]);
		for (int i = 0; i < s->cur.nent; i++)
			if (s->cur.ent[i].kind == E_RAM)
				fprintf(stderr, "  ent %06x %04x -> %04x pc %06x rd %d wr %d multi %d\n", s->cur.ent[i].addr, s->cur.ent[i].start,
				        *s->cur.ent[i].p, s->cur.ent[i].pc, s->cur.ent[i].rd, s->cur.ent[i].wr, s->cur.ent[i].multi);
		for (int i = s->cur.steps > 80 ? s->cur.steps - 80 : 0; i < s->cur.steps; i++)
			fprintf(stderr, " %06x", s->trace[i]);
		fprintf(stderr, "\n");
	}
	s->rec = 0;
	s->nfail++;
	if (s->known) {   // (a known round's pc: tried again later)
		s->hfails = s->hfails < 6 ? s->hfails + 1 : 6;
		s->hwait = (1u << s->hfails) - 1;
	} else {
		// (capped at 2^6 * 16 slices, a few frames: a long wait after busy code missed the idle loop that came next,
		// gt3d's 72 frames of `tst.b $a08.w` in its course fly-over)
		const unsigned cap = s->v1 ? 10 : 6;
		s->fails = s->fails < cap ? s->fails + 1 : cap;
		s->wait = (16u << s->fails) - 1;
	}
}

// the recording run on within the slice: 1 a round closed (a template now), -1 failed, 0 the slice's end
static int rec_steps(m68k_idle_t *s, int budget, int *done)
{
	tpl_t *t = &s->cur;
	int r = 0;
	rec_install(s);
	while (*done < budget) {
		const uint32_t pc = REG_PC & 0xffffff;
		if (t->steps == MAX_STEPS || t->cyc > MAX_CYC || CPU_STOPPED) {
			r = -1;
			break;
		}
		s->trace[t->steps++] = pc;
		orbit_set(t, pc);
		const int c = run(1, *done);
		*done += c;
		t->cyc += c;
		if (s->bad || s->int_taken || CPU_INT_LEVEL != t->r.int_level) {
			r = -1;
			break;
		}
		if ((REG_PC & 0xffffff) == t->pc) {
			if (rec_closed(s)) {
				r = 1;
				break;
			}
			// longer than its round (the known one, or a long one): it began in a state that does not come back (the
			// first round after an interrupt): from here again
			if (t->steps >= (s->known ? s->known : MAX_STEPS / 4)) {
				if (s->restarts++ == 2) {
					r = -1;
					break;
				}
				t->cyc = t->steps = t->nent = 0;
				regs_get(&t->r);
				memset(t->orbit, 0, sizeof(t->orbit));
				memset(s->hash, 0xff, sizeof(s->hash));
			}
		}
	}
	rec_uninstall(s);
	if (r == 0 && s->bad)
		r = -1;
	if (r < 0)
		rec_fail(s);
	else if (r > 0) {
		s->rec = 0;
		if (s->known)
			s->hfails = s->hwait = 0;
		else
			s->fails = s->wait = 0;
		int slot = 0;   // (a free one, else the one used longest ago)
		for (int i = 1; i < N_TPL; i++)
			if (s->t[slot].valid && (!s->t[i].valid || s->t[i].age < s->t[slot].age))
				slot = i;
		if (!s->v1) {   // (at most MAX_SAME rounds a pc, the oldest of them replaced: one loop whose registers change
			            // each time, gt3d's scheduler, would push every other pc's round out)
			int same = 0, old = -1;
			for (int i = 0; i < N_TPL; i++)
				if (s->t[i].valid && s->t[i].pc == t->pc) {
					same++;
					if (old < 0 || s->t[i].age < s->t[old].age)
						old = i;
				}
			if (same >= MAX_SAME)
				slot = old;
		}
		if (s_dbg)
			fprintf(stderr, "IDLEOK head %06x known %d slot %d steps %d cyc %d nent %d ncnt %d\n", t->pc, s->known, slot,
			        t->steps, t->cyc, t->nent, t->ncnt);
		s->t[slot] = *t;
		s->t[slot].valid = 1;
		s->t[slot].age = ++s->clock;
	} else {
		s->exit_pc = REG_PC & 0xffffff;
		s->exit_level = CPU_INT_LEVEL;
	}
	return r;
}

static int tpl_match(const tpl_t *t)
{
	if (CPU_STOPPED)
		return 0;
	regs_t r;
	regs_get(&r);
	if (memcmp(&r, &t->r, sizeof(r))) {
		if (s_dbg > 1)
			for (int i = 0; i < (int)(sizeof(r) / 4); i++)
				if (((uint32_t *)&r)[i] != ((uint32_t *)&t->r)[i])
					fprintf(stderr, "IDLEMISS reg %d %08x -> %08x\n", i, ((uint32_t *)&t->r)[i], ((uint32_t *)&r)[i]);
		return 0;
	}
	for (int i = 0; i < t->nent; i++) {
		const ent_t *e = &t->ent[i];
		if (e->cnt)
			continue;
		if (e->kind == E_RAM) {
			if (*e->p != e->start) {
				if (s_dbg > 1)
					fprintf(stderr, "IDLEMISS ram %06x %04x -> %04x\n", e->addr, e->start, *e->p);
				return 0;
			}
		} else {
			const uint32_t v = e->size == 1 ? m68k_bus_cur->read8(e->addr) : e->size == 2 ? m68k_bus_cur->read16(e->addr) :
			                   m68k_bus_cur->read32 ? m68k_bus_cur->read32(e->addr) : 0xffffffffu;
			if (v != e->start)
				return 0;
		}
	}
	return 1;
}

static inline uint32_t cnt_get(const tpl_t *t, const cnt_t *c)
{
	const uint32_t hi = *t->ent[c->hi].p;
	return c->lo >= 0 ? hi << 16 | *t->ent[c->lo].p : c->sz == 1 ? (hi >> c->sh) & 0xff : hi;
}

// whole rounds skipped (counters advanced) and the rest run, up to ext; 0: no room for a round
static int tpl_skip(m68k_idle_t *s, tpl_t *t, int done, int lim)
{
	int64_t k = (int64_t)(lim - done - (int)CPU_INT_CYCLES - 1) / t->cyc;
	for (int i = 0; i < t->ncnt && k > 0; i++) {
		const cnt_t *c = &t->cnt[i];
		const uint32_t v = cnt_get(t, c);
		const int64_t m = c->sz == 1 ? 0xff : c->sz == 2 ? 0xffff : 0xffffffffll;
		const int64_t room = c->d > 0 ? (m - (int64_t)v) / c->d : (int64_t)v / -c->d;
		if (room < k)
			k = room;
	}
	if (s_dbg > 2)
		fprintf(stderr, "IDLESKIP %06x k %lld done %d lim %d cyc %d\n", t->pc, (long long)k, done, lim, t->cyc);
	if (k <= 0)
		return 0;
	for (int i = 0; i < t->ncnt; i++) {
		const cnt_t *c = &t->cnt[i];
		const uint32_t v = (uint32_t)((int64_t)cnt_get(t, c) + (int64_t)c->d * k);
		uint16_t *p = t->ent[c->hi].p;
		if (c->lo >= 0) {
			*p = (uint16_t)(v >> 16);
			*t->ent[c->lo].p = (uint16_t)v;
		} else if (c->sz == 1)
			*p = (uint16_t)((*p & ~(0xffu << c->sh)) | (v & 0xff) << c->sh);
		else
			*p = (uint16_t)v;
	}
	t->age = ++s->clock;
	s->skipped += k * t->cyc;
	done += (int)(k * t->cyc);
	return done + run(lim - done, done);
}

m68k_idle_t *m68k_idle_new(int (*pure)(uint32_t a, int size, int write))
{
	m68k_idle_t *s = (m68k_idle_t *)calloc(1, sizeof(*s));
	if (s) {
		s->pure = pure;
		s->v1 = getenv("RBX_IDLE_V1") != NULL;
	}
	s_dbg = getenv("RBX_IDLE_DBG") ? atoi(getenv("RBX_IDLE_DBG")) : 0;
	return s;
}

void m68k_idle_free(m68k_idle_t *s)
{
	free(s);
}

void m68k_idle_const(m68k_idle_t *s, uint32_t lo, uint32_t hi)
{
	if (s && s->nconst < 4) {
		s->clo[s->nconst] = lo;
		s->chi[s->nconst++] = hi;
	}
}

void m68k_idle_clear(m68k_idle_t *s)
{
	if (!s)
		return;
	for (int i = 0; i < N_TPL; i++)
		s->t[i].valid = 0;
	s->rec = 0;
	s->wait = s->fails = s->hwait = s->hfails = 0;
}

void m68k_idle_stats(const m68k_idle_t *s, long long *skipped, long long *ran, unsigned *nrec, unsigned *nfail)
{
	*skipped = s ? s->skipped : 0;
	*ran = s ? s->ran : 0;
	*nrec = s ? s->nrec : 0;
	*nfail = s ? s->nfail : 0;
}

int m68k_idle_execute(m68k_idle_t *s, int budget, int (*ext)(void))
{
	int done = 0, aligned = 0;
	if (s->rec && ((REG_PC & 0xffffff) != s->exit_pc || CPU_INT_LEVEL != s->exit_level || CPU_INT_CYCLES))
		s->rec = 0;   // (an interrupt between the slices: the recording's start is gone)
	while (done < budget && !CPU_STOPPED) {
		if (s->rec) {
			const int r = rec_steps(s, budget, &done);
			if (r > 0)
				continue;   // (back at the round's pc: skipped from there)
			break;
		}
		const uint32_t pc = REG_PC & 0xffffff;
		tpl_t *t = NULL;
		int known = 0;
		for (int i = 0; i < N_TPL && !t; i++)
			if (s->t[i].valid && s->t[i].pc == pc) {
				known = s->t[i].steps;
				if (tpl_match(&s->t[i]))
					t = &s->t[i];
			}
		if (t) {
			int lim = ext();
			if (lim < budget)
				lim = budget;
			const int d = tpl_skip(s, t, done, lim);
			if (d) {
				s->ran += d;
				return d;
			}
			break;
		}
		if (known) {   // (a round's pc, its registers or words changed: recorded again, now or after a wait)
			if (s->hwait) {
				s->hwait--;
				break;
			}
			if (!rec_begin(s, known))
				break;
			continue;
		}
		if (!aligned) {   // (in a known round: run to its pc)
			for (int i = 0; i < N_TPL && !t; i++)
				if (s->t[i].valid && orbit_has(&s->t[i], pc))
					t = &s->t[i];
			if (t) {
				aligned = 1;
				for (int n = 0; n <= t->steps && done < budget && (REG_PC & 0xffffff) != t->pc && !CPU_STOPPED; n++)
					done += run(1, done);
				continue;
			}
		}
		if (s->wait) {
			s->wait--;
			break;
		}
		if (!rec_begin(s, 0))
			break;
	}
	if (done < budget)
		done += run(budget - done, done);
	s->ran += done;
	return done;
}
