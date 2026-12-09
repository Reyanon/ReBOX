/*  ARM9 MMU (ARM920T style: CP15 translation table walk, sections, coarse / fine tables with large / small / tiny
    pages, domains, access permissions, data and prefetch aborts), ported to C from MAME 0.289
    src/devices/cpu/arm7/arm7.cpp (translate_vaddr_to_paddr, page_table_translate, page_table_finish_translation,
    get_fault_from_permissions, the CP15 control / TLB / PID writes) and arm7core.h (the COPRO_* constants);
    BSD-3-Clause, copyright-holders: Steve Ellenoff, R. Belmont, Ryan Holtz. Included by arm7.c.
    Only for the CPUs with arm9 set; the others never reach this code (their CP15 writes are stored as before).
    ReBOX: the core's 1 KB page tables (l1 / l2) hold the virtual pages while translation is on: a page is filled by
    the first access that misses it, when its translation lands in a page of the bus map (arm7_map, kept in mmu->phys)
    and its permission lets the current mode read (r) or write (w) it; I/O pages are walked at every access, as MAME's
    TLB-less path would give the same result. The pages are thrown away (mmu_flush) on every write of the control,
    translation table base, domain access control or PID register and every TLB operation (MAME flushes its TLB on
    the TLB operations only and checks the domains at each access: the same results unless a game changes a
    descriptor without a TLB operation), on a switch between user and privileged modes when a filled page's
    permission depends on the mode, and when the table pool is full. MAME's TLB entries themselves are not kept (the
    walk is redone at each miss); the fault address of a word / halfword access is the aligned address (the core's
    callbacks see aligned addresses). With the CPU's jit set, the translated code (arm7_jit.inc) runs here too: a bus
    page a block comes from is marked (code[]) and loses its virtual write pages, a write that changes one of its values
    (or arm7_code_written) throws all the blocks away; a page thrown away MMU_CODE_INVAL_MAX times is left to the
    interpreter. Every flush of the virtual pages throws the blocks away too.
    This file is part of ReBOX. GPL-2.0-or-later.
*/

#define TLB_ABORT_D 1u
#define TLB_ABORT_P 2u
#define TLB_READ 4u
#define TLB_WRITE 8u
#define MMU_TC_N 64

enum { TLBT_SECTION = 0, TLBT_LARGE = 1, TLBT_SMALL = 2, TLBT_TINY = 3 };

struct arm7_mmu_s {
	// the bus map (arm7_map) while translation is on
	uint8_t l1[ARM7_L1_SIZE];
	int l2_used;
	arm7_l2_t l2[ARM7_L2_POOL];
	// the bus callbacks (the core's callbacks are the MMU's while translation is on)
	uint32_t (*read32)(void *user, uint32_t addr);
	uint16_t (*read16)(void *user, uint32_t addr);
	uint8_t (*read8)(void *user, uint32_t addr);
	void (*write32)(void *user, uint32_t addr, uint32_t data);
	void (*write16)(void *user, uint32_t addr, uint16_t data);
	void (*write8)(void *user, uint32_t addr, uint8_t data);
	int modedep;   // a filled page's permission differs between user and privileged modes
	// the translated code (arm7_jit.inc) while translation is on: a writable bus page some block was made from
	// (code), kept without a virtual write page so every write to it reaches mmu_wr* and throws the blocks away; the
	// pages whose code was thrown away that often (inval) are left to the interpreter
	int code_any;
	uint8_t code[ARM7_L2_POOL][ARM7_L2_SIZE];
	uint8_t inval[ARM7_L2_POOL][ARM7_L2_SIZE];
	// (ReBOX) the walks that succeeded, by 1 KB page, mode class and direction: an access the soft TLB cannot hold
	// (I/O, the bus callbacks) walks the tables once; dropped with the virtual pages (mmu_flush), as they are
	struct { uint32_t tag, pa; int fill; } tc[MMU_TC_N];
};
#define MMU_CODE_INVAL_MAX 8

static arm7_t *s_mmu_cpu;   // (the CPU translating now; one at a time)

static uint8_t *phys_page(const struct arm7_mmu_s *m, uint32_t pa, int w)
{
	const uint32_t t = m->l1[pa >> ARM7_L1_SHIFT];
	if (!t)
		return NULL;
	const uint32_t pg = (pa >> ARM7_PAGE_SHIFT) & (ARM7_L2_SIZE - 1);
	return w ? m->l2[t - 1].w[pg] : m->l2[t - 1].r[pg];
}

static uint32_t phys_rd32(arm7_t *c, uint32_t pa)
{
	const uint8_t *p = phys_page(c->mmu, pa, 0);
	if (p) {
		uint32_t v;
		memcpy(&v, p + POFS(pa & ~3u), 4);
		return v;
	}
	return c->mmu->read32(c->user, pa & ~3u);
}

// the translated code thrown away (its virtual pages may change, or a page it came from was written)
static void mmu_code_drop(arm7_t *c)
{
	arm7_count[A7C_DROP]++;
	if (c->mmu->code_any) {
		memset(c->mmu->code, 0, sizeof(c->mmu->code));
		c->mmu->code_any = 0;
	}
	arm7_jit_reset();
}

// the code flag of a bus page (NULL: not a mapped page)
static inline uint8_t *code_flag(struct arm7_mmu_s *m, uint32_t pa, uint8_t **inval)
{
	const uint32_t t = m->l1[pa >> ARM7_L1_SHIFT];
	if (!t)
		return NULL;
	const uint32_t pg = (pa >> ARM7_PAGE_SHIFT) & (ARM7_L2_SIZE - 1);
	if (inval)
		*inval = &m->inval[t - 1][pg];
	return &m->code[t - 1][pg];
}

// a write of n bytes at pa (value v) about to be done: the code thrown away when the page holds some and the value changes
static inline void mmu_code_write(arm7_t *c, uint32_t pa, const uint8_t *p, uint32_t v, int n)
{
	if (LIKELY(!c->mmu->code_any))
		return;
	uint8_t *inval;
	const uint8_t *f = code_flag(c->mmu, pa, &inval);
	if (!f || !*f)
		return;
	uint32_t old = 0;
	memcpy(&old, p + POFS(pa), (size_t)n);
	if (n < 4)
		v &= (1u << (n * 8)) - 1;
	if (old == v)
		return;
	if (*inval < 255)
		(*inval)++;
	mmu_code_drop(c);
}

static void mmu_flush(arm7_t *c)
{
	if (c->jit)
		mmu_code_drop(c);
	memset(c->l1, 0, sizeof(c->l1));
	c->l2_used = 0;
	c->mmu_gen++;
	c->mmu->modedep = 0;
	for (int k = 0; k < MMU_TC_N; k++)
		c->mmu->tc[k].tag = 0xffffffffu;
	for (int k = 0; k < ARM7_TLB_N; k++)   // (the translated code's page cache)
		c->tlb[k].r.tag = c->tlb[k].w.tag = 0xffffffffu;
}

// MAME get_fault_from_permissions for the given mode class (user = USR mode): 0 or the fault status
static uint32_t perm_fault(const arm7_t *c, uint32_t access, uint32_t domain, uint32_t type, uint32_t flags, int user)
{
	switch ((c->cp15_dac >> (domain * 2)) & 3) {
	case 0:   // no access
		return (domain << 4) | (type == TLBT_SECTION ? 9u : 11u);
	case 1: {   // client
		const uint32_t perm = (domain << 4) | (type == TLBT_SECTION ? 13u : 15u);
		switch (access) {
		case 0:
			switch ((c->cp15_control >> 8) & 3) {   // System / ROM bits
			case 0: return perm;
			case 1: return (user || (flags & TLB_WRITE)) ? perm : 0;
			case 2: return (flags & TLB_WRITE) ? perm : 0;
			default: return 0;
			}
		case 1: return user ? perm : 0;
		case 2: return (!user || (flags & TLB_READ)) ? 0 : perm;
		default: return 0;
		}
	}
	default:   // reserved, manager
		return 0;
	}
}

// MAME translate_vaddr_to_paddr (through the page tables): 1 = *pa set. A data access's failure (TLB_ABORT_D) sets
// the fault status, the fault address and the data abort as MAME does; a fetch's failure (TLB_ABORT_P) only returns 0.
// *fill: the page's translation may be kept for this access kind's direction(s): bit 0 reads, bit 1 writes
static int mmu_translate(arm7_t *c, uint32_t va, uint32_t flags, uint32_t *pa, int *fill)
{
	const uint32_t tag = (va & ~0x3ffu) | (flags & (TLB_READ | TLB_WRITE)) | ((c->cpsr & MODE_FLAG) == ARM7_MODE_USER);
	const unsigned ti = ((va >> 10) ^ (va >> 16)) & (MMU_TC_N - 1);
	if (c->mmu->tc[ti].tag == tag) {
		*pa = c->mmu->tc[ti].pa | (va & 0x3ffu);
		*fill = c->mmu->tc[ti].fill;
		return 1;
	}
	arm7_count[A7C_WALK]++;
	if (va < 0x2000000u)
		va += ((c->cp15_pid >> 25) & 0x7f) * 0x2000000u;
	const uint32_t l1a = (c->cp15_tlb_base & 0xffffc000u) | ((va & 0xfff00000u) >> 18);
	const uint32_t l1 = phys_rd32(c, l1a);
	uint32_t l2 = l1, type, fsr = 0;
	switch (l1 & 3) {
	case 0:   // unmapped
		fsr = 5;
		goto fault;
	case 1: {   // coarse table
		l2 = phys_rd32(c, (l1 & 0xfffffc00u) | ((va & 0x000ff000u) >> 10));
		switch (l2 & 3) {
		case 0: fsr = ((l1 >> 1) & 0xf0) | 7; goto fault;
		case 1: type = TLBT_LARGE; break;
		case 2: type = TLBT_SMALL; break;
		default: return 0;   // a tiny page in a coarse table: MAME fails without an abort
		}
		break;
	}
	case 2:   // section
		type = TLBT_SECTION;
		break;
	default:   // fine table
		l2 = phys_rd32(c, (l1 & 0xfffff000u) | ((va & 0x000ffc00u) >> 8));
		switch (l2 & 3) {
		case 0: fsr = ((l1 >> 1) & 0xf0) | 7; goto fault;
		case 1: type = TLBT_LARGE; break;
		case 2: type = TLBT_SMALL; break;
		default: type = TLBT_TINY; break;
		}
		break;
	}
	{
		// MAME page_table_finish_translation
		const uint32_t domain = (l1 >> 5) & 0xf;
		uint32_t access;
		switch (type) {
		case TLBT_SECTION: access = (l2 >> 10) & 3; break;
		case TLBT_LARGE: access = (l2 >> (4 + ((va >> 13) & 6))) & 3; break;
		case TLBT_SMALL: access = (l2 >> (4 + ((va >> 9) & 6))) & 3; break;
		default: access = (l2 >> 4) & 3; break;
		}
		const int user = (c->cpsr & MODE_FLAG) == ARM7_MODE_USER;
		const uint32_t f = perm_fault(c, access, domain, type, flags, user);
		if (f) {
			fsr = f;
			goto fault;
		}
		static const uint32_t masks[4] = { 0xfff00000u, 0xffff0000u, 0xfffff000u, 0xfffffc00u };
		*pa = (l2 & masks[type]) | (va & ~masks[type]);
		// (which directions a filled page may take: the current mode's; noted when the other class differs)
		const int r = !perm_fault(c, access, domain, type, TLB_READ, user);
		const int w = !perm_fault(c, access, domain, type, TLB_WRITE, user);
		const int ro = !perm_fault(c, access, domain, type, TLB_READ, !user);
		const int wo = !perm_fault(c, access, domain, type, TLB_WRITE, !user);
		if (r != ro || w != wo)
			c->mmu->modedep = 1;
		*fill = r | w << 1;
		c->mmu->tc[ti].tag = tag;
		c->mmu->tc[ti].pa = *pa & ~0x3ffu;
		c->mmu->tc[ti].fill = *fill;
		return 1;
	}
fault:
	if (flags & TLB_ABORT_D) {
		c->cp15_fsr[0] = fsr;
		c->cp15_far = va;
		c->pending_abtd = 1;
		update_irq_state(c);
	}
	return 0;
}

// a virtual page filled from a translation (va, pa: the same offset in the 1 KB page)
static void vfill(arm7_t *c, uint32_t va, uint32_t pa, int fill)
{
	uint8_t *pr = (fill & 1) ? phys_page(c->mmu, pa, 0) : NULL;
	uint8_t *pw = (fill & 2) ? phys_page(c->mmu, pa, 1) : NULL;
	if (pw && UNLIKELY(c->mmu->code_any)) {   // (a page with translated code: its writes through mmu_wr*)
		const uint8_t *f = code_flag(c->mmu, pa, NULL);
		if (f && *f)
			pw = NULL;
	}
	if (!pr && !pw)
		return;
	const uint32_t blk = va >> ARM7_L1_SHIFT;
	if (!c->l1[blk]) {
		if (c->l2_used >= ARM7_L2_POOL)
			mmu_flush(c);
		memset(&c->l2[c->l2_used], 0, sizeof(c->l2[0]));
		c->l1[blk] = (uint8_t)(++c->l2_used);
	}
	const uint32_t pg = (va >> ARM7_PAGE_SHIFT) & (ARM7_L2_SIZE - 1);
	c->l2[c->l1[blk] - 1].r[pg] = pr;
	c->l2[c->l1[blk] - 1].w[pg] = pw;
}

// the core's callbacks while translation is on (the addresses as the core gives them: word / halfword aligned)
static uint32_t mmu_rd32(void *user, uint32_t a)
{
	(void)user;
	arm7_t *c = s_mmu_cpu;
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_D | TLB_READ, &pa, &fill))
		return 0;
	vfill(c, a, pa, fill);
	const uint8_t *p = phys_page(c->mmu, pa, 0);
	if (p) {
		uint32_t v;
		memcpy(&v, p + POFS(pa), 4);
		return v;
	}
	return c->mmu->read32(c->user, pa);
}
static uint16_t mmu_rd16(void *user, uint32_t a)
{
	(void)user;
	arm7_t *c = s_mmu_cpu;
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_D | TLB_READ, &pa, &fill))
		return 0;
	vfill(c, a, pa, fill);
	const uint8_t *p = phys_page(c->mmu, pa, 0);
	if (p) {
		uint16_t v;
		memcpy(&v, p + POFS(pa), 2);
		return v;
	}
	return c->mmu->read16(c->user, pa);
}
static uint8_t mmu_rd8(void *user, uint32_t a)
{
	(void)user;
	arm7_t *c = s_mmu_cpu;
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_D | TLB_READ, &pa, &fill))
		return 0;
	vfill(c, a, pa, fill);
	const uint8_t *p = phys_page(c->mmu, pa, 0);
	return p ? p[POFS(pa)] : c->mmu->read8(c->user, pa);
}
static void mmu_wr32(void *user, uint32_t a, uint32_t v)
{
	(void)user;
	arm7_t *c = s_mmu_cpu;
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_D | TLB_WRITE, &pa, &fill))
		return;
	vfill(c, a, pa, fill);
	uint8_t *p = phys_page(c->mmu, pa, 1);
	if (p) {
		mmu_code_write(c, pa, p, (uint32_t)v, 4);
		memcpy(p + POFS(pa), &v, 4);
	}
	else
		c->mmu->write32(c->user, pa, v);
}
static void mmu_wr16(void *user, uint32_t a, uint16_t v)
{
	(void)user;
	arm7_t *c = s_mmu_cpu;
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_D | TLB_WRITE, &pa, &fill))
		return;
	vfill(c, a, pa, fill);
	uint8_t *p = phys_page(c->mmu, pa, 1);
	if (p) {
		mmu_code_write(c, pa, p, (uint32_t)v, 2);
		memcpy(p + POFS(pa), &v, 2);
	}
	else
		c->mmu->write16(c->user, pa, v);
}
static void mmu_wr8(void *user, uint32_t a, uint8_t v)
{
	(void)user;
	arm7_t *c = s_mmu_cpu;
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_D | TLB_WRITE, &pa, &fill))
		return;
	vfill(c, a, pa, fill);
	uint8_t *p = phys_page(c->mmu, pa, 1);
	if (p) {
		mmu_code_write(c, pa, p, (uint32_t)v, 1);
		p[POFS(pa)] = v;
	}
	else
		c->mmu->write8(c->user, pa, v);
}

// an instruction fetch that missed the virtual pages (MAME update_insn_prefetch's translation): 0 = the prefetch abort
static int mmu_fetch32(arm7_t *c, uint32_t a, uint32_t *v)
{
	uint32_t pa;
	int fill;
	if (!mmu_translate(c, a, TLB_ABORT_P | TLB_READ, &pa, &fill))
		return 0;
	vfill(c, a, pa, fill & 1);
	const uint8_t *p = phys_page(c->mmu, pa, 0);
	if (p)
		memcpy(v, p + POFS(pa), 4);
	else
		*v = c->mmu->read32(c->user, pa);
	return 1;
}

// a block is about to be made from the virtual page of va (arm7_jit.inc): 1 = it may (a read-only bus page, or a
// writable one now marked as holding code: its virtual write pages dropped so its writes reach mmu_wr*), 0 = not
// mapped or left to the interpreter
__attribute__((unused)) static int mmu_code_mark(arm7_t *c, uint32_t va)
{
	uint32_t pa;
	int fill;
	struct arm7_mmu_s *m = c->mmu;
	if (!mmu_translate(c, va, TLB_READ, &pa, &fill))
		return 0;
	uint8_t *pr = phys_page(m, pa, 0), *pw = phys_page(m, pa, 1);
	if (!pr)
		return 0;
	if (!pw)
		return 1;
	uint8_t *inval;
	uint8_t *f = code_flag(m, pa, &inval);
	if (!f || *inval >= MMU_CODE_INVAL_MAX)
		return 0;
	if (!*f) {
		*f = 1;
		m->code_any = 1;
		for (int b = 0; b < c->l2_used; b++)
			for (unsigned pg = 0; pg < ARM7_L2_SIZE; pg++)
				if (c->l2[b].w[pg] == pw)
					c->l2[b].w[pg] = NULL;
		for (int k = 0; k < ARM7_TLB_N; k++)
			c->tlb[k].w.tag = 0xffffffffu;
	}
	return 1;
}

void arm7_code_written(arm7_t *c, uint32_t pa, uint32_t len)
{
	if (!c->mmu_on || !c->mmu->code_any || !len)
		return;
	const uint32_t last = (pa + len - 1) >> ARM7_PAGE_SHIFT;
	for (uint32_t pg = pa >> ARM7_PAGE_SHIFT; pg <= last; pg++) {
		uint8_t *inval;
		const uint8_t *f = code_flag(c->mmu, pg << ARM7_PAGE_SHIFT, &inval);
		if (f && *f) {
			if (*inval < 255)
				(*inval)++;
			mmu_code_drop(c);
			return;
		}
	}
}

// a mode change (rebank) with translation on: the pages filled for one mode class dropped when the other differs
static void mmu_mode_changed(arm7_t *c, uint32_t o, uint32_t m)
{
	if (c->mmu->modedep && ((o == ARM7_MODE_USER) != (m == ARM7_MODE_USER)))
		mmu_flush(c);
}

// translation turned on or off, or its registers written: the page tables and callbacks follow cp15_control
static void mmu_sync(arm7_t *c)
{
	const int on = c->arm9 && (c->cp15_control & 1);
	c->vec_hi = (on && (c->cp15_control & 0x2000)) ? 0xffff0000u : 0;
	if (on == c->mmu_on) {
		if (on)
			mmu_flush(c);
		return;
	}
	if (on) {
		if (!c->mmu) {
			c->mmu = (struct arm7_mmu_s *)calloc(1, sizeof(*c->mmu));
			if (!c->mmu)
				return;   // (out of memory: no translation)
		}
		struct arm7_mmu_s *m = c->mmu;
		memcpy(m->l1, c->l1, sizeof(m->l1));
		m->l2_used = c->l2_used;
		memcpy(m->l2, c->l2, sizeof(c->l2[0]) * (size_t)c->l2_used);
		m->read32 = c->read32;
		m->read16 = c->read16;
		m->read8 = c->read8;
		m->write32 = c->write32;
		m->write16 = c->write16;
		m->write8 = c->write8;
		c->read32 = mmu_rd32;
		c->read16 = mmu_rd16;
		c->read8 = mmu_rd8;
		c->write32 = mmu_wr32;
		c->write16 = mmu_wr16;
		c->write8 = mmu_wr8;
		c->mmu_on = 1;
		s_mmu_cpu = c;
		mmu_flush(c);
	} else {
		struct arm7_mmu_s *m = c->mmu;
		memcpy(c->l1, m->l1, sizeof(c->l1));
		c->l2_used = m->l2_used;
		memcpy(c->l2, m->l2, sizeof(c->l2[0]) * (size_t)m->l2_used);
		c->read32 = m->read32;
		c->read16 = m->read16;
		c->read8 = m->read8;
		c->write32 = m->write32;
		c->write16 = m->write16;
		c->write8 = m->write8;
		c->mmu_on = 0;
		if (c->jit)
			mmu_code_drop(c);
		if (s_mmu_cpu == c)
			s_mmu_cpu = NULL;
		c->mmu_gen++;
		for (int k = 0; k < ARM7_TLB_N; k++)
			c->tlb[k].r.tag = c->tlb[k].w.tag = 0xffffffffu;
	}
	// (inside arm7_run: the slice goes on in the other loop, arm7_run's mmu_switch)
	if (c->running && !c->mmu_switch) {
		c->mmu_switch = 1;
		c->mmu_resume = c->icount;
		c->icount = 0;
	}
}

// the CP15 register writes of MAME's ARM9 (arm7_rt_w_callback for arm9_cpu_device): 1 = handled
static void rt_w_arm9(arm7_t *c, uint32_t cReg, uint32_t op2, uint32_t op3, uint32_t data)
{
	(void)op2;
	switch (cReg) {
	case 1: c->cp15_control = data & COPRO_CTRL_MASK; mmu_sync(c); break;
	case 2: c->cp15_tlb_base = data; if (c->mmu_on) mmu_flush(c); break;
	case 3: c->cp15_dac = data; if (c->mmu_on) mmu_flush(c); break;
	case 5:
		if (op3 == 0) c->cp15_fsr[0] = data;
		else if (op3 == 1) c->cp15_fsr[1] = data;
		break;
	case 6: c->cp15_far = data; break;
	case 8: if (c->mmu_on) mmu_flush(c); break;   // TLB operations (all or one entry: all the pages here)
	case 13: c->cp15_pid = data; if (c->mmu_on) mmu_flush(c); break;
	default: break;   // reserved, cache, read buffer, breakpoint, test
	}
}
