/*  Eolith "Ghost" hardware: BnB Arcade (Balloon & Balloon) and Happy Tour. Ported from MAME 0.289
    src/mame/eolith/ghosteo.cpp (BSD-3-Clause, copyright-holders: Tomasz Slanina, Pierpaolo Prazzoli).
    Main CPU: Samsung S3C2410 (ARM920T at 200 MHz, then the PLL's clock: cpu/arm7 as an ARM9 with its MMU, and
    machine/s3c2410 for the SoC: NAND auto boot from the flash, LCD, timers, interrupts, IIC). The game draws a 16-bit
    frame buffer in its SDRAM that the LCD controller shows (320x240 RGB565 / 5551). Sound: a latch to the QS1000 (its
    8052 reading it on P1, a bank of its program ROM over its data space). M24CL16 EEPROM on the IIC bus
    (machine/i2cmem). The flash dumps lack the NAND's spare bytes: the page ECC is made as MAME does (m_rom_pagesize
    0x200). MAME's speedup is kept (the LCDCON5 poll at the set's pcs spins the CPU 20 us).
    Touryuumon (mahjong) is not included.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/arm7/arm7.h"
#include "../../sound/qs1000.h"
#include "../../machine/s3c2410.h"
#include "../../machine/i2cmem.h"

#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 200000000
#define SOC_CLOCK 12000000
#define QS_CLOCK 24000000
#define FRAME_MHZ 60000
#define LINES 262            // set_size(455, 262): the sound's steps per frame
#define VIS_W 320
#define VIS_H 240
#define SDRAM_BASE 0x30000000u
#define SDRAM_SIZE 0x2000000u
#define PAGESIZE 0x200       // (m_rom_pagesize, init_bballoon / init_hapytour)

enum { GH_PA_MAIN = RBX_PA_DRV, GH_PA_SND, GH_PA_CAPTURE, GH_PA_CPU, GH_PA_IO, GH_PA_LCD, GH_PA_END };
static const char *const s_pa_names[] = { "s3c2410", "qs1000", "capture", "arm920t", "arm io", "lcd" };

static arm7_t *s_arm;
static s3c2410_t s_soc;
static i2cmem_t s_eeprom;
static qs1000_t s_qs;
static uint8_t *s_sdram;
static uint8_t *s_flash, *s_qcpu;
static uint32_t s_flash_size, s_qcpu_size;
static uint32_t s_spd_pc1, s_spd_pc2;
static int s_port[3];
static uint16_t *s_snap;     // two frames (VIS_W x VIS_H), rbx_video_set_depth(2)
static int s_snap_565[2];
static const uint16_t *s_snap_src[2];   // each frame's picture: its slot in s_snap, or the SoC's shown buffer in place
static int s_snap_pitch[2];
static uint64_t s_spins;
static int s_spin20;   // (GH_SPIN20=1: MAME's 20 us spin at each poll, for comparing)

static struct {
	uint32_t gpio_port[20];   // (MAME m_bballoon_port)
	uint32_t security_count;
	uint32_t nand_mode, nand_page, nand_byte, nand_ptr;
	uint32_t latch, latch_pending, qsbank;
	uint64_t qs_frac, aud_frac;
} s_st;

// ---- sound: the QS1000 on the rbx_aux worker (limenko.c's queue of the frame's steps and latch writes) ----
enum { QQ_LINE, QQ_LATCH };
typedef struct { int32_t kind, a, b; } qq_op;
#define QQ_N 2048
#define QQ_OUT 4096
static qq_op s_qq[QQ_N];
static unsigned s_qq_w, s_qq_r;
static int s_qq_lines;
static int32_t s_qq_l[QQ_OUT], s_qq_r_out[QQ_OUT];
static int s_qq_n;

static uint32_t s_qq_us, s_qq_prev, s_qq_max;   // (the sound worker's time, its most in a frame: stat_line)
static void qq_job(void)
{
	static int32_t l[256], r[256];
	const uint64_t t0 = rbx_clock_us();
	unsigned rd = s_qq_r;
	const unsigned w = __atomic_load_n(&s_qq_w, __ATOMIC_ACQUIRE);
	for (; rd != w; rd++) {
		const qq_op *o = &s_qq[rd % QQ_N];
		if (o->kind == QQ_LATCH) {   // (generic_latch_8: the data, the pending line to the QS1000's IRQ)
			mcs51_settle(&s_qs.cpu);   // (the cycles kept at an idle orbit run first)
			s_st.latch = (uint32_t)o->a;
			s_st.latch_pending = 1;
			qs1000_set_irq(&s_qs, 1);
			continue;
		}
		qs1000_run(&s_qs, o->a);
		const int na = o->b;
		memset(l, 0, (size_t)na * sizeof(int32_t));
		memset(r, 0, (size_t)na * sizeof(int32_t));
		qs1000_render(&s_qs, l, r, na);
		for (int i = 0; i < na && s_qq_n < QQ_OUT; i++, s_qq_n++) {
			s_qq_l[s_qq_n] = l[i] >> 12;
			s_qq_r_out[s_qq_n] = r[i] >> 12;
		}
	}
	__atomic_store_n(&s_qq_r, rd, __ATOMIC_RELEASE);
	s_qq_us += (uint32_t)(rbx_clock_us() - t0);
}

static void qq_put(int kind, int a, int b)
{
	if (s_qq_w - __atomic_load_n(&s_qq_r, __ATOMIC_ACQUIRE) >= QQ_N - 1) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
	qq_op *o = &s_qq[s_qq_w % QQ_N];
	o->kind = kind;
	o->a = a;
	o->b = b;
	__atomic_store_n(&s_qq_w, s_qq_w + 1, __ATOMIC_RELEASE);
}

static void qq_drain(void)
{
	rbx_aux_kick();
	rbx_aux_sync();
	for (int i = 0; i < s_qq_n; i++)
		rbx_audio_put_stereo(s_qq_l[i], s_qq_r_out[i]);
	s_qq_n = 0;
	s_qq_lines = 0;
}

static void snd_line(void)
{
	const int nq = rbx_line_cycles(&s_st.qs_frac, QS_CLOCK / 12, FRAME_MHZ, LINES);
	int na = rbx_line_cycles(&s_st.aud_frac, QS_CLOCK / QS1000_RATE_DIV, FRAME_MHZ, LINES);
	if (na > 256)
		na = 256;
	qq_put(QQ_LINE, nq, na);
	if (++s_qq_lines >= 8) {
		s_qq_lines = 0;
		rbx_aux_kick();
	}
}

static uint8_t qs_p1_in(void *user) { (void)user; return (uint8_t)s_st.latch; }
static void qs_p3_out(void *user, uint8_t data)
{
	(void)user;
	s_st.qsbank = data & 7;
	if (!(data & 0x20) && s_st.latch_pending) {   // (acknowledge_w)
		s_st.latch_pending = 0;
		qs1000_set_irq(&s_qs, 0);
	}
}
static uint8_t qs_xdata_r(void *user, uint16_t a)
{
	(void)user;
	const uint32_t o = 0x100 + s_st.qsbank * 0x10000 + (uint32_t)(a - 0x100);
	return o < s_qcpu_size ? s_qcpu[o] : 0;
}

// ---- the S3C2410's callbacks ----
static int core_pin_r(void *user, int pin)
{
	(void)user;
	return pin == S3C2410_CORE_PIN_NCON ? 1 : 0;
}

static uint32_t gpio_port_r(void *user, int port)
{
	(void)user;
	static const uint8_t security_data[] = { 0x01, 0xc4, 0xff, 0x22, 0xff, 0xff, 0xff, 0xff };
	uint32_t data = s_st.gpio_port[port];
	if (port == S3C2410_GPIO_PORT_F)
		data = (data & ~0xffu) | security_data[s_st.security_count & 7];
	else if (port == S3C2410_GPIO_PORT_G) {
		data ^= 0x20;
		s_st.gpio_port[port] = data;
	}
	return data;
}

static void gpio_port_w(void *user, int port, uint32_t data, uint32_t mask)
{
	(void)user;
	(void)mask;
	const uint32_t old = s_st.gpio_port[port];
	s_st.gpio_port[port] = data;
	if (port == S3C2410_GPIO_PORT_F) {
		if (data == 0x04)
			s_st.security_count = 0;
		else if (data == 0x44)
			s_st.security_count = 2;
	} else if (port == S3C2410_GPIO_PORT_G) {
		if ((data & 0x10) && !(old & 0x10)) {
			s_st.security_count++;
			if (s_st.security_count > 7)
				s_st.security_count = 0;
		}
	}
}

static void eep_scl_w(void *user, int state) { (void)user; i2cmem_write_scl(&s_eeprom, state); }
static void eep_sda_w(void *user, int state) { (void)user; i2cmem_write_sda(&s_eeprom, state); }
static int eep_sda_r(void *user) { (void)user; return i2cmem_read_sda(&s_eeprom); }

enum { NAND_M_INIT, NAND_M_READ };

static void nand_command_w(void *user, uint8_t data)
{
	(void)user;
	if (data == 0xff) {
		s_st.nand_mode = NAND_M_INIT;
		s3c2410_frnb_w(&s_soc, 1);
	} else if (data == 0x00) {
		s_st.nand_mode = NAND_M_READ;
		s_st.nand_page = 0;
		s_st.nand_ptr = 0;
	}
}

static void nand_address_w(void *user, uint8_t data)
{
	(void)user;
	if (s_st.nand_mode != NAND_M_READ)
		return;
	if (s_st.nand_ptr == 0)
		s_st.nand_byte = data;
	else {
		const uint32_t sh = (s_st.nand_ptr - 1) * 8;
		if (sh < 32)
			s_st.nand_page = (s_st.nand_page & ~(0xffu << sh)) | ((uint32_t)data << sh);
	}
	s_st.nand_ptr++;
	if (s_st.nand_ptr == 4) {
		s3c2410_frnb_w(&s_soc, 0);
		s3c2410_frnb_w(&s_soc, 1);
	}
}

static uint8_t nand_data_r(void *user)
{
	(void)user;
	if (s_st.nand_mode != NAND_M_READ)
		return 0;
	uint8_t data;
	const uint32_t byte = s_st.nand_byte & 0xffff;
	if (byte < PAGESIZE) {
		const uint64_t o = (uint64_t)s_st.nand_page * PAGESIZE + byte;
		data = o < s_flash_size ? s_flash[o] : 0;
	} else if (byte >= 0x200 && byte < 0x204) {
		uint8_t mecc[4] = { 0xff, 0xff, 0xff, 0xff };
		const uint64_t o = (uint64_t)s_st.nand_page * 0x200;
		if (o + 0x200 <= s_flash_size)
			s3c2410_nand_calculate_mecc(s_flash + o, 0x200, mecc);
		data = mecc[byte - 0x200];
	} else
		data = 0xff;
	s_st.nand_byte = (byte + 1) & 0xffff;
	if (s_st.nand_byte == 0x210) {
		s_st.nand_byte = 0;
		s_st.nand_page++;
		if (s_st.nand_page == 0x10000)
			s_st.nand_page = 0;
	}
	return data;
}

// ---- BnB Arcade's screen fade, run here (the CPU's fast_fn) ----
/*  The game's fade of its 320x240 5551 frame toward a color (0x3001e118; in some scenes every second frame, two
    thirds of the game's instructions there):
        3001e158  mov r5, #320
        3001e15c  ldrh r9, [ip]   lsr r2, r9, #11   lsr r3, r9, #6   and r3, r3, #31   and r4, r9, #31
                  (r, g, b): sub r9, r2, r6   lsl r2, r6, #5   mla r9, r1, r9, r2   lsr r2, r9, #5   (r3 / r7, r4 / r8)
                  lsl r9, r2, #5   orr r9, r9, r3   lsl r9, r9, #6   orr r9, r9, r4   strh r9, [ip], #2
                  subs r5, r5, #1   bne 3001e15c
        3001e1bc  add ip, ip, #0x3c0   subs r0, r0, #1   bne 3001e158
    From the pixel loop's head: as many pixels (and rows) as the slice's cycles cover, a page of the frame at a time,
    with the interpreter's counts (1 an immediate operand, 2 a register one, 3 LDRH, 2 STRH, 3 MLA with r6 / r7 / r8
    under 225 so each multiplier fits in 8 bits signed, 3 a branch taken, 1 not), each page mapped for reads and
    writes to the same memory, no interrupt waiting; then the code goes on from where it stopped. GH_NOFADE=1: never */
static const uint32_t s_fade_code[] = {
	0xe3a05f50, 0xe1dc90b0, 0xe1a025a9, 0xe1a03329, 0xe203301f, 0xe209401f, 0xe0429006, 0xe1a02286, 0xe0292991,
	0xe1a022a9, 0xe0439007, 0xe1a03287, 0xe0293991, 0xe1a032a9, 0xe0449008, 0xe1a04288, 0xe0294991, 0xe1a042a9,
	0xe1a09282, 0xe1899003, 0xe1a09309, 0xe1899004, 0xe0cc90b2, 0xe2555001, 0x1affffe7, 0xe28ccff0, 0xe2500001,
	0x1affffe3 };
#define FADE_AT 0x3001e158u   // (the code's first word)
#define FADE_PC 0x3001e15cu   // (the pixel loop)

// (subs rd, rn, #1: the flags)
static inline uint32_t fade_subs_flags(uint32_t cpsr, uint32_t n0)
{
	const uint32_t n1 = n0 - 1;
	return (cpsr & 0x0fffffffu) | (n1 & 0x80000000u) | (n1 ? 0 : 0x40000000u) | (n0 ? 0x20000000u : 0) |
	       (((n0 ^ 1u) & (n0 ^ n1)) >> 31 << 28);
}

// (n pixels in place; the multiplier's operands all under 256: the components 0-31 less r6 / r7 / r8 under 225)
static void fade_px(uint16_t *p, int n, uint32_t r1, uint32_t r6, uint32_t r7, uint32_t r8)
{
	const uint32_t r6s = r6 << 5, r7s = r7 << 5, r8s = r8 << 5;
	for (int i = 0; i < n; i++) {
		const uint32_t pix = p[i];
		const uint32_t r2 = (r1 * ((pix >> 11) - r6) + r6s) >> 5;
		const uint32_t r3 = (r1 * (((pix >> 6) & 31) - r7) + r7s) >> 5;
		const uint32_t r4 = (r1 * ((pix & 31) - r8) + r8s) >> 5;
		p[i] = (uint16_t)((((r2 << 5) | r3) << 6) | r4);
	}
}

static uint32_t s_fade_px, s_fade_calls;
static int fade_run(arm7_t *c)
{
	s_fade_calls++;
	uint32_t *r = c->r;
	const uint32_t r1 = r[1], r6 = r[6], r7 = r[7], r8 = r[8];
	// (c->writes, the idle check's, not kept: the idle check is off)
	if (c->pending_interrupt || c->idle_skip || !r[5] || r[5] > 320 || !r[0] || (r[12] & 1) || r6 >= 225 || r7 >= 225 ||
	    r8 >= 225 || (c->hook_eat && c->hook_pc - FADE_AT < sizeof(s_fade_code)))
		return 0;
	for (unsigned i = 0; i < sizeof(s_fade_code) / 4; i++) {
		const uint8_t *p = arm7_host_rd(c, FADE_AT + 4 * i);
		uint32_t w;
		if (!p)
			return 0;
		memcpy(&w, p, 4);
		if (w != s_fade_code[i])
			return 0;
	}
	uint32_t r0 = r[0], r5 = r[5], ip = r[12], cpsr = c->cpsr, pc = FADE_PC, last = 0;
	int32_t ic = c->icount;
	uint32_t n = 0;
	for (;;) {
		uint8_t *hp = arm7_host_rw(c, ip & ~0x3ffu);
		if (!hp)
			break;
		uint16_t *q = (uint16_t *)(void *)(hp + (ip & 0x3ff));
		const uint32_t room = (0x400 - (ip & 0x3ff)) / 2;
		const uint32_t k = r5 < room ? r5 : room;
		// the pixels before the row's last: 50 cycles each (44, 3 multiplies of one, the bne taken)
		const int row_end = k == r5;
		const uint32_t kr = row_end ? k - 1 : k;
		const uint32_t fit = ic > 1 ? (uint32_t)(ic - 1) / 50 : 0;
		const uint32_t m = kr < fit ? kr : fit;
		if (m) {
			last = q[m - 1];
			fade_px(q, (int)m, r1, r6, r7, r8);
			ic -= (int32_t)(50 * m);
			cpsr = fade_subs_flags(cpsr, r5 - m + 1);
			r5 -= m;
			ip += 2 * m;
			q += m;
			n += m;
		}
		if (m < kr)
			break;
		if (!row_end)   // (the page's end: on in the next one)
			continue;
		// the row's last pixel: the bne not taken, add, subs r0, the bne back and mov r5 (or not taken: the end)
		const int32_t cyc = 44 + 3 + 1 + 1 + 1 + (r0 != 1 ? 3 + 1 : 1);
		if (ic - cyc <= 0)
			break;
		last = q[0];
		fade_px(q, 1, r1, r6, r7, r8);
		ic -= cyc;
		n++;
		cpsr = fade_subs_flags(cpsr, r5);
		ip += 2 + 0x3c0;
		cpsr = fade_subs_flags(cpsr, r0);
		r0--;
		if (!r0) {
			r5 = 0;
			pc = FADE_AT + 0x70;   // (the routine's end)
			break;
		}
		r5 = 320;
	}
	if (!n)
		return 0;
	// the registers the last pixel left
	const uint32_t r2 = (r1 * ((last >> 11) - r6) + (r6 << 5)) >> 5;
	const uint32_t r3 = (r1 * (((last >> 6) & 31) - r7) + (r7 << 5)) >> 5;
	const uint32_t r4 = (r1 * ((last & 31) - r8) + (r8 << 5)) >> 5;
	r[0] = r0;
	r[2] = r2;
	r[3] = r3;
	r[4] = r4;
	r[5] = r5;
	r[9] = (((r2 << 5) | r3) << 6) | r4;
	r[12] = ip;
	r[15] = pc;
	c->cpsr = cpsr;
	c->icount = ic;
	s_fade_px += n;
	return 1;
}

// ---- Happy Tour's memcpy main loop, run here (the CPU's fast_fn) ----
/*  3002ce68  ldmcs r1!, {r3, r4, ip, lr}   stmcs r0!, {...}   ldmcs r1!, {...}   stmcs r0!, {...}
              subscs r2, r2, #32   bcs 3002ce68
    Entered with C set (the subs before it). Whole rounds (LDM 6 cycles, STM 5, SUBS 1, the bcs taken 3 or not 1) while
    the slice's cycles cover them, both pointers word aligned and their 32 bytes in one page each, mapped (the
    destination for reads and writes to the same memory), no interrupt waiting. GH_NOCOPY=1: never */
static const uint32_t s_copy_code[] = { 0x28b15018, 0x28a05018, 0x28b15018, 0x28a05018, 0x22522020, 0x2afffff9 };
#define COPY_PC 0x3002ce68u

static uint32_t s_copy_rounds;
static int copy_run(arm7_t *c)
{
	uint32_t *r = c->r;
	if (c->pending_interrupt || c->idle_skip || !(c->cpsr & 0x20000000u) || ((r[0] | r[1]) & 3) ||
	    (c->hook_eat && c->hook_pc - COPY_PC < sizeof(s_copy_code)))
		return 0;
	for (unsigned i = 0; i < sizeof(s_copy_code) / 4; i++) {
		const uint8_t *p = arm7_host_rd(c, COPY_PC + 4 * i);
		uint32_t w;
		if (!p)
			return 0;
		memcpy(&w, p, 4);
		if (w != s_copy_code[i])
			return 0;
	}
	uint32_t r0 = r[0], r1 = r[1], r2 = r[2], cpsr = c->cpsr, pc = COPY_PC, n = 0, v[4];
	int32_t ic = c->icount;
	for (;;) {
		if ((r0 & 0x3ff) > 0x400 - 32 || (r1 & 0x3ff) > 0x400 - 32)
			break;
		const uint8_t *s = arm7_host_rd(c, r1);
		uint8_t *d = arm7_host_rw(c, r0);
		if (!s || !d)
			break;
		// rounds in these pages: up to the loop's end (r2 / 32 + 1) and the cycles (each round's bcs starts at ic - 23)
		uint32_t k = (0x400 - (r0 & 0x3ff)) / 32;
		const uint32_t ks = (0x400 - (r1 & 0x3ff)) / 32, kl = r2 / 32 + 1;
		k = ks < k ? ks : k;
		k = kl < k ? kl : k;
		const uint32_t kc = ic > 23 ? (uint32_t)(ic - 24) / 26 + 1 : 0;
		k = kc < k ? kc : k;
		if (!k)
			break;
		for (uint32_t i = 0; i < 2 * k; i++) {   // (16 bytes loaded, then stored: as the LDM / STM pairs)
			memcpy(v, s + 16 * i, 16);
			memcpy(d + 16 * i, v, 16);
		}
		r0 += 32 * k;
		r1 += 32 * k;
		const uint32_t o = r2 - 32 * (k - 1), res = o - 32;   // (the last round's subs)
		r2 = res;
		cpsr = (cpsr & 0x0fffffffu) | (res & 0x80000000u) | (res ? 0 : 0x40000000u) | (o >= 32 ? 0x20000000u : 0) |
		       (((o ^ 32u) & (o ^ res)) >> 31 << 28);
		n += k;
		if (o < 32) {   // (the loop's end: the bcs not taken)
			ic -= (int32_t)(26 * k - 2);
			pc = COPY_PC + 24;
			break;
		}
		ic -= (int32_t)(26 * k);
	}
	if (!n)
		return 0;
	memcpy(&r[3], v, 8);   // (r3, r4: the last words loaded)
	r[12] = v[2];
	r[14] = v[3];
	r[0] = r0;
	r[1] = r1;
	r[2] = r2;
	r[15] = pc;
	c->cpsr = cpsr;
	c->icount = ic;
	s_copy_rounds += n;
	return 1;
}

// ---- BnB Arcade's memset main loop, run here (the CPU's fast_fn with the fade) ----
/*  3001d24c  stmcs r0!, {r2, r3, ip, lr}   stmcs r0!, {...}   subscs r1, r1, #32   bcs 3001d24c
    Entered with C set (the subs before it). Whole rounds (STM 5 cycles, SUBS 1, the bcs taken 3 or not 1) as copy_run
    does. GH_NOSET=1: never */
static const uint32_t s_set_code[] = { 0x28a0500c, 0x28a0500c, 0x22511020, 0x2afffffb };
#define SET_PC 0x3001d24cu

static uint32_t s_set_rounds;
static int set_run(arm7_t *c)
{
	uint32_t *r = c->r;
	if (c->pending_interrupt || c->idle_skip || !(c->cpsr & 0x20000000u) || (r[0] & 3) ||
	    (c->hook_eat && c->hook_pc - SET_PC < sizeof(s_set_code)))
		return 0;
	for (unsigned i = 0; i < sizeof(s_set_code) / 4; i++) {
		const uint8_t *p = arm7_host_rd(c, SET_PC + 4 * i);
		uint32_t w;
		if (!p)
			return 0;
		memcpy(&w, p, 4);
		if (w != s_set_code[i])
			return 0;
	}
	const uint32_t v[4] = { r[2], r[3], r[12], r[14] };
	uint32_t r0 = r[0], r1 = r[1], cpsr = c->cpsr, pc = SET_PC, n = 0;
	int32_t ic = c->icount;
	for (;;) {
		if ((r0 & 0x3ff) > 0x400 - 32)
			break;
		uint8_t *d = arm7_host_rw(c, r0);
		if (!d)
			break;
		// rounds in this page: up to the loop's end (r1 / 32 + 1) and the cycles (each round's bcs starts at ic - 11)
		uint32_t k = (0x400 - (r0 & 0x3ff)) / 32;
		const uint32_t kl = r1 / 32 + 1;
		k = kl < k ? kl : k;
		const uint32_t kc = ic > 11 ? (uint32_t)(ic - 12) / 14 + 1 : 0;
		k = kc < k ? kc : k;
		if (!k)
			break;
		for (uint32_t i = 0; i < 2 * k; i++)
			memcpy(d + 16 * i, v, 16);
		r0 += 32 * k;
		const uint32_t o = r1 - 32 * (k - 1), res = o - 32;   // (the last round's subs)
		r1 = res;
		cpsr = (cpsr & 0x0fffffffu) | (res & 0x80000000u) | (res ? 0 : 0x40000000u) | (o >= 32 ? 0x20000000u : 0) |
		       (((o ^ 32u) & (o ^ res)) >> 31 << 28);
		n += k;
		if (o < 32) {   // (the loop's end: the bcs not taken)
			ic -= (int32_t)(14 * k - 2);
			pc = SET_PC + 16;
			break;
		}
		ic -= (int32_t)(14 * k);
	}
	if (!n)
		return 0;
	r[0] = r0;
	r[1] = r1;
	r[15] = pc;
	c->cpsr = cpsr;
	c->icount = ic;
	s_set_rounds += n;
	return 1;
}

static int bb_fast(arm7_t *c)
{
	return c->r[15] == SET_PC ? set_run(c) : fade_run(c);
}

// ---- the main CPU's bus (physical addresses) ----
static uint32_t speedup_r(void)
{
	const uint32_t ret = s3c2410_lcd_r(&s_soc, 0x10 / 4);
	const uint32_t pc = s_arm->r[15];
	if (pc == s_spd_pc1 || pc == s_spd_pc2) {
		s_spins++;
		// (the loop in the SDRAM at its physical address: "ldr r0, [rn, #16]; tst r0, #0x18000; beq / bne back"
		// (bballoon) or "ldr r0, [rn, #16]; and r0, r0, #0x18000; cmp r0, #0; beq / bne back" (hapytour): it waits
		// while VSTATUS is clear (beq) or set (bne); other code, or GH_SPIN20: MAME's 20 us at each read)
		uint32_t w[4] = { 0, 0, 0, 0 };
		if (pc >= SDRAM_BASE && pc + 16 <= SDRAM_BASE + SDRAM_SIZE)
			memcpy(w, s_sdram + (pc - SDRAM_BASE), 16);
		uint32_t br = 0xffffffffu;
		if ((w[0] & 0xfff0ffffu) == 0xe5900010u && w[1] == 0xe3100b60u && (w[2] & 0x0fffffffu) == 0x0afffffcu)
			br = w[2];
		else if ((w[0] & 0xfff0ffffu) == 0xe5900010u && w[1] == 0xe2000b60u && w[2] == 0xe3500000u && (w[3] & 0x0fffffffu) == 0x0afffffbu)
			br = w[3];
		if (s_spin20 || (br >> 28) > 1)
			s3c2410_spin(&s_soc, 20000000);
		else   // (the same 20 us steps, the reads between skipped)
			s3c2410_spin_poll(&s_soc, 20000000, (int)(br >> 28));
	}
	return ret;
}

static uint32_t bus_r32(void *user, uint32_t a)
{
	(void)user;
	if ((a & 0xfc000000u) == SDRAM_BASE) {   // (the SDRAM's mirror)
		uint32_t v;
		memcpy(&v, s_sdram + (a & (SDRAM_SIZE - 4)), 4);
		return v;
	}
	if ((a & 0xbffff000u) == 0) {   // the steppingstone at 0x00000000 and 0x40000000
		uint32_t v;
		memcpy(&v, s_soc.st.steppingstone + (a & 0xffc), 4);
		return v;
	}
	if (a >= 0x48000000u && a < 0x5b000000u) {
		if (a == 0x4d000010u && s_spd_pc1)
			return speedup_r();
		rbx_prof_set(GH_PA_IO);
		const uint32_t v = s3c2410_read(&s_soc, a);
		rbx_prof_set(GH_PA_CPU);
		return v;
	}
	switch (a) {
	case 0x10000000: return rbx_port_read(s_port[0]);
	case 0x10100000: return rbx_port_read(s_port[1]);
	case 0x10200000: return rbx_port_read(s_port[2]);
	}
	return 0;
}
static uint16_t bus_r16(void *user, uint32_t a) { return (uint16_t)(bus_r32(user, a & ~3u) >> ((a & 2) * 8)); }
static uint8_t bus_r8(void *user, uint32_t a) { return (uint8_t)(bus_r32(user, a & ~3u) >> ((a & 3) * 8)); }

static void latch_w(uint8_t v) { qq_put(QQ_LATCH, v, 0); }

static void bus_wm(uint32_t a, uint32_t v, uint32_t mask)
{
	if ((a & 0xfc000000u) == SDRAM_BASE) {
		uint32_t *p = (uint32_t *)(s_sdram + (a & (SDRAM_SIZE - 4)));
		*p = (*p & ~mask) | (v & mask);
		return;
	}
	if ((a & 0xbffff000u) == 0) {
		uint32_t *p = (uint32_t *)(s_soc.st.steppingstone + (a & 0xffc));
		*p = (*p & ~mask) | (v & mask);
		return;
	}
	if (a >= 0x48000000u && a < 0x5b000000u) {
		rbx_prof_set(GH_PA_IO);
		s3c2410_write(&s_soc, a, v, mask);
		rbx_prof_set(GH_PA_CPU);
		return;
	}
	if (a == 0x10300000u && (mask & 0xff))
		latch_w((uint8_t)v);
}
static void bus_w32(void *user, uint32_t a, uint32_t v) { (void)user; bus_wm(a & ~3u, v, 0xffffffffu); }
static void bus_w16(void *user, uint32_t a, uint16_t v)
{
	(void)user;
	const int sh = (int)(a & 2) * 8;
	bus_wm(a & ~3u, (uint32_t)v << sh, 0xffffu << sh);
}
static void bus_w8(void *user, uint32_t a, uint8_t v)
{
	(void)user;
	const int sh = (int)(a & 3) * 8;
	bus_wm(a & ~3u, (uint32_t)v << sh, 0xffu << sh);
}

// the S3C2410's own reads of the bus (LCD, DMA): the SDRAM is direct, the rest through the CPU's callbacks
static uint8_t soc_r8(void *user, uint32_t a) { return bus_r8(user, a); }
static uint16_t soc_r16(void *user, uint32_t a) { return bus_r16(user, a); }
static uint32_t soc_r32(void *user, uint32_t a) { return bus_r32(user, a); }

// ---- video ----
static void vblank_capture(void)
{
	rbx_video_wait_slot();
	const unsigned slot = rbx_video_post_seq() & 1;
	uint16_t *d = s_snap + (size_t)slot * VIS_W * VIS_H;
	s_snap_src[slot] = d;
	s_snap_pitch[slot] = VIS_W;
	if (s_soc.show_valid && s_soc.show_w >= VIS_W && s_soc.show_h >= VIS_H) {
		// (the shown buffer is not written for three VBLANKs: read in place)
		s_snap_src[slot] = s_soc.fb_show;
		s_snap_pitch[slot] = S3C2410_FB_W;
		s_snap_565[slot] = s_soc.show_565;
	} else if (!s_soc.show_valid) {
		memset(d, 0, (size_t)VIS_W * VIS_H * 2);
		s_snap_565[slot] = 1;
	} else {
		const int w = s_soc.show_w < VIS_W ? s_soc.show_w : VIS_W;
		const int h = s_soc.show_h < VIS_H ? s_soc.show_h : VIS_H;
		for (int y = 0; y < VIS_H; y++) {
			uint16_t *o = d + y * VIS_W;
			if (y < h) {
				memcpy(o, s_soc.fb_show + y * S3C2410_FB_W, (size_t)w * 2);
				if (w < VIS_W)
					memset(o + w, 0, (size_t)(VIS_W - w) * 2);
			} else
				memset(o, 0, VIS_W * 2);
		}
		s_snap_565[slot] = s_soc.show_565;
	}
	rbx_video_frame_done();
}

// the output pixel of each guest pixel (s_lut_mode: 1 = RGB565, 0 = 5551 + intensity; -1 = not made) for the output's
// color function and depth
static uint32_t *s_lut;
static int s_lut_mode = -1, s_lut_bpp;
static uint32_t (*s_lut_fn)(int r, int g, int b);

static void gh_render(void)
{
	const unsigned slot = rbx_video_render_seq() & 1;
	const uint16_t *snap = s_snap_src[slot];
	const int pitch = s_snap_pitch[slot];
	const int frm565 = s_snap_565[slot];
	if (!rbx_video.out || !snap)
		return;
	const int native = rbx_video.out_bpp == 2 && rbx_video.out_color(0xff, 0, 0) == 0xf800 &&
	                   rbx_video.out_color(0, 0xff, 0) == 0x07e0 && rbx_video.out_color(0, 0, 0xff) == 0x001f &&
	                   rbx_video.out_color(0x84, 0x82, 0x21) == 0x8404;
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *s = snap + y * pitch;
		uint8_t *o = (uint8_t *)rbx_video.out + (size_t)y * rbx_video.out_pitch;
		if (frm565 && native) {
			memcpy(o, s, VIS_W * 2);
			continue;
		}
		if (!s_lut)
			s_lut = (uint32_t *)malloc(65536 * sizeof(uint32_t));
		if (s_lut && (s_lut_mode != frm565 || s_lut_bpp != rbx_video.out_bpp || s_lut_fn != rbx_video.out_color)) {
			for (uint32_t p = 0; p < 65536; p++) {
				int r, g, b;
				if (frm565) {   // (MAME s3c24xx_get_color_tft_16)
					r = (int)((p >> 11) & 0x1f) << 3;
					g = (int)((p >> 5) & 0x3f) << 2;
					b = (int)(p & 0x1f) << 3;
				} else {
					const int i = (int)((p >> 1) & 1) << 2;
					r = ((int)((p >> 11) & 0x1f) << 3) | i;
					g = ((int)((p >> 6) & 0x1f) << 3) | i;
					b = ((int)((p >> 1) & 0x1f) << 3) | i;
				}
				s_lut[p] = rbx_video.out_color(r, g, b);
			}
			s_lut_mode = frm565;
			s_lut_bpp = rbx_video.out_bpp;
			s_lut_fn = rbx_video.out_color;
		}
		if (s_lut) {
			if (rbx_video.out_bpp == 4)
				for (int x = 0; x < VIS_W; x++)
					((uint32_t *)o)[x] = s_lut[s[x]];
			else
				for (int x = 0; x < VIS_W; x++)
					((uint16_t *)o)[x] = (uint16_t)s_lut[s[x]];
			continue;
		}
		for (int x = 0; x < VIS_W; x++) {
			const uint32_t p = s[x];
			int r, g, b;
			if (frm565) {   // (MAME s3c24xx_get_color_tft_16)
				r = (int)((p >> 11) & 0x1f) << 3;
				g = (int)((p >> 5) & 0x3f) << 2;
				b = (int)(p & 0x1f) << 3;
			} else {
				const int i = (int)((p >> 1) & 1) << 2;
				r = ((int)((p >> 11) & 0x1f) << 3) | i;
				g = ((int)((p >> 6) & 0x1f) << 3) | i;
				b = ((int)((p >> 1) & 0x1f) << 3) | i;
			}
			if (rbx_video.out_bpp == 4)
				((uint32_t *)o)[x] = rbx_video.out_color(r, g, b);
			else
				((uint16_t *)o)[x] = (uint16_t)rbx_video.out_color(r, g, b);
		}
	}
	rbx_video.out_done = 1;
}

// ---- frame ----
static void gh_reset(void)
{
	rbx_aux_kick();
	rbx_aux_sync();
	s_qq_n = 0;
	s_qq_lines = 0;
	memset(&s_st, 0, sizeof(s_st));
	arm7_jit_reset();
	arm7_reset(s_arm);
	i2cmem_reset(&s_eeprom);
	s3c2410_reset(&s_soc, CPU_CLOCK);   // (the NAND auto boot: the steppingstone filled)
	qs1000_reset(&s_qs);
	qs1000_set_irq(&s_qs, 0);
}

static void gh_exit(void);

static int gh_init(const rbx_game *g)
{
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	s_spd_pc1 = s_spd_pc2 = 0;
	s_spin20 = getenv("GH_SPIN20") != NULL;
	if (!strcmp(init, "bballoon")) { s_spd_pc1 = 0x3001c0e4; s_spd_pc2 = 0x3001c0d8; }
	else if (!strcmp(init, "hapytour")) { s_spd_pc1 = 0x3002b580; s_spd_pc2 = 0x3002b550; }
	if (getenv("GH_NOSPD"))
		s_spd_pc1 = s_spd_pc2 = 0;

	uint32_t qsize;
	s_flash = rbx_region("flash", &s_flash_size);
	s_qcpu = rbx_region("qs1000:cpu", &s_qcpu_size);
	uint8_t *q = rbx_region("qs1000", &qsize);
	if (!s_flash || !s_qcpu || !q)
		return -1;
	s_arm = (arm7_t *)calloc(1, sizeof(arm7_t));
	s_sdram = (uint8_t *)calloc(1, SDRAM_SIZE);
	s_snap = (uint16_t *)calloc(2 * VIS_W * VIS_H, 2);
	for (int k = 0; k < 2; k++) {
		s_snap_src[k] = s_snap ? s_snap + (size_t)k * VIS_W * VIS_H : NULL;
		s_snap_pitch[k] = VIS_W;
	}
	if (!s_arm || !s_sdram || !s_snap || s3c2410_init(&s_soc, NULL, SOC_CLOCK)) {
		rbx_fail("%s: out of memory", g->set);
		gh_exit();
		return -1;
	}
	s_soc.prof_cpu = GH_PA_CPU;   // (the profile's areas: the CPU's run, its I/O, the LCD's frame read)
	s_soc.prof_dev = GH_PA_MAIN;
	s_soc.prof_lcd = GH_PA_LCD;
	arm7_init(s_arm);
	s_arm->arch5 = 1;     // (MAME ARM9: archRev 5, T | E)
	s_arm->arm9 = 1;
	s_arm->jit = 1;       // (ReBOX: the SDRAM's code translated on ARM hosts, its pages' writes watched: arm7_mmu.inc)
	s_arm->copro_id = 0x41059000u;   // (ARM_COPRO_ID_MFR_ARM | ARM_COPRO_ID_ARCH_V5TE | ARM_COPRO_ID_PART_GENERICARM9)
	s_arm->idle_skip = getenv("GH_IDLE") != NULL;
	if (!strcmp(init, "bballoon") && (!getenv("GH_NOFADE") || !getenv("GH_NOSET"))) {
		s_arm->fast_pc = getenv("GH_NOFADE") ? SET_PC : FADE_PC;
		s_arm->fast_pc2 = getenv("GH_NOSET") ? FADE_PC : SET_PC;
		s_arm->fast_fn = bb_fast;
	} else if (!strcmp(init, "hapytour") && !getenv("GH_NOCOPY")) {
		s_arm->fast_pc = s_arm->fast_pc2 = COPY_PC;
		s_arm->fast_fn = copy_run;
	}
	s_arm->read32 = bus_r32;
	s_arm->read16 = bus_r16;
	s_arm->read8 = bus_r8;
	s_arm->write32 = bus_w32;
	s_arm->write16 = bus_w16;
	s_arm->write8 = bus_w8;
	s_arm->user = NULL;
	if (arm7_map(s_arm, SDRAM_BASE, SDRAM_BASE + SDRAM_SIZE - 1, s_sdram, 1)) {
		rbx_fail("%s: ARM map", g->set);
		gh_exit();
		return -1;
	}
	s_soc.cpu = s_arm;
	s_soc.sdram = s_sdram;
	s_soc.sdram_base = SDRAM_BASE;
	s_soc.sdram_size = SDRAM_SIZE;
	s_soc.bus_r8 = soc_r8;
	s_soc.bus_r16 = soc_r16;
	s_soc.bus_r32 = soc_r32;
	s_soc.bus_w8 = bus_w8;
	s_soc.bus_w16 = bus_w16;
	s_soc.bus_w32 = bus_w32;
	s_soc.pin_r = core_pin_r;
	s_soc.port_r = gpio_port_r;
	s_soc.port_w = gpio_port_w;
	s_soc.scl_w = eep_scl_w;
	s_soc.sda_r = eep_sda_r;
	s_soc.sda_w = eep_sda_w;
	s_soc.nand_command_w = nand_command_w;
	s_soc.nand_address_w = nand_address_w;
	s_soc.nand_data_r = nand_data_r;

	i2cmem_init(&s_eeprom, 0, 16, 0x800);   // I2C_24C16
	i2cmem_nv_load(&s_eeprom, g->set);
	qs1000_init(&s_qs, QS_CLOCK, s_qcpu, s_qcpu_size, q, qsize);
	s_qs.p1_in = qs_p1_in;
	s_qs.p3_out = qs_p3_out;
	s_qs.xdata_r = qs_xdata_r;
	// (the program waits by scanning its 16 channels, a round of ~500 machine cycles, longer than a line's 127: the
	// rounds taken across the lines (exact); P0 / P2 lead nowhere outside, the scan writes P2 and reads the RAM)
	s_qs.cpu.orb_slices = 1;
	s_qs.cpu.port_local = 0x05;
	s_qs.cpu.xdata_r_pure = 1;   // (its RAM below 0x100, the program ROM's bank above: the bank set through P3)
	s_port[0] = rbx_port_find("10000000");
	s_port[1] = rbx_port_find("10100000");
	s_port[2] = rbx_port_find("10200000");

	if (rbx_video_setup(VIS_W, VIS_H, 1) || rbx_audio_setup_stereo(QS_CLOCK / QS1000_RATE_DIV)) {
		gh_exit();
		return -1;
	}
	rbx_video_set_depth(2);
	rbx_prof_name(RBX_PA_DRV, s_pa_names, GH_PA_END - RBX_PA_DRV);
	s_qq_w = s_qq_r = 0;
	s_qq_n = s_qq_lines = 0;
	rbx_aux_set_by_render(1);   // (CPU2 on the Vita, beside the light render thread: CPU1 has the sound output)
	rbx_aux_set_job(qq_job);
	// (a job every 8 lines, ~0.5 ms apart: the worker looks for the next one this long before sleeping, a sleep's
	// wake-up being ~0.1 ms on the Vita — the device's frames that waited ~7 ms for it with ~4 ms of its work a frame)
	rbx_aux_set_spin(600);
	s_spins = 0;
	gh_reset();
	return 0;
}

static void gh_exit(void)
{
	rbx_aux_set_job(NULL);
	i2cmem_nv_save(&s_eeprom);
	if (getenv("GH_STAT"))
		rbx_log("ghosteo: %u fade pixels (%u calls), %u copy rounds, %u set rounds, %llu speedup spins, %u MMU flushes, %u idle skips, %lld cycles", s_fade_px, s_fade_calls, s_copy_rounds, s_set_rounds, (unsigned long long)s_spins, s_arm ? (unsigned)s_arm->mmu_gen : 0u, s_arm ? (unsigned)s_arm->idle_hits : 0u, s_arm ? (long long)s_arm->total_cycles : 0LL);
	if (s_arm)
		arm7_exit(s_arm);
	s3c2410_exit(&s_soc);
	free(s_arm);
	free(s_sdram);
	free(s_snap);
	free(s_lut);
	s_lut = NULL;
	s_lut_mode = -1;
	s_arm = NULL;
	s_sdram = NULL;
	s_snap = NULL;
	s_snap_src[0] = s_snap_src[1] = NULL;
}

// every 300 frames (on the Vita; GH_STAT elsewhere): the CPU's ways out of the translated code, for the device's log
static void stat_line(void)
{
	static int on = -1;
	static unsigned frames;
	static uint64_t spins0;
	static uint32_t gen0;
	static int64_t cyc0;
	if (on < 0) {
#ifdef __vita__
		on = 1;
#else
		on = getenv("GH_STAT") != NULL;
#endif
	}
	if (!on || ++frames < 300)
		return;
	frames = 0;
	uint32_t builds, us;
	arm7_jit_stats(&builds, &us);
	uint32_t n[A7C_N];
	memcpy(n, arm7_count, sizeof(n));
	memset(arm7_count, 0, sizeof(arm7_count));
	rbx_log("ghosteo 300f: cycles %lld disp %u noblk %u notrun %u interp %u jinterp %u ind %u (none %u) slow %u (no page %u) walk %u drop %u builds %u (%u us) spins %u flush %u qs %u us (frame max %u)",
	        (long long)(s_arm->total_cycles - cyc0), n[A7C_DISP], n[A7C_NOBLK], n[A7C_NOTRUN], n[A7C_INTERP], n[A7C_JINTERP],
	        n[A7C_IND], n[A7C_INDNO], n[A7C_SLOW], n[A7C_NOPAGE], n[A7C_WALK], n[A7C_DROP], builds, us,
	        (unsigned)(s_spins - spins0), (unsigned)(s_arm->mmu_gen - gen0), s_qq_us, s_qq_max);
	cyc0 = s_arm->total_cycles;
	s_qq_us = s_qq_prev = s_qq_max = 0;
	spins0 = s_spins;
	gen0 = s_arm->mmu_gen;
}

static void gh_frame(void)
{
	// one frame: from this VBLANK start to the next (the LCD's frame period), the sound in LINES steps
	const int64_t vb0 = s_soc.st.vblank_start_ps;
	const int64_t fp = s_soc.st.frame_ps;
	// (line i's end vb0 + fp * (i + 1) / LINES, stepped: fp / LINES and its remainder; a quotient in ps past 2^31 is
	// a 64-bit division call on the Vita)
	const int64_t lq = fp / LINES, lr = fp - lq * LINES;
	int64_t end = vb0, rem = 0;
	for (int i = 0; i < LINES; i++) {
		end += lq;
		rem += lr;
		if (rem >= LINES) {
			end++;
			rem -= LINES;
		}
		rbx_prof_set(GH_PA_MAIN);
		s3c2410_run_to(&s_soc, end);
		rbx_prof_set(GH_PA_SND);
		snd_line();
		if (s_soc.st.vblank_start_ps != vb0)
			break;
	}
	rbx_prof_set(GH_PA_MAIN);
	while (s_soc.st.vblank_start_ps == vb0)   // (the frame period lengthened inside the frame)
		s3c2410_run_to(&s_soc, s3c2410_next_vblank(&s_soc));
	rbx_prof_set(GH_PA_SND);
	qq_drain();
	if (s_qq_us - s_qq_prev > s_qq_max)
		s_qq_max = s_qq_us - s_qq_prev;
	s_qq_prev = s_qq_us;
	rbx_prof_set(GH_PA_CAPTURE);
	vblank_capture();
	rbx_prof_set(RBX_PA_DRIVER);
	stat_line();
}

static int gh_state(void *ctx, int load)
{
	rbx_aux_kick();
	rbx_aux_sync();
	int rc = rbx_state_io(ctx, "arm", s_arm, ARM7_STATE_SIZE) || rbx_state_io(ctx, "sdram", s_sdram, SDRAM_SIZE) ||
	         s3c2410_state(&s_soc, ctx, load) || i2cmem_state(&s_eeprom, ctx, "eeprom") ||
	         rbx_state_io(ctx, "misc", &s_st, sizeof(s_st)) || qs1000_state(&s_qs, ctx, load);
	if (rc)
		return -1;
	if (load) {
		arm7_jit_reset();
		arm7_post_load(s_arm);
		s_soc.poll_q = 0;
	}
	return 0;
}

static int gh_save(void *ctx) { return gh_state(ctx, 0); }
static int gh_load(void *ctx) { return gh_state(ctx, 1); }
// (the "bballoon" machine: BnB Arcade and Happy Tour; touryuu's mahjong machine is left out. Hidden 12-07 until it ran
// at 60 fps on the Vita, listed again for 1.1.0)
static int gh_supported(const char *machine) { return !strncmp(machine, "bballoon", 8); }

const rbx_driver rbx_drv_ghosteo = { "Eolith Ghost", gh_init, gh_exit, gh_reset, gh_frame, gh_save, gh_load,
                                     gh_supported, gh_render, NULL };
