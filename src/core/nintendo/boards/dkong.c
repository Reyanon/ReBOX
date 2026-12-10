/*  Nintendo Donkey Kong hardware: Radar Scope, Donkey Kong, Donkey Kong Jr., Donkey Kong 3 and their bootlegs, hacks
    and conversions (Pest Place, Epos' Drakton and Street Heat, Braze Technologies' high score kits). Ported from MAME
    0.289 src/mame/nintendo/dkong.cpp, dkong_v.cpp, dkong_a.cpp (BSD-3-Clause, copyright-holders: Couriersud), with
    the i8257 (src/devices/machine/i8257.cpp, BSD-3-Clause, Curt Coder, Carl), the Z80 DMA (z80dma.cpp, BSD-3-Clause,
    Couriersud), the 74xx latches (latch8.cpp, BSD-3-Clause, Couriersud) and MAME's resistor network colours
    (src/emu/video/resnet.cpp, BSD-3-Clause, Couriersud).
    A Z80 at 3.072 MHz (Donkey Kong 3: 4 MHz) with an NMI at vblank, the sprites copied by the i8257 (Donkey Kong 3: the
    Z80 DMA). A 32 x 32 tilemap of 8 x 8 tiles (2 bpp, colour by PROM per column group) and 16 x 16 sprites, 16 a line
    (the line buffer of the hardware: drawn a line at a time as MAME's partial updates), 256 x 224 at 60.6 Hz.
    Radar Scope's analog background (the blue level, the grid and the stars from its timing PROM) as MAME computes it.
    Sound: an i8035 (MB8884) playing tunes into a DAC, and the discrete effects (sound/dkong_snd.c); Donkey Kong 3: two
    RP2A03 (m6502 without decimal mode + nes_apu); Jammin' (prototype): a YM2151, no sound CPU.
    The Seatongrove / Senko S2650 conversions (Hunchback, Herbie, Hero, Super Bike, Eight Ball Action, Shooting Gallery,
    Special Forces): a 2650 (cpu/s2650) at 1.536 MHz on the same board, its map the Donkey Kong one moved to 0x1000 (the
    i8257's addresses through the "user1" PROM), the protections on its ports and its FO line; Special Forces: no
    sound CPU, an SN76496 on the 2650's data port (sound/sn76496). Shooting Gallery's extra speech board (MAME: not
    hooked up) is not emulated.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../cheat_cpu.h"
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mcs48/mcs48.h"
#include "../../cpu/m6502/m6502.h"
#include "../../cpu/s2650/s2650.h"
#include "../../machine/eepromser.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/sn76496.h"
#include "../../video/gfxlayout.h"
#include "../sound/nes_apu.h"
#include "../sound/dkong_snd.h"

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK_1H 3072000         // 61.44 MHz / 5 / 4
#define DK3_CLOCK 4000000        // XTAL(8'000'000) / 2
#define MCU_LINE 25              // the i8035 at 6 MHz: 400000 machine cycles a second, 25 a line
#define APU_CLOCK 1789773        // NTSC_APU_CLOCK
#define APU_DIV 8
#define HTOTAL 384
#define VTOTAL 264
#define VBSTART 240
#define VBEND 16
#define VIS_H 224
#define LINE_HZ 16000            // 6.144 MHz / 384
#define FPS_MHZ 60606            // 16000 / 264
#define SLICES 3                 // a line in three parts: one 48 kHz sound sample each

enum { HW_TKG04, HW_TRS01, HW_TRS02 };
enum { MAP_DK, MAP_JR, MAP_DK3, MAP_JAM };
enum { AUD_DK, AUD_RS, AUD_RS1, AUD_JR, AUD_DK3, AUD_JAM };
enum { PAL_DK2B, PAL_RS, PAL_RS1, PAL_DK3 };

static const char *const s_mnames[] = {
	"radarscp", "radarscp1", "dkong2b", "dk_braze", "dkongjr", "dkj_braze", "ddk_braze", "dkong3", "dkong3b",
	"dk3_braze", "pestplce", "drakton", "drktnjr", "strtheat", "jammin", "herbiedk", "s2650", "spclforc", NULL
};

// ---- configuration ----
static int s_hw, s_map, s_aud, s_pal_kind, s_pest, s_braze, s_ddk, s_epos, s_strtheat, s_custom_const;
// the S2650 conversions: the CPU, the protection kind, the sprite bank bit, no i8035 (spclforc), the SN76496
enum { DK2650_HERBIEDK, DK2650_HUNCHBKD, DK2650_EIGHTACT, DK2650_SHOOTGAL, DK2650_SPCLFORC };
static int s_s26, s_prot, s_sense_inv, s_nomcu, s_spr_mask = 0x40, s_spr_shift = 1;
static s2650_t s_hbcpu;
static sn76496_t s_hsn;
static int32_t *s_snbuf;
static int16_t s_rev_map[256];
static struct { uint8_t loopback, prot_cnt, main_fo, irq; } s_hb;   // (saved)
static uint8_t *s_rom, *s_snd, *s_rp[2], *s_gfx3, *s_gfx4, *s_prom, *s_dec;
static uint32_t s_rom_size, s_snd_size, s_rp_size[2], s_gfx3_len, s_gfx4_len;
static const uint8_t *s_codes;   // the character colour codes (PROM)
static rbx_gfx s_tiles, s_sprites;
static uint32_t s_pal[521];
static int s_port[8];            // IN0, IN1, IN2, DSW0, SERVICE1, DSW1, IN4, IN5
static z80 s_main;
static mcs48 s_mcu;
static m6502_t s_cpu[2];
static nesapu_t s_apu[2];
static eepser_t s_eep;
static dksnd_t s_dks;
static int s_zero;
static uint16_t *s_fb, *s_snapfb;   // 256 x 224 pens
static int32_t *s_mix, *s_apu_buf[2], *s_mix_r;
static int s_mix_n, s_mix_cap, s_apu_cap;
static const uint8_t *s_map_rd[256];

// ---- the discrete sound on the rbx_aux worker ----
// The board's side queues the netlist's input changes and its samples in order; the worker's job runs them (the same
// calls in the same order as the serial way: the same samples), each sample into s_mix at its index. The frame's end
// syncs before it hands s_mix out; a state save / load, a reset and the exit sync first
#define DQ_RING 2048
#define DQ_STEP 0u          // (the sample at index v)
#define DQ_INPUT 1u         // (input v >> 8, bit v & 1)
#define DQ_DAC 2u           // (the DAC's byte v)
static uint32_t s_dq[DQ_RING];
static unsigned s_dq_head, s_dq_tail;   // (the board's side, the worker's)
static int s_dq_on;                     // (the job set: not the Donkey Kong 3 / Jamming boards)
static void dq_job(void)
{
	unsigned t = s_dq_tail;
	const unsigned h = __atomic_load_n(&s_dq_head, __ATOMIC_ACQUIRE);
	while (t != h) {
		const uint32_t e = s_dq[t % DQ_RING], v = e & 0x3fffffffu;
		switch (e >> 30) {
		case DQ_STEP: s_mix[v] = dksnd_step(&s_dks); break;
		case DQ_INPUT: dksnd_input(&s_dks, (int)(v >> 8), (int)(v & 1)); break;
		default: dksnd_dac(&s_dks, (uint8_t)v); break;
		}
		t++;
		__atomic_store_n(&s_dq_tail, t, __ATOMIC_RELEASE);
	}
}
static void dq_push(uint32_t kind, uint32_t v)
{
	if (s_dq_head - __atomic_load_n(&s_dq_tail, __ATOMIC_ACQUIRE) >= DQ_RING) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
	s_dq[s_dq_head % DQ_RING] = kind << 30 | v;
	__atomic_store_n(&s_dq_head, s_dq_head + 1, __ATOMIC_RELEASE);
	if (!s_dq_on)   // (no job: run at once)
		dq_job();
}
static void snd_input(int input, int bit) { dq_push(DQ_INPUT, (uint32_t)input << 8 | (bit ? 1u : 0u)); }
static void snd_dac(uint8_t v) { dq_push(DQ_DAC, v); }
static void dq_sync(void)
{
	if (s_dq_on) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
}

static struct dk_state {
	uint8_t ram[0x1000], spr[0x400], vram[0x400];
	uint8_t snd_ram[2][0x800];
	uint8_t l3d, l6h, lvp2, l4h, l5h, dk3_latch[3];
	uint8_t gfx_bank, palette_bank, sprite_bank, flip, grid_on, grid_col, nmi_mask, nmi_line, dma_latch, snd_irq;
	uint8_t dk3_reset, braze_bank, epos_bank;
	int8_t decrypt_counter;
	// the i8257
	uint16_t ch_addr[4], ch_count[4];
	uint8_t ch_mode[4], dma_mode, dma_status, dma_msb, dma_request, dma_last, dma_pending;
	// the Z80 DMA
	uint8_t zregs[7][8], zfollow[8], znum_follow, zcur_follow, zread_cur, zstatus, zrdy, zforce_ready, zreset_ptr;
	uint8_t zseq, zlatch;
	uint16_t zaddr_a, zaddr_b, zcount, zbyte_counter;
	// Radar Scope's background
	double cv1, cv2, vg1, vg2, vg3, cv3, cv4, vc17;
	int32_t counter, pixelcnt;
	uint8_t sig30hz, lfsr_5i, grid_sig, rflip_sig, star_ff, blue_level;
	uint32_t rand_seed;
	uint8_t jam_ram[0x100];   // (Jammin' 0x5000-0x50ff)
	uint8_t rs_started;   // (MAME's scanline timer starts at line 0, after the first vblank)
	// timing
	int32_t line;
	uint64_t main_end;           // (the main CPU's next slice end, in its clocks since reset)
	int64_t mcu_cyc;             // (the i8035's machine cycles since reset)
	uint64_t apu_frac;
	uint32_t slice_frac;
	uint8_t state_end;
} b;

static struct { uint8_t bg[HTOTAL]; } s_rs;   // (the current line's background: computed then drawn at once)

static void main_w(void *u, uint16_t a, uint8_t v);
static uint8_t main_r(void *u, uint16_t a);
static uint8_t hb_dma_r(uint16_t off);
static void hb_dma_w(uint16_t off, uint8_t v);

// the main CPU's time in CLOCK_1H clocks (the 2650 at half of it)
static uint64_t main_now(void) { return s_s26 ? (uint64_t)s_hbcpu.cycles * 2 : (uint64_t)s_main.cyc; }

// ---- latches (latch8) ----
static inline int bit(uint8_t v, int n) { return (v >> n) & 1; }

static void l6h_bit(int n, int d)   // ls259.6h bit0_w: the sound signals
{
	const uint8_t old = b.l6h;
	b.l6h = (uint8_t)((b.l6h & ~(1 << n)) | (d << n));
	if (old == b.l6h || s_aud == AUD_DK3)
		return;
	switch (n) {
	case 0: snd_input(DKS_S0, d); break;
	case 1: snd_input(DKS_S1, d); break;
	case 2: snd_input(DKS_S2, d); break;
	case 6: if (s_aud != AUD_JR) snd_input(DKS_S6, d); break;
	case 7: snd_input(DKS_S7, d); break;
	}
}

static uint8_t vp2_read(void)   // the i8035's port 2 (virtual_p2)
{
	uint8_t r = b.lvp2;
	if (s_aud == AUD_JR) {
		r = (uint8_t)((r & ~0x70) | bit(b.l4h, 1) << 6 | bit(b.l6h, 3) << 5 | bit(b.l6h, 6) << 4);
		return r ^ 0x70;
	}
	r = (uint8_t)((r & ~0x20) | bit(b.l6h, 3) << 5);
	return r ^ 0x20;
}
static void vp2_write(uint8_t v)
{
	const uint8_t old = b.lvp2;
	b.lvp2 = v;
	if ((old ^ v) & 0x80)
		snd_input(DKS_DISCH, v >> 7);
}

// ---- the i8035 ----
static uint8_t tune_r(uint8_t offset)
{
	const uint8_t page = vp2_read() & 0x47;
	if (page & 0x40)
		return (uint8_t)(((b.l3d & 0x0f) ^ 0x0f) & 0x0f);   // (ls175.3d: mask 0xf0, xor 0x0f; voice status 0)
	const uint32_t a = 0x1000u + (page & 7) * 256u + offset;
	return a < s_snd_size ? s_snd[a] : 0;
}
static uint8_t mcu_port_r(void *u, int port)
{
	(void)u;
	if (port == 1)
		return s_aud == AUD_RS1 ? (uint8_t)((bit(b.l6h, 3) << 7) ^ 0x80) : 0xff;   // (virtual_p1: status 0)
	return s_aud == AUD_RS1 ? 0 : vp2_read();
}
static void mcu_port_w(void *u, int port, uint8_t v)
{
	(void)u;
	if (port == 1) {
		if (s_aud != AUD_RS1)
			snd_dac(v);
		return;   // (Radar Scope TRS01: the M58817 speech commands, not emulated)
	}
	vp2_write(v);
}
static int mcu_test_r(void *u, int t)
{
	(void)u;
	return t ? !bit(b.l6h, 4) : !bit(b.l6h, 5);
}
static uint8_t mcu_bus_r(void *u)
{
	(void)u;
	return s_aud == AUD_JR ? 0xff : tune_r(0);
}
static uint8_t mcu_ext_r(void *u, uint8_t a)
{
	(void)u;
	if (s_aud == AUD_JR)
		return (uint8_t)(b.l3d & 0x1f);   // (ls174.3d: mask 0xe0)
	if (s_aud == AUD_RS1)
		return (uint8_t)((b.l3d & 0x0f) ^ 0x0f);
	return tune_r(a);
}
static void mcu_ext_w(void *u, uint8_t a, uint8_t v)
{
	(void)u;
	(void)a;
	if (s_aud == AUD_RS1)
		snd_dac(v);
}

// ---- the i8257 (dkong_state::p8257_*, reverse_rw mode) ----
static int dma_next_channel(void)
{
	int prio[4] = { 0, 1, 2, 3 };
	if (b.dma_mode & 0x10) {   // (rotating priority)
		int last = b.dma_last;
		for (int ch = 3; ch >= 0; ch--) {
			prio[ch] = last;
			if (--last < 0)
				last = 3;
		}
	}
	for (int i = 0; i < 4; i++) {
		const int ch = prio[i];
		if (((b.dma_request >> ch) & 1) && ((b.dma_mode >> ch) & 1)) {
			b.dma_last = (uint8_t)ch;
			return ch;
		}
	}
	return -1;
}
static void dma_run(void)   // the transfers while a request is active: the Z80 held off the bus meanwhile
{
	b.dma_pending = 0;
	int ch = dma_next_channel(), n = 0;
	if (ch < 0)
		return;
	uint8_t temp = 0;
	while (ch >= 0 && n < 0x10000) {
		const int mode = b.ch_mode[ch];
		const uint16_t addr = b.ch_addr[ch];
		if (mode == 1)            // (verify/write: I/O to memory)
			temp = ch == 1 ? b.dma_latch : 0;
		else if (mode == 2)       // (read: memory to I/O)
			temp = s_s26 ? hb_dma_r(addr) : main_r(NULL, addr);
		int tc = b.ch_count[ch] == 0;
		if (mode == 1) {
			if (s_s26)
				hb_dma_w(addr, temp);
			else
				main_w(NULL, addr, temp);
		}
		else if (mode == 2 && ch == 0)
			b.dma_latch = temp;
		if (tc) {   // (advance with TC)
			b.dma_status |= (uint8_t)(1 << ch);
			const int al = (b.dma_mode & 0x80) && ch == 2;
			if (al) {
				b.ch_addr[2] = b.ch_addr[3];
				b.ch_count[2] = b.ch_count[3];
				b.ch_mode[2] = b.ch_mode[3];
			} else if (b.dma_mode & 0x40)
				b.dma_mode &= (uint8_t)~(1 << ch);
			if (!al) {
				b.ch_count[ch] = (uint16_t)((b.ch_count[ch] - 1) & 0x3fff);
				b.ch_addr[ch]++;
			}
		} else {
			b.ch_count[ch] = (uint16_t)((b.ch_count[ch] - 1) & 0x3fff);
			b.ch_addr[ch]++;
		}
		n++;
		ch = dma_next_channel();
	}
	// the 8257's S1-S4 a byte; the Z80 back on the bus at the scheduler's next timeslice (MAME's 1/60000 s quantum
	// from the start of each scanline's timer: 51.2 clocks)
	const uint64_t end = main_now() + (uint64_t)(4 * n + 2);
	const uint64_t line0 = end / 192 * 192, in = (end - line0) * 5;
	const uint64_t k = (in + 255) / 256;
	const uint64_t back = k >= 4 ? line0 + 192 : line0 + (k * 256 + 4) / 5;
	if (s_s26)   // (the 2650 halted by HRQ: its clocks are half the board's)
		s_hbcpu.cycles = (int64_t)((back + 1) / 2);
	else
		s_main.cyc = (unsigned long)back;
}
static uint8_t dma_reg_r(int offset)
{
	uint8_t data = 0;
	if (!(offset & 8)) {
		const int ch = (offset >> 1) & 3;
		if (!(offset & 1))
			data = (uint8_t)(b.dma_msb ? b.ch_addr[ch] >> 8 : b.ch_addr[ch]);
		else if (b.dma_msb) {
			data = (uint8_t)(b.ch_count[ch] >> 8);
			if (b.ch_mode[ch])
				data |= b.ch_mode[ch] == 1 ? 0x80 : 0x40;
		} else
			data = (uint8_t)b.ch_count[ch];
		b.dma_msb ^= 1;
	} else if (offset == 8) {
		data = b.dma_status;
		b.dma_status &= 0xf0;
	}
	return data;
}
static void dma_reg_w(int offset, uint8_t data)
{
	if (!(offset & 8)) {
		const int ch = (offset >> 1) & 3;
		const int al = (b.dma_mode & 0x80) && ch == 2;
		if (!(offset & 1)) {
			if (b.dma_msb)
				b.ch_addr[ch] = (uint16_t)(data << 8 | (b.ch_addr[ch] & 0xff));
			else
				b.ch_addr[ch] = (uint16_t)((b.ch_addr[ch] & 0xff00) | data);
			if (al)
				b.ch_addr[3] = b.ch_addr[2];
		} else {
			if (b.dma_msb) {
				b.ch_count[ch] = (uint16_t)((data & 0x3f) << 8 | (b.ch_count[ch] & 0xff));
				uint8_t m = data >> 6;
				if (m)
					m = m == 1 ? 2 : 1;   // (set_reverse_rw_mode)
				b.ch_mode[ch] = m;
				if (al) {
					b.ch_count[3] = (uint16_t)((data & 0x3f) << 8 | (b.ch_count[3] & 0xff));
					b.ch_mode[3] = b.ch_mode[2];
				}
			} else {
				b.ch_count[ch] = (uint16_t)((b.ch_count[ch] & 0xff00) | data);
				if (al)
					b.ch_count[3] = (uint16_t)((b.ch_count[3] & 0xff00) | data);
			}
		}
		b.dma_msb ^= 1;
	} else if (offset == 8)
		b.dma_mode = data;
	if (b.dma_mode & b.dma_request & 0x0f) {
		b.dma_pending = 1;
		z80_break = 1;
		s_hbcpu.target = s_hbcpu.cycles;
	}
}

// ---- the Z80 DMA (Donkey Kong 3) ----
#define ZR(n, i) b.zregs[n][i]
#define ZWR(n) ZR(n, 0)
enum { ZSEQ_IDLE, ZSEQ_WAIT_READY };
static int zdma_ready(void) { return b.zforce_ready || b.zrdy == ((ZWR(5) >> 3) & 1); }
static void zdma_check(void)   // (clock_w: the whole block at once when ready, the Z80 off the bus meanwhile)
{
	if (b.zseq != ZSEQ_WAIT_READY || !zdma_ready())
		return;
	const int a_src = (ZWR(0) >> 2) & 1, mode = ZWR(0) & 3;
	const int a_inc = ZWR(1) & 0x10, b_inc = ZWR(2) & 0x10;
	const int a_fixed = ((ZWR(1) >> 4) & 2) == 2, b_fixed = ((ZWR(2) >> 4) & 2) == 2;
	const int a_mem = !((ZWR(1) >> 3) & 1), b_mem = !((ZWR(2) >> 3) & 1);
	int n = 0;
	for (;;) {
		const int final = b.zcount && b.zbyte_counter == b.zcount;
		if (mode >= 1 && mode <= 3) {
			const uint16_t sa = a_src ? b.zaddr_a : b.zaddr_b;
			b.zlatch = (a_src ? a_mem : b_mem) ? main_r(NULL, sa) : 0;
			if (mode != 2) {   // (transfer; search compares only)
				const uint16_t da = a_src ? b.zaddr_b : b.zaddr_a;
				if (a_src ? b_mem : a_mem)
					main_w(NULL, da, b.zlatch);
			}
		}
		b.zaddr_a = (uint16_t)(b.zaddr_a + (a_fixed ? 0 : a_inc ? 1 : -1));
		b.zaddr_b = (uint16_t)(b.zaddr_b + (b_fixed ? 0 : b_inc ? 1 : -1));
		b.zbyte_counter++;
		n++;
		if (final || n >= 0x10000 || !zdma_ready())
			break;
	}
	// (SEQ_FINISH)
	b.zseq = ZSEQ_IDLE;
	b.zstatus = (uint8_t)(0x09 | (!zdma_ready()) << 1 | (mode == 1 ? 0x10 : 0));
	if ((ZWR(5) >> 5) & 1) {   // (auto restart)
		b.zaddr_a = (uint16_t)(ZR(0, 2) << 8 | ZR(0, 1));
		b.zaddr_b = (uint16_t)(ZR(4, 2) << 8 | ZR(4, 1));
		b.zcount = (uint16_t)(ZR(0, 4) << 8 | ZR(0, 3));
		b.zbyte_counter = 0;
		b.zstatus |= 0x30;
		b.zseq = ZSEQ_WAIT_READY;
	}
	// (3 clocks to take the bus, 8 a byte, at 3.072 MHz; the Z80 at 4 MHz waits)
	s_main.cyc += (unsigned long)(((3 + 8 * n) * (uint64_t)DK3_CLOCK + CLOCK_1H - 1) / CLOCK_1H);
}
static uint8_t zdma_read(void)
{
	uint8_t res = 0;
	switch (b.zread_cur) {
	case 0: res = b.zstatus; break;
	case 1: res = (uint8_t)b.zbyte_counter; break;
	case 2: res = (uint8_t)(b.zbyte_counter >> 8); break;
	case 3: res = (uint8_t)b.zaddr_a; break;
	case 4: res = (uint8_t)(b.zaddr_a >> 8); break;
	case 5: res = (uint8_t)b.zaddr_b; break;
	case 6: res = (uint8_t)(b.zaddr_b >> 8); break;
	}
	const uint8_t mask = ZR(6, 1);
	if (mask & (mask - 1)) {
		int rr = (b.zread_cur + 1) & 7;
		while (!((mask >> rr) & 1))
			rr = (rr + 1) & 7;
		b.zread_cur = (uint8_t)rr;
	}
	return res;
}
#define ZREG(n, i) ((n) * 8 + (i))
static void zdma_write(uint8_t data)
{
	if (b.znum_follow == 0) {
		b.zreset_ptr = 0;
		if ((data & 0x87) == 0) {
			ZWR(2) = data;
			if (data & 0x40) b.zfollow[b.znum_follow++] = ZREG(2, 1);
		} else if ((data & 0x87) == 0x04) {
			ZWR(1) = data;
			if (data & 0x40) b.zfollow[b.znum_follow++] = ZREG(1, 1);
		} else if ((data & 0x80) == 0) {
			ZWR(0) = data;
			if (data & 0x08) b.zfollow[b.znum_follow++] = ZREG(0, 1);
			if (data & 0x10) b.zfollow[b.znum_follow++] = ZREG(0, 2);
			if (data & 0x20) b.zfollow[b.znum_follow++] = ZREG(0, 3);
			if (data & 0x40) b.zfollow[b.znum_follow++] = ZREG(0, 4);
		} else if ((data & 0x83) == 0x80) {
			ZWR(3) = data;
			if (data & 0x08) b.zfollow[b.znum_follow++] = ZREG(3, 1);
			if (data & 0x10) b.zfollow[b.znum_follow++] = ZREG(3, 2);
			if (data & 0x40) b.zseq = ZSEQ_WAIT_READY;
		} else if ((data & 0x83) == 0x81) {
			ZWR(4) = data;
			if (data & 0x04) b.zfollow[b.znum_follow++] = ZREG(4, 1);
			if (data & 0x08) b.zfollow[b.znum_follow++] = ZREG(4, 2);
			if (data & 0x10) b.zfollow[b.znum_follow++] = ZREG(4, 3);
		} else if ((data & 0xc7) == 0x82) {
			ZWR(5) = data;
		} else if ((data & 0x83) == 0x83) {
			ZWR(6) = data;
			switch (data) {
			case 0xbf: ZR(6, 1) = 1; b.zread_cur = 0; break;            // read status byte
			case 0xa3: ZWR(3) &= ~0x20; b.zforce_ready = 0; b.zstatus |= 0x08; break;   // reset and disable interrupts
			case 0xaf: ZWR(3) &= ~0x20; break;                          // disable interrupts
			case 0xa7: {                                                // initiate read sequence
				const uint8_t mask = ZR(6, 1);
				if (mask) {
					int rr = 0;
					while (!((mask >> rr) & 1))
						rr = (rr + 1) & 7;
					b.zread_cur = (uint8_t)rr;
				}
				break;
			}
			case 0xc3:                                                  // reset
				b.zseq = ZSEQ_IDLE;
				b.zforce_ready = 0;
				for (int i = 0; i < 7; i++)
					b.zregs[i][b.zreset_ptr] = 0;
				if (++b.zreset_ptr >= 6)
					b.zreset_ptr = 0;
				b.zstatus = 0x38;
				break;
			case 0xcf:                                                  // load
				b.zforce_ready = 0;
				b.zaddr_a = (uint16_t)(ZR(0, 2) << 8 | ZR(0, 1));
				b.zaddr_b = (uint16_t)(ZR(4, 2) << 8 | ZR(4, 1));
				b.zcount = (uint16_t)(ZR(0, 4) << 8 | ZR(0, 3));
				b.zbyte_counter = 0;
				b.zstatus |= 0x30;
				break;
			case 0x83: b.zseq = ZSEQ_IDLE; break;                       // disable DMA
			case 0x87: b.zseq = ZSEQ_WAIT_READY; break;                 // enable DMA
			case 0xbb: b.zfollow[b.znum_follow++] = ZREG(6, 1); break;  // read mask follows
			case 0xd3:                                                  // continue
				b.zcount = (uint16_t)(ZR(0, 4) << 8 | ZR(0, 3));
				b.zbyte_counter = 0;
				b.zstatus |= 0x30;
				break;
			case 0xc7: ZR(1, 1) = 0; break;
			case 0xcb: ZR(2, 1) = 0; break;
			case 0xb3: b.zforce_ready = 1; break;
			case 0xab: ZWR(3) |= 0x20; break;
			case 0x8b: b.zstatus |= 0x30; break;                        // reinitialize status byte
			default: break;
			}
		}
		b.zcur_follow = 0;
	} else {
		const int nreg = b.zfollow[b.zcur_follow];
		b.zregs[nreg >> 3][nreg & 7] = data;
		b.zcur_follow++;
		if (b.zcur_follow >= b.znum_follow)
			b.znum_follow = 0;
		if (nreg == ZREG(4, 3)) {
			b.znum_follow = 0;
			if (data & 0x08) b.zfollow[b.znum_follow++] = ZREG(4, 5);
			if (data & 0x10) b.zfollow[b.znum_follow++] = ZREG(4, 4);
			b.zcur_follow = 0;
		} else if (b.zfollow[b.znum_follow] == ZREG(6, 1)) {
			const uint8_t mask = ZR(6, 1);
			if (mask) {
				int rr = 0;
				while (!((mask >> rr) & 1))
					rr = (rr + 1) & 7;
				b.zread_cur = (uint8_t)rr;
			}
		}
		if (++b.zreset_ptr >= 6)
			b.zreset_ptr = 0;
	}
}

// ---- the main CPU ----
static void mcu_sync(uint64_t main_cyc)   // the i8035 caught up to the main CPU's time (its writes and reads synchronized)
{
	if (s_aud == AUD_DK3 || s_nomcu)
		return;
	const int64_t n = (int64_t)(main_cyc * MCU_LINE / (CLOCK_1H / LINE_HZ)) - b.mcu_cyc;
	if (n > 0)
		b.mcu_cyc += mcs48_execute(&s_mcu, (int)n);
}
static uint8_t in2_r(void)   // dkong_in2_r
{
	mcu_sync(main_now());
	if (s_custom_const)
		rbx_port_custom(s_port[2], 0x40, 0);
	else
		rbx_port_custom(s_port[2], 0x40, (uint32_t)!bit(b.lvp2, 4));
	uint8_t r = (uint8_t)rbx_port_read(s_port[2]);
	if (s_port[4] >= 0 && (rbx_port_read(s_port[4]) & 1))
		r |= 0x80;
	return r;
}
static uint8_t in_r(int n)
{
	if (s_strtheat && n < 2 && !(rbx_port_read(s_port[3]) & 0x40))   // (the steering wheel)
		return (uint8_t)((rbx_port_read(s_port[n]) & ~3u) | (rbx_port_read(s_port[6 + n]) & 3));
	return (uint8_t)rbx_port_read(s_port[n]);
}

static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *pg = s_map_rd[a >> 8];
	if (pg)
		return pg[a & 0xff];
	if ((s_braze == 1 || s_braze == 3) && a == 0xc000)
		return (uint8_t)eepser_do_read_93cxx(&s_eep, (int64_t)s_main.cyc);
	if (s_braze == 2 && a == 0xc800)
		return (uint8_t)eepser_do_read_93cxx(&s_eep, (int64_t)s_main.cyc);
	if (s_braze && a >= 0x8000)
		return s_braze == 3 ? s_dec[a] : s_dec[b.braze_bank * 0x8000 + (a - 0x8000)];
	if (a >= 0x6000 && a < 0x7000) {
		if (a < 0x6c00 || s_map != MAP_DK)
			return b.ram[a - 0x6000];
		return 0;
	}
	if (a >= 0x7000 && a < 0x7400)
		return b.spr[a - 0x7000];
	if (a >= 0x7400 && a < 0x7800)
		return b.vram[a - 0x7400];
	if (s_map == MAP_JAM) {   // (jammin_map)
		if (a == 0x4000 || a == 0x4001)
			return rbx_ym_read(0, a & 1);
		if (a >= 0x5000 && a < 0x5100)
			return b.jam_ram[a - 0x5000];
		if (a >= 0x7800 && a < 0x7810)
			return dma_reg_r(a & 0x0f);
		switch (a) {
		case 0x7c00: return (uint8_t)rbx_port_read(s_port[0]);
		case 0x7c80: return (uint8_t)rbx_port_read(s_port[1]);
		case 0x7d07: return (uint8_t)rbx_port_read(s_port[2]);
		case 0x7d80: return (uint8_t)rbx_port_read(s_port[3]);
		}
		return 0;
	}
	if (s_map == MAP_DK3) {
		switch (a) {
		case 0x7c00: return (uint8_t)rbx_port_read(s_port[0]);
		case 0x7c80: return (uint8_t)rbx_port_read(s_port[1]);
		case 0x7d00: return (uint8_t)rbx_port_read(s_port[3]);
		case 0x7d80: return (uint8_t)rbx_port_read(s_port[5]);
		}
		return 0;
	}
	if (a >= 0x7800 && a < 0x7810)
		return dma_reg_r(a & 0x0f);
	switch (a) {
	case 0x7c00: return in_r(0);
	case 0x7c80: return in_r(1);
	case 0x7d00: return in2_r();
	case 0x7d80: return (uint8_t)rbx_port_read(s_port[3]);
	}
	return 0;
}

static void palettebank_w(int offset, uint8_t data)
{
	if (data & 1)
		b.palette_bank |= (uint8_t)(1 << offset);
	else
		b.palette_bank &= (uint8_t)~(1 << offset);
}
static void nmi_mask_w(uint8_t data)
{
	b.nmi_mask = data & 1;
	if (!b.nmi_mask)
		b.nmi_line = 0;
}
static void eeprom_w(uint8_t data)
{
	eepser_di_write(&s_eep, data & 1);
	eepser_cs_write(&s_eep, (data & 4) != 0, (int64_t)s_main.cyc);
	eepser_clk_write(&s_eep, (data & 2) != 0, (int64_t)s_main.cyc);
}
static void map_setup(void);
static void braze_a15(int state)   // (bank1 and bank2 both switched)
{
	b.braze_bank = (uint8_t)(state & 1);
	map_setup();
}

static void dk3_reset_w(uint8_t data)
{
	const int rst = !(data & 1);
	if (rst && !b.dk3_reset) {
		b.dk3_reset = 1;
	} else if (!rst && b.dk3_reset) {
		b.dk3_reset = 0;
		for (int i = 0; i < 2; i++) {
			m6502_reset(&s_cpu[i]);
			nesapu_reset(&s_apu[i], s_cpu[i].cycles);
		}
	}
}

static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_map == MAP_JAM && a < 0x6000) {
		if (a == 0x4000 || a == 0x4001)
			rbx_ym_write(0, a & 1, v);
		else if (a >= 0x5000 && a < 0x5100)
			b.jam_ram[a - 0x5000] = v;
		return;
	}
	if (a < 0x6000)
		return;
	if (a < 0x7000) {
		if (a < 0x6c00 || s_map != MAP_DK)
			b.ram[a - 0x6000] = v;
		return;
	}
	if (a < 0x7400) { b.spr[a - 0x7000] = v; return; }
	if (a < 0x7800) { b.vram[a - 0x7400] = v; return; }
	if ((s_braze == 1 || s_braze == 3) && a == 0xc000) { eeprom_w(v); return; }
	if (s_braze == 2) {
		if (a == 0xc800) { eeprom_w(v); return; }
		if (a == 0xe000) { braze_a15(v); return; }
	}
	if (s_map == MAP_JAM) {
		if (a >= 0x7800 && a < 0x7810)
			dma_reg_w(a & 0x0f, v);
		else if (a >= 0x7d82 && a <= 0x7d87)
			goto common;
		return;
	}
	if (s_map == MAP_DK3) {
		switch (a) {
		case 0x7c00: b.dk3_latch[0] = v; break;
		case 0x7c80: b.dk3_latch[1] = v; break;
		case 0x7d00: b.dk3_latch[2] = v; break;
		case 0x7d80: dk3_reset_w(v); break;
		case 0x7e81: b.gfx_bank = (uint8_t)(~v & 1); break;
		case 0x7e82: b.flip = v & 1; break;
		case 0x7e83: b.sprite_bank = v & 1; break;
		case 0x7e84: nmi_mask_w(v); break;
		case 0x7e85: b.zrdy = v & 1; z80_break = 1; break;
		case 0x7e86: case 0x7e87: palettebank_w(a & 1, v); break;
		}
		return;
	}
	if (a < 0x7810) {
		dma_reg_w(a & 0x0f, v);
		return;
	}
	if (a == 0x7c00) {
		mcu_sync(main_now());
		b.l3d = v;
		return;
	}
	if (a >= 0x7c80 && a <= 0x7c87) {
		if (s_map == MAP_JR) {
			if (a == 0x7c80)
				b.gfx_bank = v & 1;
			else
				b.l4h = (uint8_t)((b.l4h & ~(1 << (a & 7))) | (v & 1) << (a & 7));
		} else if (a == 0x7c80)
			b.grid_col = (uint8_t)((v & 7) ^ 7);
		return;
	}
	if (a >= 0x7d00 && a <= 0x7d07) {
		mcu_sync(main_now());
		l6h_bit(a & 7, v & 1);
		return;
	}
common:
	switch (a) {
	case 0x7d80:
		mcu_sync(main_now());
		b.snd_irq = v ? 1 : 0;
		mcs48_set_irq(&s_mcu, b.snd_irq);
		break;
	case 0x7d81:
		if (s_map == MAP_JR) {
			const uint8_t old = b.l5h;
			b.l5h = (uint8_t)((b.l5h & ~2) | (v & 1) << 1);
			if (old != b.l5h)
				snd_input(DKS_S9, v & 1);
		} else
			b.grid_on = v & 1;
		break;
	case 0x7d82: b.flip = v & 1; break;
	case 0x7d83: b.sprite_bank = v & 1; break;
	case 0x7d84: nmi_mask_w(v); break;
	case 0x7d85:   // (P8257 DRQ0 / DRQ1)
		b.dma_request = (uint8_t)((b.dma_request & ~3) | ((v & 1) ? 3 : 0));
		if (b.dma_request & b.dma_mode & 0x0f) {
			b.dma_pending = 1;
			z80_break = 1;
			s_hbcpu.target = s_hbcpu.cycles;
		}
		break;
	case 0x7d86: case 0x7d87: palettebank_w(a & 1, v); break;
	}
}

static uint8_t main_in(z80 *z, uint8_t p)
{
	(void)z;
	if (s_map == MAP_DK3)
		return p == 0 ? zdma_read() : 0;
	if (s_epos) {   // (epos_decrypt_rom: any port read steps the decryption counter)
		if (p & 1) {
			if (--b.decrypt_counter < 0)
				b.decrypt_counter = 0x0f;
		} else
			b.decrypt_counter = (int8_t)((b.decrypt_counter + 1) & 0x0f);
		if (b.decrypt_counter >= 8 && b.decrypt_counter <= 0x0b) {
			b.epos_bank = (uint8_t)(b.decrypt_counter - 8);
			for (int pg = 0; pg < 0x40; pg++)
				s_map_rd[pg] = s_rom + 0x10000 + b.epos_bank * 0x4000 + pg * 256;
		}
		return 0;
	}
	return 0;
}
static void main_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_map == MAP_DK3 && p == 0) {
		zdma_write(v);
		z80_break = 1;
	}
}

// ---- the S2650 conversions (s2650_map, s2650_io_map, s2650_data_map) ----
static uint8_t hb_read(void *c, uint16_t a)
{
	(void)c;
	a &= 0x7fff;
	if (!(a & 0x1000))
		return s_rom[a];
	a &= 0x1fff;
	if (a < 0x1400)
		return b.spr[a & 0x3ff];
	if (a < 0x1480)
		return in_r(0);
	if (a == 0x1480)
		return in_r(1);
	if (a >= 0x1500 && a < 0x1580)
		return in2_r();
	if (a == 0x1580)
		return (uint8_t)rbx_port_read(s_port[3]);
	if (a >= 0x1600 && a < 0x1800)
		return b.ram[a & 0xfff];
	if (a >= 0x1800 && a < 0x1c00)
		return b.vram[a & 0x3ff];
	if (a >= 0x1c00 && a < 0x1f80)
		return b.ram[a & 0xfff];
	if (a >= 0x1f80 && a < 0x1f90)
		return dma_reg_r(a & 0x0f);
	return 0;
}
static void hb_write(void *c, uint16_t a, uint8_t v)
{
	(void)c;
	a &= 0x7fff;
	if (!(a & 0x1000))
		return;
	a &= 0x1fff;
	if (a < 0x1400) {
		b.spr[a & 0x3ff] = v;
		return;
	}
	if (a < 0x1480) {   // (ls175.3d)
		mcu_sync(main_now());
		b.l3d = v;
		return;
	}
	if (a >= 0x1500 && a < 0x1508) {
		mcu_sync(main_now());
		l6h_bit(a & 7, v & 1);
		return;
	}
	if (a >= 0x1600 && a < 0x1800) {
		b.ram[a & 0xfff] = v;
		return;
	}
	if (a >= 0x1800 && a < 0x1c00) {
		b.vram[a & 0x3ff] = v;
		return;
	}
	if (a >= 0x1c00 && a < 0x1f80) {
		b.ram[a & 0xfff] = v;
		return;
	}
	if (a >= 0x1f80 && a < 0x1f90) {
		dma_reg_w(a & 0x0f, v);
		return;
	}
	if (a >= 0x1580 && a < 0x1588 && a != 0x1581 && a != 0x1584)   // (dkong_audio_irq_w, flip, sprite bank, DRQ,
		main_w(NULL, (uint16_t)(0x7d80 + (a & 7)), v);              //  palette bank: as at 0x7d80-0x7d87)
}
static uint8_t hb_dma_r(uint16_t off)   // hb_dma_read_byte
{
	const int bucket = s_rev_map[(off >> 10) & 0x3f];
	if (bucket < 0)
		return 0;
	return hb_read(NULL, (uint16_t)(((bucket << 7) & 0x7c00) | (off & 0x3ff)));
}
static void hb_dma_w(uint16_t off, uint8_t v)
{
	const int bucket = s_rev_map[(off >> 10) & 0x3f];
	if (bucket >= 0)
		hb_write(NULL, (uint16_t)(((bucket << 7) & 0x7c00) | (off & 0x3ff)), v);
}
static void hb_data_w(void *c, int port, uint8_t v)   // (the data port: s2650_data_w, spclforc's SN76496)
{
	(void)c;
	if (port != 1)
		return;
	if (s_prot == DK2650_SPCLFORC)
		sn76496_write(&s_hsn, v);
	else
		s_hb.loopback = v;
}
static uint8_t hb_data_r(void *c, int port) { (void)c; (void)port; return 0; }
static void hb_fo_w(void *c, int state)   // s2650_fo_w
{
	(void)c;
	s_hb.main_fo = (uint8_t)(state != 0);
	if (s_hb.main_fo)
		s_hb.loopback = 0xfb;
}
static uint8_t hb_io_r(void *c, uint8_t port)   // s2650_port0_r, s2650_port1_r
{
	(void)c;
	if (port == 0) {
		switch (s_prot) {
		case DK2650_SHOOTGAL: case DK2650_HUNCHBKD: return s_hb.main_fo ? s_hb.loopback : s_hb.loopback--;
		case DK2650_SPCLFORC: return !s_hb.main_fo ? s_hb.loopback : s_hb.loopback--;
		default: return 0;
		}
	}
	if (port == 1) {
		switch (s_prot) {
		case DK2650_HUNCHBKD: return s_hb.loopback--;
		case DK2650_EIGHTACT: case DK2650_HERBIEDK: return (s_hb.loopback & 0x80) ? s_hb.prot_cnt : ++s_hb.prot_cnt;
		default: return 0;
		}
	}
	return 0;
}
static void hb_io_w(void *c, uint8_t port, uint8_t v) { (void)c; (void)port; (void)v; }
static int hb_sense(void *c)   // (the screen's vblank; herbiedk, spclforc: inverted)
{
	(void)c;
	const int vbl = b.line >= VBSTART || b.line < VBEND;
	return s_sense_inv ? !vbl : vbl;
}
static uint8_t hb_intack(void *c)
{
	(void)c;
	s_hb.irq = 0;
	s2650_set_irq(&s_hbcpu, 0);
	return 0x03;
}
static void hb_setup(void)
{
	s2650_init(&s_hbcpu);
	rbx_cheat_prefer_cpu(&s_hbcpu);   // cheats target the 2650 (herbiedk, hunchbkd ...), not the Z80
	s_hbcpu.read = hb_read;
	s_hbcpu.write = hb_write;
	s_hbcpu.data_r = hb_data_r;
	s_hbcpu.data_w = hb_data_w;
	s_hbcpu.io_r = hb_io_r;
	s_hbcpu.io_w = hb_io_w;
	s_hbcpu.sense = hb_sense;
	s_hbcpu.flag = hb_fo_w;
	s_hbcpu.intack = hb_intack;
	s_hbcpu.ctx = NULL;
	for (int pg = 0; pg < 128; pg++) {
		const int a = pg << 8;
		s_hbcpu.rpage[pg] = NULL;
		if (!(a & 0x1000))
			s_hbcpu.rpage[pg] = s_rom + a;
		else if ((a & 0x1c00) == 0x1000)
			s_hbcpu.rpage[pg] = b.spr + (a & 0x300);
		else if ((a & 0x1e00) == 0x1600 || ((a & 0x1c00) == 0x1c00 && (a & 0x1f00) != 0x1f00))
			s_hbcpu.rpage[pg] = b.ram + (a & 0xf00);
		else if ((a & 0x1c00) == 0x1800)
			s_hbcpu.rpage[pg] = b.vram + (a & 0x300);
	}
}

// ---- the 2A03s (Donkey Kong 3) ----
static uint8_t rp_read(int i, uint16_t a)
{
	if (a >= 0x8000)
		return s_rp[i][0x8000 | (a & 0x1fff)];
	if (a < 0x4000 || a > 0x4017)
		return b.snd_ram[i][a & 0x7ff];
	if (a == 0x4015)
		return nesapu_status_r(&s_apu[i], s_cpu[i].cycles);
	if (a == 0x4016)
		return i ? b.dk3_latch[2] : b.dk3_latch[0];
	if (a == 0x4017)
		return i ? 0 : b.dk3_latch[1];
	return 0;
}
static void rp_write(int i, uint16_t a, uint8_t v)
{
	if (a >= 0x8000)
		return;
	if (a < 0x4000 || a > 0x4017) {
		b.snd_ram[i][a & 0x7ff] = v;
		return;
	}
	{
		b.snd_ram[i][a & 0x7ff] = v;   // (init_dkong3: the bus conflict, the RAM written too)
		if (a <= 0x4013 || a == 0x4015 || a == 0x4017)
			nesapu_write(&s_apu[i], s_cpu[i].cycles, a & 0x1f, v);
	}
}
static uint8_t rp0_r(void *c, uint16_t a) { (void)c; return rp_read(0, a); }
static uint8_t rp1_r(void *c, uint16_t a) { (void)c; return rp_read(1, a); }
static void rp0_w(void *c, uint16_t a, uint8_t v) { (void)c; rp_write(0, a, v); }
static void rp1_w(void *c, uint16_t a, uint8_t v) { (void)c; rp_write(1, a, v); }
static uint8_t apu0_mem(void *c, uint16_t a) { (void)c; return rp_read(0, a); }
static uint8_t apu1_mem(void *c, uint16_t a) { (void)c; return rp_read(1, a); }
static void apu0_irq(void *c, int st) { (void)c; m6502_set_irq(&s_cpu[0], st); }
static void apu1_irq(void *c, int st) { (void)c; m6502_set_irq(&s_cpu[1], st); }

// ---- Radar Scope's background (dkong_v.cpp radarscp_step / radarscp_scanline) ----
static double s_cd4049_a, s_cd4049_b;
static inline double cd4049(double x) { return x > 0 ? exp(-s_cd4049_a * pow(x, s_cd4049_b)) : 1.0; }
#define RC1 (2.2e3 * 22e-6)
#define RC2 (10e3 * 33e-6)
#define RC31 (18e3 * 33e-6)
#define RC32 ((18e3 + 68e3) * 33e-6)
#define RC4 (90e3 * 0.47e-6)
#define RC17 (33e-6 * 1e3 * (0 * 4.7 + 1.0 / (1.0 / 10.0 + 1.0 / 20.0 + 0.0 / 0.3)))
#define RS_DT (1. / 60. / (double)VTOTAL)
#define RS_PERIOD2 (((int64_t)6144000 * (33L * 68L)) / (int32_t)10000000L / 3)
#define RS_BCK 256
#define RS_GRID 512
#define RS_STAR 520

static uint32_t mame_rand(void)
{
	b.rand_seed = 1664525u * b.rand_seed + 1013904223u;
	return (b.rand_seed >> 16) | (b.rand_seed << 16);
}
// (the line's inputs, taken at its start: l6h bit 2, lvp2 bit 5, grid_on, flip; the worker's copy, vq_job)
static struct { uint8_t l6h2, lvp25, grid_on, flip; } s_rsi;
static void radarscp_step(int line_cnt)
{
	double diff;
	if (line_cnt == 0) {
		b.sig30hz = (uint8_t)(1 - b.sig30hz);
		if (b.sig30hz)
			b.lfsr_5i = mame_rand() > 32767 / 2;   // (RAND_MAX of MAME's Windows build)
	}
	b.rflip_sig = (uint8_t)(s_rsi.l6h2 & b.lfsr_5i);
	line_cnt += (256 - 8) + 1;
	if (line_cnt > 511)
		line_cnt -= VTOTAL;
	const int sig = b.rflip_sig ^ ((line_cnt & 0x80) >> 7);
	if (s_hw == HW_TRS01)
		b.rflip_sig = !b.rflip_sig;
	diff = sig ? 0.0 - b.cv1 : 4.8 - b.cv1;
	diff = diff - diff * exp(0.0 - (1.0 / RC1 * RS_DT));
	b.cv1 += diff;
	diff = b.cv1 - b.cv2 - b.vg1;
	diff = diff - diff * exp(0.0 - (1.0 / RC2 * RS_DT));
	b.cv2 += diff;
	for (int j = 1; j <= 11; j++) {
		const double f = (double)j / 100.0;
		b.vg1 = (b.cv1 - b.cv2) * (1 - f) + f * b.vg2;
		b.vg2 = 5 * cd4049(b.vg1 / 5);
	}
	for (int j = 10; j <= 20; j++) {
		const double f = (double)j / 40.0;
		const double vg3i = (1.0 - f) * b.vg2 + f * b.vg3;
		b.vg3 = 5 * cd4049(vg3i / 5);
	}
	diff = b.vg3 - b.vc17;
	diff = diff - diff * exp(0.0 - (1.0 / RC17 * RS_DT));
	b.vc17 += diff;
	double vo = b.vg3 - b.vc17;
	vo = vo + 20.0 / (20.0 + 10.0) * 5;
	b.blue_level = (uint8_t)(int)(vo / 5.0 * 255);
	if (s_rsi.grid_on && s_rsi.lvp25) {
		diff = 0.0 - b.cv3;
		diff = diff - diff * exp(0.0 - (1.0 / RC32 * RS_DT));
	} else {
		diff = 5.0 - b.cv3;
		diff = diff - diff * exp(0.0 - (1.0 / RC31 * RS_DT));
	}
	b.cv3 += diff;
	diff = b.vg2 - 0.8 * b.cv3 - b.cv4;
	diff = diff - diff * exp(0.0 - (1.0 / RC4 * RS_DT));
	b.cv4 += diff;
	b.grid_sig = cd4049(cd4049((b.vg2 - b.cv4) / 5.0)) > 2.4 / 5.0 ? 0 : 1;
	b.pixelcnt += HTOTAL;
	if (b.pixelcnt > RS_PERIOD2) {
		b.star_ff = !b.star_ff;
		b.pixelcnt = (int32_t)(b.pixelcnt - RS_PERIOD2);
	}
}
static void radarscp_scanline(int y)
{
	const uint8_t *table = s_gfx3;
	const int table_len = (int)s_gfx3_len;
	radarscp_step(y);
	if (y <= VBEND || y > VBSTART - 1)
		b.counter = 0;
	const int offset = (s_rsi.flip ^ b.rflip_sig) ? 0x000 : 0x400;
	int x = 0;
	while (x < HTOTAL) {
		uint8_t *pixel = &s_rs.bg[x];
		const int ti = (b.counter | offset) < table_len ? (b.counter | offset) : 0;
		if (b.counter < table_len && x == 4 * (table[ti] & 0x7f)) {
			if (b.star_ff && (table[ti] & 0x80))
				*pixel = 0;   // (star)
			else if (b.grid_sig && !(table[ti] & 0x80))
				*pixel = 1;   // (radar)
			else
				*pixel = 2;
			b.counter++;
		} else
			*pixel = 2;
		x++;
	}
	while (b.counter < table_len && x < 4 * (table[(b.counter | offset) < table_len ? (b.counter | offset) : 0] & 0x7f))
		b.counter++;
}

// ---- video ----
static void draw_line(int y)
{
	uint16_t *d = s_fb + (y - VBEND) * 256;
	const int flip = b.flip;
	const int ty = flip ? 255 - y : y, row = ty >> 3, py = ty & 7;
	const uint8_t *vr = b.vram + row * 32;
	const uint32_t tbank = (uint32_t)b.gfx_bank * 256;
	const int pbank = b.palette_bank;
	for (int col = 0; col < 32; col++) {
		const int idx = row * 32 + col;
		const int cc = s_hw == HW_TRS01 ? s_codes[idx % 32] : s_codes[idx % 32 + 32 * (idx / 32 / 4)];
		const uint16_t base = (uint16_t)(((cc & 0x0f) + 0x10 * pbank) * 4);
		const uint8_t *t = s_tiles.pix + rbx_wrap(vr[col] + tbank, s_tiles.count) * 64 + py * 8;
		if (!flip) {
			uint16_t *o = d + col * 8;
			for (int i = 0; i < 8; i++)
				o[i] = (uint16_t)(base + t[i]);
		} else {
			uint16_t *o = d + (31 - col) * 8;
			for (int i = 0; i < 8; i++)
				o[7 - i] = (uint16_t)(base + t[i]);
		}
	}
	const uint8_t *sr = b.spr;
	if (s_pest) {   // (screen_update_pestplce)
		for (int offs = 0; offs < 0x400; offs += 4) {
			if (!sr[offs])
				continue;
			int fx, fy, sx, sy;
			const uint32_t code = sr[offs + 2];
			const int color = (sr[offs + 1] & 0x0f) + 16 * pbank;
			if (flip) {
				fx = !(sr[offs + 1] & 0x80);
				fy = !(sr[offs + 1] & 0x40);
				sx = 240 - sr[offs + 3] + 8;
				sy = sr[offs] - 8;
			} else {
				fx = (sr[offs + 1] & 0x80) != 0;
				fy = (sr[offs + 1] & 0x40) != 0;
				sx = sr[offs + 3] - 8;
				sy = 240 - sr[offs] + 8;
			}
			const int r = y - sy;
			if (r < 0 || r > 15)
				continue;
			const uint8_t *s = s_sprites.pix + rbx_wrap(code, s_sprites.count) * 256 + (fy ? 15 - r : r) * 16;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				const uint8_t p = s[fx ? 15 - xx : xx];
				if (p && x >= 0 && x < 256)
					d[x] = (uint16_t)(color * 4 + p);
			}
		}
		return;
	}
	// draw_sprites(bitmap, cliprect = this line, 0x40, 1): 16 sprites a line
	int vf = (y - 1) & 0xff;
	const int scanline = y & 0xff;
	int add_y, add_x = 0xf7;
	if (flip) {
		vf ^= 0xff;
		add_y = 0xf7;
	} else
		add_y = 0xf9;
	const int start = b.sprite_bank << 9;
	for (int offs = start, num = 0; num < 16 && offs < start + 0x200; offs += 4) {
		const int sy0 = sr[offs];
		if (((sy0 + add_y + 1 + vf) & 0xf0) != 0xf0)
			continue;
		const uint32_t code = (uint32_t)((sr[offs + 1] & 0x7f) + ((sr[offs + 2] & s_spr_mask) << s_spr_shift));
		const int color = (sr[offs + 2] & 0x0f) + 16 * pbank;
		int fx = (sr[offs + 2] & 0x80) != 0;
		const int fy = (sr[offs + 1] & 0x80) != 0;
		int x = (sr[offs + 3] + add_x + 1) & 0xff;
		if (flip) {
			x = (x ^ 0xff) - 15;
			fx = !fx;
		}
		const int yy = scanline - ((sy0 + add_y + 1 + vf) & 0x0f);
		const int r = y - yy;
		num++;
		if (r < 0 || r > 15)
			continue;
		const uint8_t *s = s_sprites.pix + rbx_wrap(code, s_sprites.count) * 256 + (fy ? 15 - r : r) * 16;
		const uint16_t base = (uint16_t)(color * 4);
		for (int pass = 0; pass < 2; pass++) {   // (and the copy wrapped around by 256)
			const int ox = pass ? (flip ? x + 256 : x - 256) : x;
			for (int xx = 0; xx < 16; xx++) {
				const int px = ox + xx;
				const uint8_t p = s[fx ? 15 - xx : xx];
				if (p && px >= 0 && px < 256)
					d[px] = (uint16_t)(base + p);
			}
		}
	}
}
// radarscp_draw_background: the line's background where the tiles and sprites left pen 0 (after draw_line)
static void rs_composite(int y, int grid_col)
{
	uint16_t *d = s_fb + (y - VBEND) * 256;
	for (int x = 0; x < 256; x++) {
		if (d[x] & 3)
			continue;
		if (s_hw == HW_TRS01 && ((s_gfx4[(!b.rflip_sig << 7) | (x >> 2)] >> 2) & 1))
			continue;
		const uint8_t k = s_rs.bg[x];
		d[x] = (uint16_t)(k == 0 ? RS_STAR : k == 1 ? RS_GRID + grid_col : RS_BCK + b.blue_level);
	}
}

// ---- Radar Scope's background on the rbx_aux2 worker ----
// Its analog circuit (radarscp_step: two dozen pow / exp a line) only draws: the board's side queues each line with the
// inputs it reads, after the line's tiles and sprites; the worker steps it and draws its background in. The frame's
// end (before the picture is taken), a state save / load and a reset sync first. Without the job (RBX_DK_NOTHREAD=1, or
// no worker thread) each line runs at once: the same order of the same calls
#define VQ_RING 512
static uint32_t s_vq[VQ_RING];
static unsigned s_vq_head, s_vq_tail;
static int s_vq_on;
static void rs_line(uint32_t e)
{
	const int y = (int)(e & 0x1ff);
	s_rsi.l6h2 = (uint8_t)((e >> 9) & 1);
	s_rsi.lvp25 = (uint8_t)((e >> 10) & 1);
	s_rsi.grid_on = (uint8_t)((e >> 11) & 1);
	s_rsi.flip = (uint8_t)((e >> 12) & 1);
	if ((e >> 16) & 1)
		radarscp_scanline(y);
	if ((e >> 17) & 1)
		rs_composite(y, (int)((e >> 13) & 7));
}
static void vq_job(void)
{
	unsigned t = s_vq_tail;
	const unsigned h = __atomic_load_n(&s_vq_head, __ATOMIC_ACQUIRE);
	while (t != h) {
		rs_line(s_vq[t % VQ_RING]);
		t++;
		__atomic_store_n(&s_vq_tail, t, __ATOMIC_RELEASE);
	}
}
static void vq_sync(void)
{
	if (s_vq_on) {
		rbx_aux2_kick();
		rbx_aux2_sync();
	}
}
static void vq_push(int y, int step, int draw)
{
	const uint32_t e = (uint32_t)y | (uint32_t)bit(b.l6h, 2) << 9 | (uint32_t)bit(b.lvp2, 5) << 10 |
	                   (uint32_t)(b.grid_on & 1) << 11 | (uint32_t)(b.flip & 1) << 12 | (uint32_t)(b.grid_col & 7) << 13 |
	                   (uint32_t)step << 16 | (uint32_t)draw << 17;
	if (!s_vq_on) {
		rs_line(e);
		return;
	}
	if (s_vq_head - __atomic_load_n(&s_vq_tail, __ATOMIC_ACQUIRE) >= VQ_RING)
		rbx_aux2_sync();
	s_vq[s_vq_head % VQ_RING] = e;
	__atomic_store_n(&s_vq_head, s_vq_head + 1, __ATOMIC_RELEASE);
	if (!(y & 7))
		rbx_aux2_kick();
}

static void dk_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VIS_H; y++)
		memcpy(bm + y * rbx_video.pitch, s_snapfb + y * 256, 256 * sizeof(uint16_t));
}

// ---- palettes (compute_res_net, MAME resnet.cpp) ----
#define RN_DARL 2
#define RN_EMIT 3
typedef struct { int amp; double rbias, rgnd; int num; double r[8]; } rn_chan;
typedef struct { int vbias_ttl, vin;   // vin: 0 TTL out (MB7052), 1 VCC
	rn_chan c[3]; } rn_info;
static int res_net(int inputs, int ch, const rn_info *di)
{
	const double vcc = 5.0;
	double vbias = di->vbias_ttl ? 4.0 : 5.0;
	double vol, voh, ttlhres = 0, rtotal = 0, v = 0;
	int open_col;
	if (di->vin == 1) { vol = 0; voh = vcc; open_col = 0; }
	else { vol = 0.05; voh = 4.0; ttlhres = 50; open_col = 0; }
	const rn_chan *c = &di->c[ch];
	double minout = c->amp == RN_DARL ? 0.7 : 0.0, cut = c->amp == RN_EMIT ? 0.7 : 0.0;
	for (int i = 0; i < c->num; i++)
		if (c->r[i] != 0.0 && !((inputs >> i) & 1)) {
			rtotal += 1.0 / c->r[i];
			v += vol / c->r[i];
		}
	if (c->rbias != 0.0) {
		rtotal += 1.0 / c->rbias;
		v += vbias / c->rbias;
	}
	if (c->rgnd != 0.0)
		rtotal += 1.0 / c->rgnd;
	if (di->vin == 0 && v / rtotal > voh)
		open_col = 1;
	for (int i = 0; i < c->num; i++)
		if (c->r[i] != 0.0 && ((inputs >> i) & 1) && !open_col) {
			rtotal += 1.0 / (c->r[i] + ttlhres);
			v += voh / (c->r[i] + ttlhres);
		}
	rtotal = 1.0 / rtotal;
	v *= rtotal;
	v = v - cut > minout ? v - cut : minout;
	v = vcc - v;   // (RES_NET_MONITOR_SANYO_EZV20)
	v = v - 0.7 > 0 ? v - 0.7 : 0;
	v = v < vcc - 1.4 ? v : vcc - 1.4;
	v = v / (vcc - 1.4) * vcc;
	return (int)(v * 255 / vcc + 0.4);
}
static uint32_t rgb(int r, int g, int bl) { return (uint32_t)((r & 255) << 16 | (g & 255) << 8 | (bl & 255)); }
static int clamp255(int v) { return v < 0 ? 0 : v > 255 ? 255 : v; }
static void normalize_range(uint32_t *p, int start, int end)   // palette_t::normalize_range (0 .. 255)
{
	int32_t ymin = 1000 * 255, ymax = 0;
	for (int i = start; i <= end; i++) {
		const int r = (p[i] >> 16) & 255, g = (p[i] >> 8) & 255, bl = p[i] & 255;
		const int32_t y = 299 * r + 587 * g + 114 * bl;
		if (y < ymin) ymin = y;
		if (y > ymax) ymax = y;
	}
	const int32_t tmin = 0, tmax = 255;
	for (int i = start; i <= end; i++) {
		const int r = (p[i] >> 16) & 255, g = (p[i] >> 8) & 255, bl = p[i] & 255;
		const int32_t y = 299 * r + 587 * g + 114 * bl;
		const int32_t u = (bl - y / 1000) * 492 / 1000;
		const int32_t v = (r - y / 1000) * 877 / 1000;
		const int32_t target = tmin + ((y - ymin) * (tmax - tmin + 1)) / (ymax - ymin);
		p[i] = rgb(clamp255(target + 1140 * v / 1000), clamp255(target - 395 * u / 1000 - 581 * v / 1000),
		           clamp255(target + 2032 * u / 1000));
	}
}
static const rn_info dkong_net = { 0, 0, { { RN_DARL, 470, 0, 3, { 1000, 470, 220 } }, { RN_DARL, 470, 0, 3, { 1000, 470, 220 } },
                                          { RN_EMIT, 680, 0, 2, { 470, 220, 0 } } } };
static const rn_info dkong_bck = { 0, 0, { { RN_DARL, 470, 0, 0, { 0 } }, { RN_DARL, 470, 0, 0, { 0 } }, { RN_EMIT, 680, 0, 0, { 0 } } } };
static const rn_info dkong3_net = { 0, 0, { { RN_DARL, 470, 0, 4, { 2200, 1000, 470, 220 } }, { RN_DARL, 470, 0, 4, { 2200, 1000, 470, 220 } },
                                           { RN_DARL, 470, 0, 4, { 2200, 1000, 470, 220 } } } };
static const rn_info rs_net = { 1, 0, { { RN_DARL, 470, 0, 3, { 1000, 470, 220 } }, { RN_DARL, 470, 0, 3, { 1000, 470, 220 } },
                                       { RN_EMIT, 680, 0, 2, { 470, 220, 0 } } } };
static const rn_info rs_bck = { 1, 0, { { RN_DARL, 470, 4700, 0, { 0 } }, { RN_DARL, 470, 4700, 0, { 0 } }, { RN_EMIT, 470, 4700, 0, { 0 } } } };
static const rn_info rs1_net = { 0, 0, { { RN_DARL, 0, 0, 4, { 39000, 20000, 10000, 4990 } }, { RN_DARL, 0, 0, 4, { 39000, 20000, 10000, 4990 } },
                                        { RN_EMIT, 0, 0, 4, { 39000, 20000, 10000, 4990 } } } };
static const rn_info rs_stars = { 0, 0, { { RN_DARL, 4700, 470, 0, { 0 } }, { RN_DARL, 1, 0, 0, { 0 } }, { RN_EMIT, 1, 0, 0, { 0 } } } };
static const rn_info rs_blue = { 0, 1, { { RN_DARL, 470, 4700, 0, { 0 } }, { RN_DARL, 470, 4700, 0, { 0 } },
                                        { RN_EMIT, 0, 0, 8, { 128, 64, 32, 16, 8, 4, 2, 1 } } } };
static const rn_info rs_grid = { 0, 0, { { RN_DARL, 0, 0, 1, { 1 } }, { RN_DARL, 0, 0, 1, { 1 } }, { RN_EMIT, 0, 0, 1, { 1 } } } };

static void build_palette(void)
{
	const uint8_t *p = s_prom;
	memset(s_pal, 0, sizeof(s_pal));
	switch (s_pal_kind) {
	case PAL_DK2B:
		for (int i = 0; i < 256; i++) {
			const int r = (p[i + 256] >> 1) & 7, g = ((p[i + 256] << 2) & 4) | ((p[i] >> 2) & 3), bl = p[i] & 3;
			s_pal[i] = rgb(res_net(r, 0, &dkong_net), res_net(g, 1, &dkong_net), res_net(bl, 2, &dkong_net));
			if ((i & 3) == 0)
				s_pal[i] = rgb(res_net(1, 0, &dkong_bck), res_net(1, 1, &dkong_bck), res_net(1, 2, &dkong_bck));
		}
		normalize_range(s_pal, 0, 255);
		s_codes = p + 512;
		break;
	case PAL_DK3:
		for (int i = 0; i < 256; i++)
			s_pal[i] = rgb(res_net((p[i] >> 4) & 15, 0, &dkong3_net), res_net(p[i] & 15, 1, &dkong3_net),
			               res_net(p[i + 512] & 15, 2, &dkong3_net));
		normalize_range(s_pal, 0, 255);
		s_codes = p + 1024;
		break;
	case PAL_RS:
	case PAL_RS1:
		for (int i = 0; i < 256; i++) {
			if (s_pal_kind == PAL_RS) {
				const int r = (p[i + 256] >> 1) & 7, g = ((p[i + 256] << 2) & 4) | ((p[i] >> 2) & 3), bl = p[i] & 3;
				s_pal[i] = rgb(res_net(r, 0, &rs_net), res_net(g, 1, &rs_net), res_net(bl, 2, &rs_net));
				if ((i & 3) == 0)
					s_pal[i] = rgb(res_net(1, 0, &rs_bck), res_net(1, 1, &rs_bck), res_net(1, 2, &rs_bck));
			} else {
				s_pal[i] = rgb(res_net(p[i + 512], 0, &rs1_net), res_net(p[i + 256], 1, &rs1_net), res_net(p[i], 2, &rs1_net));
				if ((i & 3) == 0)
					s_pal[i] = rgb(res_net(0, 0, &rs1_net), res_net(0, 1, &rs1_net), res_net(0, 2, &rs1_net));
			}
		}
		s_pal[RS_STAR] = rgb(res_net(1, 0, &rs_stars), res_net(0, 1, &rs_stars), res_net(0, 2, &rs_stars));
		for (int i = 0; i < 256; i++)
			s_pal[RS_BCK + i] = rgb(res_net(0, 0, &rs_blue), res_net(0, 1, &rs_blue), res_net(i, 2, &rs_blue));
		for (int i = 0; i < 8; i++)
			s_pal[RS_GRID + i] = rgb(res_net(i & 1, 0, &rs_grid), res_net((i >> 1) & 1, 1, &rs_grid), res_net((i >> 2) & 1, 2, &rs_grid));
		normalize_range(s_pal, 0, RS_GRID + 7);
		s_codes = p + (s_pal_kind == PAL_RS ? 512 : 768);
		break;
	}
}

// ---- the frame ----
static void vblank_capture(void)
{
	vq_sync();
	rbx_video_wait_idle();
	memcpy(s_snapfb, s_fb, 256 * VIS_H * sizeof(uint16_t));
	rbx_video_frame_done();
}

static void run_main(unsigned long end)
{
	if (s_s26) {   // (the 2650: half the board's clocks; a DMA request ends its run)
		const int64_t t = (int64_t)(((uint64_t)end + 1) / 2);
		while (s_hbcpu.cycles < t) {
			s2650_run(&s_hbcpu, t);
			if (b.dma_pending)
				dma_run();
		}
		z80_break = 0;
		return;
	}
	while ((long)(s_main.cyc - end) < 0) {
		z80_run(&s_main, end, &s_zero, 0);
		if (z80_break) {
			z80_break = 0;
			if (s_map == MAP_DK3)
				zdma_check();
			else if (b.dma_pending)
				dma_run();
		}
	}
}

static void line_step(int y)
{
	if (y == VBSTART && s_s26) {   // (s2650_interrupt: the IRQ at the vblank, cleared by its acknowledge)
		s_hb.irq = 1;
		s2650_set_irq(&s_hbcpu, 1);
	} else if (y == VBSTART) {
		if (b.nmi_mask && !b.nmi_line) {
			b.nmi_line = 1;
			z80_gen_nmi(&s_main);
			z80_check_interrupts(&s_main, 0);   // (taken before the next instruction, as MAME)
		}
		if (s_aud == AUD_DK3)
			for (int i = 0; i < 2; i++)
				m6502_set_nmi(&s_cpu[i], 1);
	} else if (y == VBEND && s_aud == AUD_DK3)
		for (int i = 0; i < 2; i++)
			m6502_set_nmi(&s_cpu[i], 0);
	if (y == 0)
		b.rs_started = 1;
	const int vis = y >= VBEND && y < VBSTART;
	if (vis)
		draw_line(y);
	if (s_hw != HW_TKG04 && (b.rs_started || vis))   // (its step, then its background over the line drawn)
		vq_push(y, b.rs_started, vis);
	if (s_aud == AUD_DK3) {
		const unsigned long zl = DK3_CLOCK / LINE_HZ;   // (250)
		b.main_end += zl / 2;
		run_main((unsigned long)b.main_end);
		b.main_end += zl - zl / 2;
		run_main((unsigned long)b.main_end);
		b.apu_frac += (uint64_t)21477272;
		const int sc = (int)(b.apu_frac / (12 * LINE_HZ));
		b.apu_frac -= (uint64_t)sc * 12 * LINE_HZ;
		for (int i = 0; i < 2; i++) {
			if (b.dk3_reset)
				s_cpu[i].cycles += sc;
			else
				m6502_run_until(&s_cpu[i], s_cpu[i].cycles + sc);
			nesapu_run(&s_apu[i], s_cpu[i].cycles);
		}
		return;
	}
	if (s_aud == AUD_JAM) {
		b.main_end += CLOCK_1H / LINE_HZ;
		run_main((unsigned long)b.main_end);
		if (s_mix_n < s_mix_cap)
			s_mix_n += rbx_ym_advance_lr(0, CLOCK_1H / LINE_HZ, s_mix + s_mix_n, s_mix_r + s_mix_n, s_mix_cap - s_mix_n);
		return;
	}
	for (int k = 0; k < SLICES; k++) {
		b.main_end += CLOCK_1H / LINE_HZ / SLICES;   // (64)
		run_main((unsigned long)b.main_end);
		mcu_sync(b.main_end);
		if (s_mix_n < s_mix_cap) {
			if (s_snbuf) {   // (spclforc: the SN76496 at CLOCK_1H, 0.5)
				int32_t sb[4] = { 0 };
				const int n = sn76496_render(&s_hsn, CLOCK_1H / LINE_HZ / SLICES, sb, 4);
				int32_t sum = 0;
				for (int i = 0; i < n; i++)
					sum += sb[i];
				s_snbuf[s_mix_n] = n > 0 ? sum / n : 0;
			}
			dq_push(DQ_STEP, (uint32_t)s_mix_n++);
		}
	}
	if (!(y & 7))   // (the worker started on the queue every 8 lines)
		rbx_aux_kick();
}

static void dk_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	if (s_aud == AUD_DK3)
		for (int i = 0; i < 2; i++) {
			s_apu[i].out = s_apu_buf[i];
			s_apu[i].out_cap = s_apu_cap;
			s_apu[i].out_n = 0;
		}
	do {
		line_step(b.line);
		b.line = (b.line + 1) % VTOTAL;
	} while (b.line != VBSTART);
	vblank_capture();
	if (s_aud == AUD_DK3) {
		const int n = s_apu[0].out_n < s_apu[1].out_n ? s_apu[0].out_n : s_apu[1].out_n;
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_apu_buf[0][i] + s_apu_buf[1][i]);
	} else if (s_aud == AUD_JAM) {
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put_stereo(s_mix[i], s_mix_r[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
		memset(s_mix_r, 0, sizeof(int32_t) * (size_t)s_mix_n);
		s_mix_n = 0;
	} else {
		dq_sync();
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put(s_mix[i] + (s_snbuf ? s_snbuf[i] : 0));
		s_mix_n = 0;
	}
}

// ---- setup ----
static void cpu_setup(void)
{
	z80_init(&s_main);
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = main_in;
	s_main.port_out = main_out;
	s_main.read_map = s_map_rd;
	mcs48_init(&s_mcu, MCS48_I8035);
	s_mcu.rom = s_snd;
	s_mcu.rom_mask = 0x0fff;
	s_mcu.port_r = mcu_port_r;
	s_mcu.port_w = mcu_port_w;
	s_mcu.test_r = mcu_test_r;
	s_mcu.bus_r = mcu_bus_r;
	s_mcu.ext_r = mcu_ext_r;
	s_mcu.ext_w = mcu_ext_w;
	if (s_aud == AUD_DK3)
		for (int i = 0; i < 2; i++) {
			m6502_t *c = &s_cpu[i];
			m6502_init(c, M6502_NMOS);
			c->nodecimal = 1;
			c->read = i ? rp1_r : rp0_r;
			c->write = i ? rp1_w : rp0_w;
			for (int p = 0; p < 0x40; p++)
				if ((p & 0x60) != 0x40)
					c->rpage[p] = c->wpage[p] = b.snd_ram[i] + (p & 7) * 256;
			for (int p = 0x80; p < 0x100; p++)
				c->rpage[p] = s_rp[i] + 0x8000 + (p & 0x1f) * 256;
		}
}

static void map_setup(void)
{
	for (int p = 0; p < 256; p++)
		s_map_rd[p] = NULL;
	const int rom_end = s_map == MAP_JAM ? 0x40 : s_map == MAP_DK && !s_braze ? 0x50 : 0x60;
	for (int p = 0; p < rom_end; p++)
		s_map_rd[p] = s_braze == 3 ? s_dec + p * 256 : s_braze ? s_dec + b.braze_bank * 0x8000 + p * 256 : s_rom + p * 256;
	if (s_epos)
		for (int p = 0; p < 0x40; p++)
			s_map_rd[p] = s_rom + 0x10000 + b.epos_bank * 0x4000 + p * 256;
	if (!s_braze) {
		if (s_map != MAP_DK)
			for (int p = 0x80; p < (s_map == MAP_JAM ? 0xc0 : 0xa0); p++)
				s_map_rd[p] = s_rom + p * 256;
		if (s_map == MAP_JR)
			for (int p = 0xb0; p < 0xc0; p++) {
				s_map_rd[p] = s_rom + p * 256;
				s_map_rd[p + 0x20] = s_rom + (p + 0x20) * 256;
			}
	} else
		for (int p = 0x80; p < 0x100; p++)
			if (!(((s_braze == 1 || s_braze == 3) && p == 0xc0) || (s_braze == 2 && (p == 0xc8 || p == 0xe0))))
				s_map_rd[p] = s_braze == 3 ? s_dec + p * 256 : s_dec + b.braze_bank * 0x8000 + (p - 0x80) * 256;
	for (int p = 0x60; p < (s_map == MAP_DK ? 0x6c : 0x70); p++)
		s_map_rd[p] = b.ram + (p - 0x60) * 256;
	for (int p = 0x70; p < 0x78; p++)
		s_map_rd[p] = p < 0x74 ? b.spr + (p - 0x70) * 256 : b.vram + (p - 0x74) * 256;
}

static void dk_reset(void)
{
	rbx_video_wait_idle();
	const uint8_t bank = b.braze_bank;
	memset(&b, 0, offsetof(struct dk_state, state_end));
	b.rand_seed = 0x9d14abd7u;
	b.dma_last = 3;
	b.line = VBSTART;   // (MAME's screen starts at the vblank: its first frame is a whole one)
	if (s_ddk)   // (MACHINE_RESET ddk: A15 toggled at each reset)
		b.braze_bank = (uint8_t)!bank;
	if (s_epos == 1) {   // (drakton: counter 9, bank 1; strtheat: 8, bank 0)
		b.decrypt_counter = 9;
		b.epos_bank = 1;
	} else if (s_epos == 2)
		b.decrypt_counter = 8;
	map_setup();
	cpu_setup();
	if (!s_nomcu)
		mcs48_reset(&s_mcu);
	if (s_s26) {
		memset(&s_hb, 0, sizeof(s_hb));
		hb_setup();
		s2650_reset(&s_hbcpu);
		sn76496_reset(&s_hsn);
	}
	if (s_aud == AUD_DK3)
		for (int i = 0; i < 2; i++) {
			m6502_reset(&s_cpu[i]);
			nesapu_init(&s_apu[i], APU_DIV, 16384);   // (each 0.50)
			s_apu[i].mem_read = i ? apu1_mem : apu0_mem;
			s_apu[i].irq = i ? apu1_irq : apu0_irq;
			s_apu[i].ctx = NULL;
			nesapu_reset(&s_apu[i], s_cpu[i].cycles);
		}
	dq_sync();
	vq_sync();
	dksnd_reset(&s_dks);
	if (s_aud != AUD_DK3 && !s_nomcu)   // (the i8035's reset wrote port 2: its latch's output reaches the netlist after the reset)
		dksnd_input(&s_dks, DKS_DISCH, b.lvp2 >> 7);
	if (s_aud == AUD_JAM)
		rbx_ym_reset(0);
	z80_break = 0;
	s_mix_n = 0;
}

static int machine_of(const char *m)
{
	for (int i = 0; s_mnames[i]; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(m, s_mnames[i], l) && (m[l] == ':' || !m[l]))
			return i;
	}
	return -1;
}
static int dk_supported(const char *m)
{
	const int i = machine_of(m);
	if (i >= 0 && !strncmp(s_mnames[i], "s2650", 5) && m[5] == ':' && strcmp(m + 6, "herodk"))
		return 0;
	return i >= 0;
}

static void dk_exit(void)
{
	rbx_video_wait_idle();
	if (s_dq_on) {
		rbx_aux_set_job(NULL);   // (syncs first)
		s_dq_on = 0;
	}
	if (s_vq_on) {
		rbx_aux2_set_job(NULL);
		s_vq_on = 0;
	}
	if (s_braze)
		eepser_nv_save(&s_eep);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_fb);
	free(s_snapfb);
	s_fb = s_snapfb = NULL;
	free(s_mix);
	free(s_mix_r);
	s_mix = s_mix_r = NULL;
	if (s_aud == AUD_JAM)
		rbx_ym_exit(0);
	for (int i = 0; i < 2; i++) {
		free(s_apu_buf[i]);
		s_apu_buf[i] = NULL;
	}
	free(s_dec);
	s_dec = NULL;
	free(s_snbuf);
	s_snbuf = NULL;
	s_s26 = s_nomcu = 0;
	s_spr_mask = 0x40;
	s_spr_shift = 1;
}

static uint8_t bitswap8(uint8_t v, int b7, int b6, int b5, int b4, int b3, int b2, int b1, int b0)
{
	return (uint8_t)(((v >> b7) & 1) << 7 | ((v >> b6) & 1) << 6 | ((v >> b5) & 1) << 5 | ((v >> b4) & 1) << 4 |
	                 ((v >> b3) & 1) << 3 | ((v >> b2) & 1) << 2 | ((v >> b1) & 1) << 1 | ((v >> b0) & 1));
}
static void drakton_decrypt(uint8_t mod, int offs, const int *bs)
{
	for (int mem = 0; mem < 0x4000; mem++) {
		const uint8_t old = s_rom[mem];
		uint8_t nb = (uint8_t)((old & mod) | (~old & ~mod));
		nb = bitswap8(nb, bs[0], bs[1], bs[2], bs[3], bs[4], bs[5], bs[6], bs[7]);
		s_rom[mem + offs] = nb;
	}
}

static int dk_init(const rbx_game *g)
{
	const int m = machine_of(g->machine);
	if (m < 0 || !dk_supported(g->machine)) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	const char *mn = s_mnames[m];
	s_hw = !strcmp(mn, "radarscp") ? HW_TRS02 : !strcmp(mn, "radarscp1") ? HW_TRS01 : HW_TKG04;
	s_map = strstr(mn, "dkong3") || !strcmp(mn, "dk3_braze") ? MAP_DK3 : MAP_DK;
	if (!strcmp(mn, "dkongjr") || !strcmp(mn, "dkj_braze") || !strcmp(mn, "ddk_braze") || !strcmp(mn, "dkong3b") ||
	    !strcmp(mn, "pestplce") || !strcmp(mn, "drktnjr"))
		s_map = MAP_JR;
	if (!strcmp(mn, "jammin"))
		s_map = MAP_JAM;
	s_aud = s_map == MAP_JAM ? AUD_JAM : s_map == MAP_DK3 ? AUD_DK3 : s_map == MAP_JR ? AUD_JR : s_hw == HW_TRS02 ? AUD_RS : s_hw == HW_TRS01 ? AUD_RS1 : AUD_DK;
	if (!strcmp(mn, "dkong3b"))   // (dkongjr hardware, dkong3's palette)
		s_map = MAP_JR;
	s_pal_kind = s_hw == HW_TRS02 ? PAL_RS : s_hw == HW_TRS01 ? PAL_RS1 :
	             (s_map == MAP_DK3 || !strcmp(mn, "dkong3b")) ? PAL_DK3 : PAL_DK2B;
	s_pest = !strcmp(mn, "pestplce");
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	s_braze = !strcmp(init, "dkonghs") || !strcmp(init, "dkong3hs") ? 1 : !strcmp(init, "dkongx") ? 2 : 0;
	s_ddk = !strcmp(mn, "ddk_braze");
	s_epos = !strcmp(init, "drakton") ? 1 : !strcmp(init, "strtheat") ? 2 : 0;
	s_strtheat = s_epos == 2;
	s_s26 = !strcmp(mn, "herbiedk") || !strcmp(mn, "s2650") || !strcmp(mn, "spclforc");
	s_sense_inv = s_s26 && strcmp(mn, "s2650") != 0;
	s_nomcu = !strcmp(mn, "spclforc");
	s_spr_mask = s_nomcu ? 0x10 : 0x40;   // (screen_update_spclforc: draw_sprites(0x10, 3))
	s_spr_shift = s_nomcu ? 3 : 1;
	if (s_s26) {   // (MACHINE_START s2650: the protection by the set)
		const char *st = g->set, *pa = g->parent ? g->parent : "";
		s_prot = !strcmp(st, "herbiedk") ? DK2650_HERBIEDK :
		         !strcmp(st, "8ballact") || !strcmp(pa, "8ballact") ? DK2650_EIGHTACT :
		         !strcmp(st, "shootgal") ? DK2650_SHOOTGAL : s_nomcu ? DK2650_SPCLFORC : DK2650_HUNCHBKD;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_snd = rbx_region_opt("soundcpu", &s_snd_size);
	s_rp[0] = rbx_region_opt("rp2a03a", &s_rp_size[0]);
	s_rp[1] = rbx_region_opt("rp2a03b", &s_rp_size[1]);
	s_gfx3 = rbx_region_opt("gfx3", &s_gfx3_len);
	s_gfx4 = rbx_region_opt("gfx4", &s_gfx4_len);
	uint32_t prom_size = 0, gs1 = 0, gs2 = 0;
	s_prom = rbx_region("proms", &prom_size);
	const uint8_t *gfx1 = rbx_region("gfx1", &gs1), *gfx2 = rbx_region("gfx2", &gs2);
	uint32_t u1s = 0;
	const uint8_t *user1 = s_s26 ? rbx_region_opt("user1", &u1s) : NULL;
	if (s_s26 && (!user1 || u1s < 0x200 || !s_rom || s_rom_size < 0x8000)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!s_rom || s_rom_size < (s_s26 ? 0x8000u : 0x10000u) || !s_prom || prom_size < (s_pal_kind == PAL_DK3 ? 0x500u : 0x300u) || !gfx1 || !gfx2 ||
	    (s_aud == AUD_DK3 ? (!s_rp[0] || !s_rp[1] || s_rp_size[0] < 0x10000 || s_rp_size[1] < 0x10000) :
	     s_aud != AUD_JAM && !s_nomcu && (!s_snd || s_snd_size < 0x1000)) ||
	    (s_hw != HW_TKG04 && !s_gfx3) || (s_hw == HW_TRS01 && (!s_gfx4 || s_gfx4_len < 0x100)) || (s_epos && s_rom_size < 0x20000)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_s26) {
		for (int i = 0; i < 256; i++)
			s_rev_map[i] = -1;
		for (int i = 0; i < 0x200; i++)
			s_rev_map[user1[i]] = (int16_t)i;
		if (!strcmp(init, "herodk"))   // (init_herodk: data lines D3 and D4 swapped outside 0x1000-0x1fff)
			for (int a = 0; a < 0x8000; a++)
				if (!(a & 0x1000)) {
					const int v = s_rom[a];
					s_rom[a] = (uint8_t)((v & 0xe7) | ((v & 0x10) >> 1) | ((v & 0x08) << 1));
				}
	}
	if (!strcmp(init, "dkingjr"))   // (init_dkingjr: the colour data inverted)
		for (int i = 0; i < 0x200; i++)
			s_prom[i] ^= 0xff;
	if (s_epos == 1) {
		static const int bs[4][8] = { { 7, 6, 1, 3, 0, 4, 2, 5 }, { 7, 1, 4, 3, 0, 6, 2, 5 }, { 7, 6, 1, 0, 3, 4, 2, 5 }, { 7, 1, 4, 0, 3, 6, 2, 5 } };
		drakton_decrypt(0x02, 0x10000, bs[0]);
		drakton_decrypt(0x40, 0x14000, bs[1]);
		drakton_decrypt(0x8a, 0x18000, bs[2]);
		drakton_decrypt(0xc8, 0x1c000, bs[3]);
	} else if (s_epos == 2) {
		static const int bs[4][8] = { { 0, 6, 1, 7, 3, 4, 2, 5 }, { 0, 6, 4, 1, 3, 7, 2, 5 }, { 6, 3, 1, 7, 0, 4, 2, 5 }, { 6, 3, 4, 1, 0, 7, 2, 5 } };
		drakton_decrypt(0x03, 0x10000, bs[0]);
		drakton_decrypt(0x81, 0x14000, bs[1]);
		drakton_decrypt(0x0a, 0x18000, bs[2]);
		drakton_decrypt(0x88, 0x1c000, bs[3]);
	}
	s_dec = NULL;
	if (s_braze) {   // (braze_decrypt_rom)
		uint32_t bz = 0;
		const uint8_t *bra = rbx_region("braze", &bz);
		s_dec = (uint8_t *)calloc(1, 0x10000);
		if (!bra || bz < 0x10000 || !s_dec) {
			rbx_fail("%s: ROM regions missing", g->set);
			dk_exit();
			return -1;
		}
		for (uint32_t mem = 0; mem < 0x10000; mem++) {
			const uint32_t nm = (uint32_t)bitswap8((uint8_t)(mem >> 8), 7, 2, 3, 1, 0, 6, 4, 5) << 8 | (mem & 0xff);
			s_dec[nm] = bitswap8(bra[mem], 1, 4, 5, 7, 6, 0, 3, 2);
		}
		if (!strcmp(init, "dkong3hs"))   // (the decrypted ROM at 0x0000-0x5fff and 0x8000-0xffff, no banking)
			s_braze = 3;
	}
	build_palette();
	{   // gfx_8x8x2_planar, spritelayout (RGN_FRAC)
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		const uint32_t half = gs1 / 2;
		const uint32_t pl[2] = { half * 8, 0 };
		const rbx_gfx_layout tl = { 8, 8, 2, pl, x8, y8, 64 };
		const uint32_t q = gs2 / 4;
		const uint32_t spl[2] = { gs2 / 2 * 8, 0 };
		uint32_t sx[16], sy[16];
		for (int i = 0; i < 8; i++) {
			sx[i] = (uint32_t)i;
			sx[i + 8] = q * 8 + (uint32_t)i;
		}
		for (int i = 0; i < 16; i++)
			sy[i] = (uint32_t)i * 8;
		const rbx_gfx_layout sl = { 16, 16, 2, spl, sx, sy, 16 * 8 };
		if (rbx_gfx_decode(&s_tiles, &tl, gfx1, half) || rbx_gfx_decode(&s_sprites, &sl, gfx2, q)) {
			rbx_fail("%s: out of memory", g->set);
			dk_exit();
			return -1;
		}
	}
	static const char *const pn[8] = { "IN0", "IN1", "IN2", "DSW0", "SERVICE1", "DSW1", "IN4", "IN5" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(pn[i]);
	s_custom_const = 0;   // (IN2 bit 6: the sound CPU's status, or (dkongjr's ports) an active-low bit with no handler)
	for (int i = 0; g->ports && g->ports[i].tag; i++)
		if (!strcmp(g->ports[i].tag, "IN2"))
			for (int k = 0; k < g->ports[i].count; k++) {
				const rbx_ipt_field *f = &g->fields[g->ports[i].first + k];
				if (f->type == RBX_IPT_CUSTOM && f->mask == 0x40 && (f->def & 0x40))
					s_custom_const = 1;
			}
	if (s_braze) {
		eepser_init(&s_eep, EEPSER_93CXX, 128, 8, s_map == MAP_DK3 ? DK3_CLOCK : CLOCK_1H);
		eepser_default(&s_eep, NULL, 0);
		eepser_nv_load(&s_eep, g->set);
	}
	dksnd_init(&s_dks, s_aud == AUD_JR ? DKS_DKONGJR : (s_aud == AUD_RS || s_aud == AUD_RS1) ? DKS_RADARSCP : DKS_DKONG,
	           s_aud == AUD_DK ? 0.90 : 0.35);
	s_cd4049_b = (log(0.0 - log(0.01)) - log(0.0 - log(1.0 - 0.01))) / log((3.5 / 5.0) / (1.5 / 5.0));
	s_cd4049_a = log(0.0 - log(0.01)) - s_cd4049_b * log(3.5 / 5.0);
	s_fb = (uint16_t *)calloc(256 * VIS_H, sizeof(uint16_t));
	s_snapfb = (uint16_t *)calloc(256 * VIS_H, sizeof(uint16_t));
	s_mix_cap = DKS_RATE / 50 + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (s_nomcu) {
		sn76496_init(&s_hsn, CLOCK_1H, SN76496_CONFIG, 128, 32, 0);   // (0.5; a sample each 64 clocks)
		s_snbuf = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		if (!s_snbuf) {
			rbx_fail("%s: out of memory", g->set);
			dk_exit();
			return -1;
		}
	}
	int arc;
	if (s_aud == AUD_JAM) {   // (a YM2151 at CLOCK_1H, each side at 0.60)
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM2151;
		yc.clock = CLOCK_1H;
		yc.gain[0] = yc.gain[1] = 154;
		const uint32_t rate = rbx_ym_init(0, &yc) ? 0 : rbx_ym_rate(0);
		s_mix_cap = (int)(rate / 50) + 64;
		free(s_mix);
		s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		arc = !rate || !s_mix || !s_mix_r || rbx_audio_setup_stereo(rate);
	} else if (s_aud == AUD_DK3) {
		const uint32_t rate = nesapu_rate(APU_CLOCK, APU_DIV);
		s_apu_cap = (int)(rate / 50) + 512;
		for (int i = 0; i < 2; i++)
			s_apu_buf[i] = (int32_t *)calloc((size_t)s_apu_cap, sizeof(int32_t));
		arc = rbx_audio_setup(rate) || !s_apu_buf[0] || !s_apu_buf[1];
	} else
		arc = rbx_audio_setup(DKS_RATE);
	if (!s_fb || !s_snapfb || !s_mix || arc || rbx_video_setup(256, VIS_H, 521)) {
		rbx_fail("%s: out of memory", g->set);
		dk_exit();
		return -1;
	}
	b.braze_bank = 0;
	s_dq_head = s_dq_tail = 0;
	s_dq_on = s_aud != AUD_DK3 && s_aud != AUD_JAM && !getenv("RBX_DK_NOTHREAD");
	if (s_dq_on)
		rbx_aux_set_job(dq_job);   // (the discrete sound: RBX_DK_NOTHREAD=1 keeps it on this thread)
	s_vq_head = s_vq_tail = 0;
	s_vq_on = s_hw != HW_TKG04 && !getenv("RBX_DK_NOTHREAD");
	if (s_vq_on) {   // (Radar Scope's background; beside the render thread, whose drawing here is a copy)
		rbx_aux2_set_alone(RBX_AUX2_BY_RENDER);
		rbx_aux2_set_job(vq_job);
	}
	dk_reset();
	return 0;
}

static int dk_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	vq_sync();   // (the background's state is in b)
	int rc = rbx_state_io(ctx, "dkong", &b, (uint32_t)offsetof(struct dk_state, state_end));
	z80 c = s_main;
	rc |= rbx_state_io(ctx, "dk_z80", &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = main_r;
		c.write_byte = main_w;
		c.port_in = main_in;
		c.port_out = main_out;
		c.userdata = NULL;
		c.read_map = s_map_rd;
		c.op_rom = NULL;
		s_main = c;
	}
	if (s_aud == AUD_DK3) {
		for (int i = 0; i < 2; i++) {
			char t1[16] = "dk_cpu0", t2[16] = "dk_apu0";
			t1[6] = t2[6] = (char)('0' + i);
			rc |= rbx_state_io(ctx, t1, &s_cpu[i], M6502_STATE_SIZE);
			nesapu_state_floats(&s_apu[i], 1);
			rc |= rbx_state_io(ctx, t2, (uint8_t *)&s_apu[i] + NESAPU_STATE_OFFSET, (uint32_t)NESAPU_STATE_SIZE);
			nesapu_state_floats(&s_apu[i], 0);
		}
	} else if (s_aud == AUD_JAM) {
		rc |= rbx_ym_state(0, ctx, load);
	} else {
		rc |= rbx_state_io(ctx, "dk_mcu", (uint8_t *)&s_mcu + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
		dq_sync();
		rc |= rbx_state_io(ctx, "dk_snd", &s_dks, (uint32_t)DKSND_STATE_SIZE);
	}
	if (s_braze)
		rc |= eepser_state(&s_eep, ctx, load, "dk_eep");
	if (s_s26) {
		rc |= rbx_state_io(ctx, "dk_s2650", &s_hbcpu, S2650_STATE_SIZE);
		rc |= rbx_state_io(ctx, "dk_hb", &s_hb, sizeof(s_hb));
		if (s_nomcu)
			rc |= rbx_state_io(ctx, "dk_sn", &s_hsn, sn76496_state_size());
	}
	if (!rc && load)
		map_setup();
	return rc ? -1 : 0;
}

static int dk_save(void *ctx) { return dk_state(ctx, 0); }
static int dk_load(void *ctx) { return dk_state(ctx, 1); }

const rbx_driver rbx_drv_dkong = { "Nintendo Donkey Kong", dk_init, dk_exit, dk_reset, dk_frame, dk_save, dk_load,
                                   dk_supported, dk_render, NULL };
