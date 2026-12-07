/*  Namco System 11 board on the ReSys12 PS1 core (ADR-412): see s11.h.
    From MAME 0.289 src/mame/namco/namcos11.cpp (BSD-3-Clause, copyright-holders: smf, Ryan Holtz, R. Belmont) and
    src/mame/namco/ns11prot.cpp (BSD-3-Clause, copyright-holders: smf), in C on the core's board hooks (s12_bus.h) as
    System 12's s12.c / s12_sub.c.
    Timing: the C76 runs at 16934400 Hz / 2 (MAME m37710: the input clock halved) = the main CPU's clock / 4; it is
    caught up to the main CPU's time at every PSXINT_S12 event (S11_QUANTUM main cycles) and at the frame's end.
    MAME's two 60 Hz timers (IRQ0, IRQ2, HOLD_LINE) are counted in C76 cycles from the reset. The C352 (25401600 Hz /
    288 = 88.2 kHz, as System 12's) is driven through s12_sound.c (writes logged with their sample time, rendered in
    frame batches); its time base is the C76's input clock (= the H8's 16934400 Hz, 192 a sample).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "s11.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "psxcommon.h"
#include "psxhw.h"
#include "psxmem.h"
#include "r3000a.h"
#include "psxevents.h"
#include "s12_bus.h"
#include "s12_hle.h"
#include "s12_state.h"
#include "../../rbx.h"
#include "../../cpu/m37710/m37710.h"

#define BANK_SIZE 0x100000u
#define S11_QUANTUM 8600                       // main CPU cycles between two C76 slices (as System 12's sub CPU)
#define C76_IRQ_PERIOD (16934400 / 2 / 60)     // the 60 Hz timers in C76 cycles (141120)

// ---- state (saved: the board block; the C76's own block) ----
typedef struct {
	uint8_t shared[0x8000];     // C76 0x4000-0xbfff = main 0x1fa04000 (16-bit little-endian words on both sides)
	uint8_t eeprom[0x800];      // AT28C16
	int eeprom_dirty;
	uint8_t bank[8];            // ROM8 entries of the eight 1 MB windows at 0x1f000000
	uint32_t bankoffset;        // ROM8(64): rom8_64_upper_w
	uint16_t kp1, kp2, kp3;     // keycus registers
	uint32_t rng;               // (MAME machine().rand() for the keycus's unexpected reads)
	uint16_t gun[4];            // the gun board (Point Blank 2)
	uint32_t last_cycle, rem;   // psxRegs.cycle at the last catch-up, main cycles carried (< 4)
	int64_t c76_target;         // C76 cycle the catch-ups have reached
	int64_t c76_t0;             // C76 cycle at the reset (the sound's time base)
	int64_t irq_next;           // C76 cycle of the next 60 Hz timer
} S11Board;

static S11Board *b;
static m37710_t *s_mcu;
static S11Config s_cfg;
static uint32_t s_bank_count;
uint8_t *s11_eeprom;
int *s11_eeprom_dirty;

void s11_set_gun(int i, uint16_t v)
{
	if (b && i >= 0 && i < 4)
		b->gun[i] = v;
}

// ---- the keycus (MAME ns11prot.cpp) ----
static uint16_t key_rand(void)
{
	b->rng = b->rng * 1103515245u + 12345u;
	return (uint16_t)(b->rng >> 16);
}

static uint16_t keycus_r(int offset)
{
	const uint16_t p1 = b->kp1, p2 = b->kp2, p3 = b->kp3;
	switch (s_cfg.keycus) {
	case S11_KEY_C406:   // tekken 2
		if (offset == 0 && p1 == 0x1234 && p2 == 0x5678 && p3 == 0x000f)
			return 0x3256;
		break;
	case S11_KEY_C409:   // soul edge
		if (offset == 7) {
			const int a2 = (p1 - 0x01) & 0x1f;
			const int a3 = (0x20 - p1) & 0x1f;
			const int r = (((p2 & 0x1f) * a2) + ((p3 & 0x1f) * a3)) / 0x1f;
			const int g = ((((p2 >> 5) & 0x1f) * a2) + (((p3 >> 5) & 0x1f) * a3)) / 0x1f;
			const int bl = ((((p2 >> 10) & 0x1f) * a2) + (((p3 >> 10) & 0x1f) * a3)) / 0x1f;
			return (uint16_t)(r | (g << 5) | (bl << 10));
		}
		break;
	case S11_KEY_C410:   // dunk mania
		if (p2 == 0) {
			uint16_t value = p1;
			if (value == 0xfffe)
				value = 410;
			switch (offset) {
			case 1: return (uint16_t)((value / 1) % 10);
			case 2: return (uint16_t)(((value / 100) % 10) | (((value / 1000) % 10) << 8));
			case 3: return (uint16_t)(((value / 10000) % 10) | (((value / 10) % 10) << 8));
			}
		}
		break;
	case S11_KEY_C411:   // prime goal ex
		if (p2 == 0x0000 && (((p1 == 0x0000 || p1 == 0x100) && p3 == 0xff7f) || p1 == 0x7256)) {
			uint16_t value = p3;
			if (p1 != 0x7256)
				value = 411;
			switch (offset) {
			case 0: return (uint16_t)((((value / 10) % 10) << 8) | ((value / 1) % 10));
			case 2: return (uint16_t)((((value / 1000) % 10) << 8) | ((value / 100) % 10));
			case 8: return (uint16_t)((value / 10000) % 10);
			}
		}
		break;
	case S11_KEY_C430:   // xevious 3d/g
		if (p2 == 0x0000 && ((p1 == 0xbfff && p3 == 0x0000) || p3 == 0xe296)) {
			uint16_t value = p1;
			if (p3 != 0xe296)
				value = 430;
			switch (offset) {
			case 1: return (uint16_t)((value / 10000) % 10);
			case 4: return (uint16_t)(((value / 100) % 10) | (((value / 1000) % 10) << 8));
			case 5: return (uint16_t)(((value / 1) % 10) | (((value / 10) % 10) << 8));
			}
		}
		break;
	case S11_KEY_C431:   // dancing eyes
		if (p2 == 0x0000 && (((p1 == 0x0000 || p1 == 0xab50) && p3 == 0x7fff) || p1 == 0x9e61)) {
			uint16_t value = p3;
			if (p1 != 0x9e61)
				value = 431;
			switch (offset) {
			case 0: return (uint16_t)(((value / 1) % 10) | (((value / 10) % 10) << 8));
			case 4: return (uint16_t)(((value / 100) % 10) | (((value / 1000) % 10) << 8));
			case 8: return (uint16_t)((value / 10000) % 10);
			}
		}
		break;
	case S11_KEY_C432:   // pocket racer
		if (p1 == 0x0000 && (((p3 == 0x0000 || p3 == 0x00dc) && p2 == 0xefff) || p3 == 0x2f15)) {
			uint32_t value = p2;
			if (p3 != 0x2f15)
				value = 432;
			switch (offset) {
			case 2: return (uint16_t)(((value / 1) % 10) | (((value / 10) % 10) << 8));
			case 4: return (uint16_t)(((value / 100) % 10) | (((value / 1000) % 10) << 8));
			case 6: return (uint16_t)(((value / 10000) % 10) | (((value / 100000) % 10) << 8));
			}
		}
		break;
	case S11_KEY_C442:   // star sweep
		if (offset == 0 && p1 == 0x0020 && (p2 == 0x0000 || p2 == 0x0021))
			return 0x0000;
		if (offset == 1 && p1 == 0x0020 && (p2 == 0x0020 || p2 == 0x3af2))
			return 0x0000;
		if (offset == 1 && p1 == 0x0020 && p2 == 0x0021)
			return 0xc442;
		break;
	case S11_KEY_C443:   // kosodate quiz my angel 3 / point blank 2
		if (offset == 0 && p1 == 0x0020 && (p2 == 0x0000 || p2 == 0xffff || p2 == 0xffe0))
			return 0x0020;
		if (offset == 1 && p1 == 0x0020 && p2 == 0xffdf)
			return 0x0000;
		if (offset == 1 && p1 == 0x0020 && (p2 == 0xffff || p2 == 0xffe0))
			return 0xc443;
		break;
	}
	return key_rand();
}

static void keycus_w(int offset, uint16_t data)
{
	// the registers each keycus latches: offsets of p1, p2, p3 (-1: none)
	static const int8_t regs[][3] = {
		[S11_KEY_C406] = { 1, 2, 3 }, [S11_KEY_C409] = { 1, 3, 7 }, [S11_KEY_C410] = { 0, 2, -1 },
		[S11_KEY_C411] = { 2, 8, 10 }, [S11_KEY_C430] = { 0, 1, 4 }, [S11_KEY_C431] = { 0, 4, 12 },
		[S11_KEY_C432] = { 0, 2, 6 }, [S11_KEY_C442] = { 0, 1, -1 }, [S11_KEY_C443] = { 0, 1, -1 },
	};
	const int8_t *r = regs[s_cfg.keycus];
	if (offset == r[0])
		b->kp1 = data;
	else if (offset == r[1])
		b->kp2 = data;
	else if (offset == r[2])
		b->kp3 = data;
}

// ---- the ROM banks: eight 1 MB read windows at 0x1f000000 (the core's read tables, 512 KB granularity) ----
static void map_banks(void)
{
	if (!s_cfg.bank || s_cfg.map == S11_MAP_PLAIN)
		return;
	for (int i = 0; i < 8; i++) {
		const uint8_t *p = s_cfg.bank + (b->bank[i] % s_bank_count) * BANK_SIZE;
		psxMemMapRead(0x1f000000u + (uint32_t)i * BANK_SIZE, BANK_SIZE, (u8 *)p);
	}
	// Point Blank 2: the gun board's registers at 0x1f780000 inside the last window: that half on the handler path
	if (s_cfg.map == S11_MAP_PTBLANK2UA)
		psxMemMapRead(0x1f780000u, 0x80000u, NULL);
}

static uint16_t bank_read16(uint32_t a)
{
	if (!s_cfg.bank || s_cfg.map == S11_MAP_PLAIN)
		return 0;
	const uint32_t w = (a - 0x1f000000u) >> 20;
	const uint32_t o = (b->bank[w] % s_bank_count) * BANK_SIZE + (a & (BANK_SIZE - 2));
	return (uint16_t)(s_cfg.bank[o] | (s_cfg.bank[o + 1] << 8));
}

// MAME rom8_w / rom8_64_w / rom8_64_upper_w (the entries kept modulo the region's banks)
static void bank_w(int offset, uint16_t data)
{
	if (s_cfg.map == S11_MAP_ROM8)
		b->bank[offset] = (uint8_t)(((data & 0xc0) >> 4) + (data & 0x03));
	else
		b->bank[offset] = (uint8_t)(((((data & 0xc0) >> 3) + (data & 0x07)) ^ b->bankoffset) & 0xff);
	map_banks();
}

// ---- the main CPU's bus (16 bits wide, as MAME's handlers) ----
static uint16_t gun_r(int offset)
{
	switch (offset) {
	case 0: return b->gun[0];
	case 2: return b->gun[1];
	case 3: return (uint16_t)(b->gun[1] + 1);
	case 4: return b->gun[2];
	case 6: return b->gun[3];
	case 7: return (uint16_t)(b->gun[3] + 1);
	}
	return 0;
}

static uint16_t board_r16(uint32_t a)
{
	if (a >= 0x1fa04000u && a < 0x1fa10000u) {
		const uint32_t o = a - 0x1fa04000u;
		return o < sizeof(b->shared) ? (uint16_t)(b->shared[o] | (b->shared[o + 1] << 8)) : 0;
	}
	if (a >= 0x1fa20000u && a < 0x1fa20020u)
		return keycus_r((int)((a - 0x1fa20000u) >> 1));
	if (a >= 0x1fa30000u && a < 0x1fa31000u)   // AT28C16 on byte lanes 0 and 2 (umask32 0x00ff00ff)
		return b->eeprom[((a - 0x1fa30000u) >> 1) & 0x7ff];
	if (s_cfg.map == S11_MAP_PTBLANK2UA && a >= 0x1f780000u && a < 0x1f780010u)
		return gun_r((int)((a - 0x1f780000u) >> 1));
	if (a < 0x1f800000u)
		return bank_read16(a);
	if (a >= 0x1fc00000u) {
		const uint8_t *r = psxRegs.ptrs.psxR + ((a - 0x1fc00000u) & PSX_ROM_MASK & ~1u);
		return (uint16_t)(r[0] | (r[1] << 8));
	}
	return 0;
}

static void board_w16(uint32_t a, uint16_t d)
{
	if (a >= 0x1fa04000u && a < 0x1fa10000u) {
		const uint32_t o = a - 0x1fa04000u;
		if (o < sizeof(b->shared)) {
			b->shared[o] = (uint8_t)d;
			b->shared[o + 1] = (uint8_t)(d >> 8);
		}
		return;
	}
	if (a >= 0x1fa20000u && a < 0x1fa20020u) {
		keycus_w((int)((a - 0x1fa20000u) >> 1), d);
		return;
	}
	if (a >= 0x1fa30000u && a < 0x1fa31000u) {
		const uint32_t o = ((a - 0x1fa30000u) >> 1) & 0x7ff;
		if (b->eeprom[o] != (uint8_t)d) {
			b->eeprom[o] = (uint8_t)d;
			b->eeprom_dirty = 1;
		}
		return;
	}
	if (a >= 0x1fa10020u && a < 0x1fa10030u && (s_cfg.map == S11_MAP_ROM8 || s_cfg.map == S11_MAP_ROM8_64 ||
	                                            s_cfg.map == S11_MAP_PTBLANK2UA)) {
		bank_w((int)((a - 0x1fa10020u) >> 1), d);
		return;
	}
	if ((a & ~3u) == 0x1f080000u && (s_cfg.map == S11_MAP_ROM8_64 || s_cfg.map == S11_MAP_PTBLANK2UA)) {
		b->bankoffset = ((a - 0x1f080000u) >> 1) * 16;   // (MAME rom8_64_upper_w: offset * 16)
		return;
	}
	// MAME nopw: 0x1fb00000, 0x1fbf6000, the gun board's outputs (lamps, recoil) and "start reading"
}

static uint16_t s11_read16(uint32_t phys) { return board_r16(phys & ~1u); }
static uint8_t s11_read8(uint32_t phys)
{
	const uint16_t v = board_r16(phys & ~1u);
	return (uint8_t)((phys & 1) ? v >> 8 : v);
}
static uint32_t s11_read32(uint32_t phys)
{
	phys &= ~3u;
	return board_r16(phys) | ((uint32_t)board_r16(phys + 2) << 16);
}
static void s11_write16(uint32_t phys, uint32_t v) { board_w16(phys & ~1u, (uint16_t)v); }
static void s11_write8(uint32_t phys, uint32_t v)
{
	// byte writes reach the 16-bit devices as a word with the byte in its lane; the shared RAM keeps the other byte
	const uint32_t a = phys & ~1u;
	if (a >= 0x1fa04000u && a < 0x1fa10000u) {
		const uint32_t o = phys - 0x1fa04000u;
		if (o < sizeof(b->shared))
			b->shared[o] = (uint8_t)v;
		return;
	}
	board_w16(a, (uint16_t)((phys & 1) ? (v & 0xff) << 8 : (v & 0xff)));
}
static void s11_write32(uint32_t phys, uint32_t v)
{
	phys &= ~3u;
	board_w16(phys, (uint16_t)v);
	board_w16(phys + 2, (uint16_t)(v >> 16));
}

// ---- the C76 (MAME c76_map) ----
static int64_t c76_now(void) { return s_mcu->cycles + (s_mcu->insn_icount - s_mcu->icount); }
// the sound's time: the C76's input clock since the reset (s12_sound.c's H8 states, 16934400 Hz)
static uint64_t snd_now(void) { return (uint64_t)(c76_now() - b->c76_t0) * 2; }

static uint16_t c76_port16(int i)
{
	return s_cfg.port[i] >= 0 ? (uint16_t)rbx_port_read(s_cfg.port[i]) : 0;
}

static uint16_t c76_r16(void *ctx, uint32_t a)
{
	(void)ctx;
	if (a >= 0x2000 && a < 0x3000)
		return s12_sound_reg_read((a - 0x2000) >> 1, snd_now());
	if (a >= 0x1000 && a < 0x1008)
		return c76_port16((int)((a - 0x1000) >> 1));
	if (a >= 0x510000 && a < 0x520000)   // (fambowl: bytes with bit 7 set)
		return 0x8080;
	return 0;
}

static uint8_t c76_r(void *ctx, uint32_t a)
{
	const uint16_t v = c76_r16(ctx, a & ~1u);
	return (uint8_t)((a & 1) ? v >> 8 : v);
}

static void c76_w16(void *ctx, uint32_t a, uint16_t v)
{
	(void)ctx;
	if (a >= 0x2000 && a < 0x3000)
		s12_sound_reg_write((a - 0x2000) >> 1, v, snd_now());
	// (0x300000, 0x301000: MAME nopw)
}

static void c76_w(void *ctx, uint32_t a, uint8_t v)
{
	if (a >= 0x2000 && a < 0x3000) {
		const uint32_t off = (a - 0x2000) >> 1;
		const uint16_t old = s12_sound_reg_read(off, snd_now());
		s12_sound_reg_write(off, (a & 1) ? (uint16_t)((old & 0x00ff) | (v << 8)) : (uint16_t)((old & 0xff00) | v), snd_now());
		return;
	}
	(void)ctx;
}

static uint16_t c76_adc(void *ctx, int ch)
{
	(void)ctx;
	return ch >= 0 && ch < 8 && s_cfg.adc[ch] >= 0 ? (uint16_t)(rbx_port_read(s_cfg.adc[ch]) & 0xff) : 0;
}

static void c76_run_until(int64_t target)
{
	const int64_t n = target - s_mcu->cycles - s_mcu->icount;
	if (n > 0)
		m37710_execute(s_mcu, (int)n);
}

extern int rs12_sub_time_on;   // (psxdrv.c, RBX_S12_SUBTIME: the C76's run time, psxdrv's Vita log)
extern uint64_t rs12_sub_us;

static void catch_up_run(void);
static void catch_up(void)
{
	if (rs12_sub_time_on) {
		const uint64_t t0 = rbx_clock_us();
		catch_up_run();
		rs12_sub_us += rbx_clock_us() - t0;
	} else
		catch_up_run();
}

static void catch_up_run(void)
{
	const uint32_t now = psxRegs.cycle;
	const uint32_t t = (now - b->last_cycle) + b->rem;
	b->last_cycle = now;
	b->rem = t & 3;
	b->c76_target += t >> 2;
	while (b->irq_next <= b->c76_target) {   // (MAME's 60 Hz timers: IRQ0 and IRQ2, HOLD_LINE)
		c76_run_until(b->irq_next);
		m37710_set_input(s_mcu, M37710_LINE_IRQ0, 1);
		m37710_set_input(s_mcu, M37710_LINE_IRQ2, 1);
		b->irq_next += C76_IRQ_PERIOD;
	}
	c76_run_until(b->c76_target);
}

static void s11_event(void)
{
	catch_up();
	set_event(PSXINT_S12, S11_QUANTUM);
}

static void s11_vblank(int state) { (void)state; }

S12SoundBatch *s11_sound_frame(const S12SoundBatch *prev)
{
	catch_up();
	return s12_sound_end_frame(snd_now(), prev);
}

// ---- resets ----
static void s11_mem_reset(void)
{
	uint32_t n = s_cfg.main_size;
	if (n > PSX_ROM_SIZE)
		n = PSX_ROM_SIZE;
	memcpy(psxRegs.ptrs.psxR, s_cfg.main, n);
	rs12_hle_lz_head = 0;   // (System 12's game routines run natively: not here)
	memset(b->bank, 0, sizeof(b->bank));
	b->bankoffset = 0;
	map_banks();
}

static void s11_cpu_reset(void)
{
	// the board's devices (MAME device_reset / driver_start): the keycus, the C76, the C352
	b->kp1 = b->kp2 = b->kp3 = 0;
	b->rng = 0;
	memset(b->shared, 0, sizeof(b->shared));
	m37710_reset(s_mcu);
	s_mcu->icount = s_mcu->insn_icount = 0;
	b->c76_t0 = b->c76_target = s_mcu->cycles;
	b->irq_next = b->c76_t0 + C76_IRQ_PERIOD;
	b->last_cycle = psxRegs.cycle;
	b->rem = 0;
	set_event(PSXINT_S12, S11_QUANTUM);
	s12_sound_reset(s_cfg.c352, s_cfg.c352_size);
}

// channel 5: nothing on it (MAME's psxcpu with no handler for it): done at once
static void s11_dma5_done(void)
{
	HW_DMA5_CHCR &= SWAP32(~0x01000000u);
	DMA_INTERRUPT(5);
}
static void s11_dma5(uint32_t madr, uint32_t bcr, uint32_t chcr)
{
	(void)madr; (void)bcr; (void)chcr;
	s11_dma5_done();
}

const psx_board_t s11_board = { s11_read8, s11_read16, s11_read32, s11_write8, s11_write16, s11_write32, s11_mem_reset,
	s11_cpu_reset, s11_dma5, s11_dma5_done, s11_event, s11_vblank, 0x1f000000u, 0x800000u };

// ---- save states: the board, the C76, the C352 batches (s12_state.c's blocks after the PS1 part) ----
static uint32_t board_size(void) { return (uint32_t)sizeof(S11Board); }
static void board_save(void *dst) { memcpy(dst, b, sizeof(S11Board)); }
static void board_load(const void *src)
{
	const uint16_t gun[4] = { b->gun[0], b->gun[1], b->gun[2], b->gun[3] };   // (the inputs are the frontend's)
	memcpy(b, src, sizeof(S11Board));
	memcpy(b->gun, gun, sizeof(gun));
	b->eeprom_dirty = 0;
	map_banks();
}
static uint32_t c76_size(void) { return M37710_STATE_SIZE; }
static void c76_save(void *dst) { memcpy(dst, s_mcu, M37710_STATE_SIZE); }
static void c76_load(const void *src)
{
	memcpy(s_mcu, src, M37710_STATE_SIZE);
	m37710_post_load(s_mcu);
}
static const S12StateBlock s_blocks[3] = {
	{ board_size, board_save, board_load },
	{ c76_size, c76_save, c76_load },
	{ s12_sound_state_size, s12_sound_state_save, s12_sound_state_load },
};

// ---- attach ----
int s11_attach(const S11Config *cfg)
{
	s_cfg = *cfg;
	b = (S11Board *)calloc(1, sizeof(S11Board));
	s_mcu = (m37710_t *)calloc(1, sizeof(m37710_t));
	if (!b || !s_mcu) {
		s11_detach();
		return -1;
	}
	s11_eeprom = b->eeprom;
	s11_eeprom_dirty = &b->eeprom_dirty;
	memset(b->eeprom, 0xff, sizeof(b->eeprom));
	s_bank_count = s_cfg.bank_size / BANK_SIZE;
	if (!s_bank_count)
		s_bank_count = 1;
#ifndef DRC_DISABLE
	{
		extern int rs12_ndrc_subst_n;   // (System 12's recompiler substitutions: none here)
		rs12_ndrc_subst_n = 0;
	}
#endif
	// the C76: its internal ROM at 0xc000, the shared RAM at 0x4000-0xbfff, the program at 0x080000 and 0x200000
	m37710_init(s_mcu);
	s_mcu->rom = s_cfg.bios;
	for (int p = 4; p < 0xc; p++) {
		s_mcu->rpage[p] = b->shared + (p - 4) * 0x1000;
		s_mcu->wpage[p] = b->shared + (p - 4) * 0x1000;
	}
	if (s_cfg.c76 && s_cfg.c76_size)
		for (int p = 0; p < 0x80; p++) {
			const uint8_t *q = s_cfg.c76 + ((uint32_t)p * 0x1000) % s_cfg.c76_size;
			s_mcu->rpage[0x080 + p] = q;
			s_mcu->rpage[0x200 + p] = q;
			s_mcu->rpage[0x280 + p] = q;
		}
	s_mcu->read = c76_r;
	s_mcu->write = c76_w;
	s_mcu->read16 = c76_r16;
	s_mcu->write16 = c76_w16;
	s_mcu->analog_read = c76_adc;
	m37710_set_clock(s_mcu, 16934400);
	s_mcu->idle_skip = 1;   // (the BIOS's wait for its interrupts: MAME C76_SPEEDUP skips it too)
	s12_state_board(s_cfg.set, s_cfg.set, s_blocks, 3);
	return 0;
}

void s11_detach(void)
{
	free(b);
	b = NULL;
	free(s_mcu);
	s_mcu = NULL;
	s11_eeprom = NULL;
	s11_eeprom_dirty = NULL;
	s12_state_board(NULL, NULL, NULL, 0);   // (the state blocks back to System 12's: they named this board's functions)
}
