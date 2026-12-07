/*  Sega Hang-On hardware: Hang-On, Super Hang-On (the Hang-On conversions), Space Harrier, Enduro Racer. Ported from
    MAME src/mame/sega/segahang.cpp, segaic16.cpp (the Hang-On / 16A tilemaps, the palettes), segaic16_road.cpp (the
    Hang-On / Space Harrier road), sega16sp.cpp (the Hang-On and Space Harrier sprites), src/devices/machine/adc0804.cpp
    and src/devices/sound/segapcm.cpp (BSD-3-Clause, copyright-holders: Aaron Giles, David Haywood, Hiromitsu Shioya,
    Olivier Galibert, AJR).
    Two 68000s (6.29 MHz on Hang-On, 10 MHz on the others; the main one maybe an FD1089B, the sub one an FD1094 on the
    Super Hang-On conversion), two 8255s (the sound latch with its handshake to the Z80's NMI, the video control and
    lamps, the sub CPU's reset / IRQ and the ADC select), an ADC0804; the main CPU's IRQ 4 at the vblank (Space Harrier:
    from its i8751, which reads and writes the 68000's memory). The 16A-style tilemaps (4 pages), the road (two bit
    planes from ROM), zooming sprites (Hang-On: 16-bit words of 4 pixels, Space Harrier: 32-bit words of 8), 2048
    colours with shadow / hilight. Sound: a Z80 at 4 MHz with a YM2203 and the discrete SegaPCM, or a YM2151 and the
    315-5218 (two YM2203s on a bootleg). 400x262 at 6.29 MHz, 320x224 shown.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../machine/i8255.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decoband.h"
#include "../machine/fd1089.h"
#include "../machine/fd1094.h"
#include "../machine/segapcm.h"

extern void (*rbx_m68k_cmpild_hook)(int reg, unsigned int imm);
extern void (*rbx_m68k_rte_hook)(void);
extern void (*rbx_m68k_irqack_hook)(int level);

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PIX_CLOCK 6293700          // 25.1748 MHz / 4
#define Z80_CLOCK 4000000          // 8 MHz / 2
#define YM_CLOCK 4000000
#define PCM_RATE 31250             // 4 MHz / 128
#define MCU_CYCLES 666667          // 8 MHz / 12
#define FRAME_MHZ 60055            // 6.2937 MHz / (400 x 262)
#define LINES 262
#define VIS_W 320
#define VIS_H 224
#define ADC_CLOCK 1048950          // 25.1748 MHz / 4 / 6
#define BANDS 4

enum { SND_2203, SND_2151, SND_2203X2 };

// ---- configuration ----
static uint8_t *s_rom, *s_subrom, *s_tiles, *s_spr, *s_road, *s_zrom, *s_pcmrom, *s_zoom;
static uint32_t s_rom_size, s_subrom_size, s_tiles_size, s_spr_size, s_road_size, s_zrom_size, s_pcm_size, s_zoom_size;
static int s_sharrier;           // the Space Harrier board (its map, sprites, road and mixing)
static int s_snd, s_vblank_irq, s_mcu_on;
static int s_fd1094_cpu = -1;    // the CPU with an FD1094 (-1: none)
static uint32_t s_cpu_clock;
static int s_npal;               // the palette's entries (black past them)
static fd1094_t s_fd1094;
static uint16_t *s_opbuf;        // the main CPU's opcodes (FD1089B decrypted, the bootlegs' decrypted copy)
static int s_port_in[4], s_port_adc[4];
static uint8_t s_adc_def[4], s_adc_type[4];
static const uint8_t *s_mcu_rom;
static uint32_t s_mcu_size;

// ---- the state (saved; on the heap while the game runs, ADR-040) ----
static struct hang_state {
	uint16_t workram[0x2000];        // 16 KB
	uint16_t tileram[0x4000];        // (Hang-On 16 KB, Space Harrier 32 KB)
	uint16_t textram[0x800];
	uint16_t spriteram[0x800];       // (Hang-On 2 KB, Space Harrier 4 KB)
	uint16_t paletteram[0x800];
	uint16_t subram[0x2000];
	uint16_t roadram[0x800];
	uint8_t to_sound, sound_reset, nmi, mute, shadow, flip, display_enable, colscroll, rowscroll;
	uint8_t sub_held, sub_int, sub_pulse, adc_select, adc_result, adc_intr, adc_busy, i8751_addr;
	uint8_t adc_val[4];
	uint64_t adc_done, main_time;
	uint64_t sub_time, mcu_time;     // (the sub CPU's cycles (the main CPU's clock), the MCU's)
	uint64_t frame_t, z_ideal;       // (the frame's start: the main CPU's, the Z80's cycles)
	uint64_t cpu_frac, z80_frac, ym_frac;
	uint32_t pcm_acc;
	int32_t pcm_hl, pcm_hr;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static i8255_t s_ppi[2];
static uint8_t s_ctx[2][2048];
static int s_cur;
static uint32_t s_irqp[2];
static m68k_bus_t s_bus_sub;
static mcs51_t s_mcu;

static z80 s_z80;
static int s_zirq;
static uint8_t s_zram[0x800];
static const uint8_t *s_zmap[256];
static segapcm_t s_pcm;
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;
static uint32_t s_ym_rate;

// ---- the two 68000s on one Musashi core ----
static void cpu_switch(int n)
{
	if (n == s_cur)
		return;
	s_irqp[s_cur] = m68k_bus_irq_pending();
	m68k_switch_context(s_ctx[s_cur], s_ctx[n]);
	m68k_bus_select(n ? &s_bus_sub : NULL);
	s_cur = n;
	m68k_bus_set_irq_pending(s_irqp[n]);
	m68k_bus_update_irq();
}

static uint64_t main_now(void) { return b.main_time + (uint64_t)(s_cur == 0 ? m68k_cycles_run() : 0); }

// ---- the FD1094 (the sub CPU of the Super Hang-On conversion) ----
static void fd_update(void)
{
	if (s_fd1094_cpu < 0)
		return;
	m68k_bus_t *bus = s_fd1094_cpu ? &s_bus_sub : &m68k_bus;
	const uint16_t *op = fd1094_opcodes(&s_fd1094, fd1094_state(&s_fd1094));
	bus->op = (const uint8_t *)op;
	bus->op_size = op ? (s_fd1094_cpu ? s_subrom_size : s_rom_size) : 0;
}
static void fd_cmpild(int reg, unsigned int imm)
{
	if (s_cur == s_fd1094_cpu && reg == 0 && (imm & 0xffff) == 0xffff) {
		fd1094_change_state(&s_fd1094, (int)(imm >> 16));
		fd_update();
	}
}
static void fd_rte(void)
{
	if (s_cur != s_fd1094_cpu)
		return;
	fd1094_change_state(&s_fd1094, FD1094_STATE_RTE);
	fd_update();
}
static void fd_irqack(int level)
{
	(void)level;
	if (s_cur != s_fd1094_cpu)
		return;
	fd1094_change_state(&s_fd1094, FD1094_STATE_IRQ);
	fd_update();
}

// ---- the ADC0804 (74 of its clocks a conversion; the input read when it ends) ----
static uint32_t s_adc_cycles;
static void adc_poll(void)
{
	if (b.adc_busy && main_now() >= b.adc_done) {   // conversion_done
		b.adc_busy = 0;
		const int p = s_port_adc[b.adc_select];
		if (p < 0)
			b.adc_result = 0;
		else if (s_adc_type[b.adc_select])
			b.adc_result = b.adc_val[b.adc_select];
		else
			b.adc_result = (uint8_t)rbx_port_read(p);   // (the core moves the sticks as MAME: ADR-258)
		b.adc_intr = 1;
	}
}
static uint8_t adc_r(void)
{
	adc_poll();
	b.adc_intr = 0;
	return b.adc_result;
}
static void adc_w(void)
{
	adc_poll();
	b.adc_intr = 0;
	if (!b.adc_busy) {
		b.adc_busy = 1;
		b.adc_done = main_now() + s_adc_cycles;
	}
}

// ---- MAME's scheduling: timeslices of 1/6000 s (set_maximum_quantum), new ones from the vblank's start and end; in
// each the main CPU first, then the sub CPU, the Z80, the MCU. A main CPU write to the 8255 at 4B (sync_ppi_w's
// synchronize) ends its slice: the others brought to that time, then the write ----
static void z80_bind(void);
static int s_in_main, s_sync_pend, s_sync_off[4];   // (the writes of one instruction kept in order)
static uint8_t s_sync_val[4];

// ---- the 8255s ----
static void z_nmi_line(int state)
{
	if (state && !b.nmi && s_z80.cyc)   // (MAME's z80: no edge before the CPU has run, at the 8255's reset)
		z80_gen_nmi(&s_z80);
	b.nmi = (uint8_t)state;
}
static void ppi0_pa(void *u, uint8_t v) { (void)u; b.to_sound = v; }
static void ppi0_pb(void *u, uint8_t data)   // video_lamps_w
{
	(void)u;
	b.flip = (data >> 7) & 1;
	b.shadow = !(data & 0x40);
	const uint8_t reset = !(data & 0x20);
	if (reset && !b.sound_reset) {   // (held in reset: started again on release)
		const unsigned long cyc = s_z80.cyc;
		z80_init(&s_z80);
		z80_bind();
		s_z80.cyc = cyc;
		b.nmi = 0;
	}
	b.sound_reset = reset;
	b.display_enable = (data >> 4) & 1;
}
static void ppi0_pc(void *u, uint8_t data)   // tilemap_sound_w
{
	(void)u;
	z_nmi_line(!(data & 0x80));
	b.colscroll = !(data & 0x04);
	b.rowscroll = !(data & 0x02);
	b.mute = !(data & 0x01);
}
static void ppi1_pa(void *u, uint8_t data)   // sub_control_adc_w
{
	(void)u;
	b.sub_int = !(data & 0x40);
	const uint8_t held = (data & 0x20) != 0;
	if (held && !b.sub_held)
		b.sub_pulse = 1;
	b.sub_held = held;
	b.adc_select = (data >> 2) & 3;
}
static uint8_t ppi1_in_pc(void *u)   // adc_status_r: the ADC's /INTR on D6
{
	(void)u;
	adc_poll();
	return (uint8_t)((b.adc_intr ? 0 : 1) << 6);
}
static void ppi_setup(void)
{
	memset(s_ppi, 0, sizeof(s_ppi));
	s_ppi[0].out_pa = ppi0_pa;
	s_ppi[0].out_pb = ppi0_pb;
	s_ppi[0].out_pc = ppi0_pc;
	s_ppi[1].out_pa = ppi1_pa;
	s_ppi[1].in_pc = ppi1_in_pc;
	for (int i = 0; i < 2; i++)
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0;
}

// ---- the main CPU (hangon_map / sharrier_map) ----
#define BYTE(arr, a, mask) (((uint8_t *)(arr))[((a) & (mask)) ^ M68K_BYTE_XOR])
// the memory at a main CPU address (host-order words), its size in *mask (size - 1); NULL: not memory
static uint8_t *main_mem(uint32_t a, uint32_t *mask, int *ro)
{
	a &= 0xffffff;
	*ro = 0;
	if (a < 0x40000) {
		*ro = 1;
		*mask = 0x3ffff;
		return s_rom;
	}
	if (!s_sharrier) {
		if (a >= 0x20c000 && a < 0x210000) { *mask = 0x3fff; return (uint8_t *)b.workram; }
		if (a >= 0x400000 && a < 0x404000) { *mask = 0x3fff; return (uint8_t *)b.tileram; }
		if (a >= 0x410000 && a < 0x411000) { *mask = 0xfff; return (uint8_t *)b.textram; }
		if (a >= 0x600000 && a < 0x600800) { *mask = 0x7ff; return (uint8_t *)b.spriteram; }
		if (a >= 0xa00000 && a < 0xa01000) { *mask = 0xfff; return (uint8_t *)b.paletteram; }
		if (a >= 0xc00000 && a < 0xc40000) { *ro = 1; *mask = 0x3ffff; return s_subrom; }
		if (a >= 0xc68000 && a < 0xc69000) { *mask = 0xfff; return (uint8_t *)b.roadram; }
		if (a >= 0xc7c000 && a < 0xc80000) { *mask = 0x3fff; return (uint8_t *)b.subram; }
		return NULL;
	}
	if (a >= 0x040000 && a < 0x044000) { *mask = 0x3fff; return (uint8_t *)b.workram; }
	if (a >= 0x100000 && a < 0x108000) { *mask = 0x7fff; return (uint8_t *)b.tileram; }
	if (a >= 0x108000 && a < 0x109000) { *mask = 0xfff; return (uint8_t *)b.textram; }
	if (a >= 0x110000 && a < 0x111000) { *mask = 0xfff; return (uint8_t *)b.paletteram; }
	if (a >= 0x124000 && a < 0x128000) { *mask = 0x3fff; return (uint8_t *)b.subram; }
	if (a >= 0x130000 && a < 0x131000) { *mask = 0xfff; return (uint8_t *)b.spriteram; }
	if (a >= 0xc68000 && a < 0xc69000) { *mask = 0xfff; return (uint8_t *)b.roadram; }
	return NULL;
}

// the I/O: -1 for the unit at that address (0 PPI 0, 1 the inputs, 2 PPI 1, 3 the ADC), -1 none
static int io_unit(uint32_t a)
{
	if (!s_sharrier) {
		if (a < 0xe00000)
			return -1;
		switch (a & 0x3020) {
		case 0x0000: return 0;
		case 0x1000: return 1;
		case 0x3000: return 2;
		case 0x3020: return 3;
		}
		return -1;
	}
	if ((a & 0xff0000) != 0x140000)
		return -1;
	return (int)((a >> 4) & 3);
}
static uint8_t io_r8(uint32_t a)   // (the low byte lanes; the high ones read 0xff)
{
	const int u = io_unit(a);
	if (u < 0 || !(a & 1))
		return 0xff;
	const int off = (int)((a >> 1) & 3);
	switch (u) {
	case 0: return i8255_read(&s_ppi[0], off);
	case 1: {
		const int p = s_port_in[off];
		return (uint8_t)(p >= 0 ? rbx_port_read(p) : 0xff);
	}
	case 2: return i8255_read(&s_ppi[1], off);
	case 3: return adc_r();
	}
	return 0xff;
}
static void io_w8(uint32_t a, uint8_t v)
{
	const int u = io_unit(a);
	if (u < 0 || !(a & 1))
		return;
	const int off = (int)((a >> 1) & 3);
	switch (u) {
	case 0:   // sync_ppi_w
		if (s_in_main && s_sync_pend < 4) {
			s_sync_off[s_sync_pend] = off;
			s_sync_val[s_sync_pend++] = v;
			m68k_end_timeslice();
		} else
			i8255_write(&s_ppi[0], off, v);
		break;
	case 2: i8255_write(&s_ppi[1], off, v); break;
	case 3: adc_w(); break;
	}
}

static uint8_t main_r8(uint32_t a)
{
	uint32_t mask;
	int ro;
	uint8_t *m = main_mem(a, &mask, &ro);
	if (m)
		return BYTE(m, a, mask);
	return io_r8(a & 0xffffff);
}
static uint16_t main_r16(uint32_t a)
{
	uint32_t mask;
	int ro;
	uint8_t *m = main_mem(a, &mask, &ro);
	if (m)
		return *(uint16_t *)(m + (a & mask & ~1u));
	return (uint16_t)(0xff00 | io_r8((a & 0xffffff) | 1));
}
static void main_w8(uint32_t a, uint8_t v)
{
	uint32_t mask;
	int ro;
	uint8_t *m = main_mem(a, &mask, &ro);
	if (m) {
		if (!ro)
			BYTE(m, a, mask) = v;
		return;
	}
	io_w8(a & 0xffffff, v);
}
static void main_w16(uint32_t a, uint16_t v)
{
	uint32_t mask;
	int ro;
	uint8_t *m = main_mem(a, &mask, &ro);
	if (m) {
		if (!ro)
			*(uint16_t *)(m + (a & mask & ~1u)) = v;
		return;
	}
	io_w8((a & 0xffffff) | 1, (uint8_t)v);
}

// ---- the sub CPU (sub_map: a 19-bit bus) ----
static uint16_t sub_r16(uint32_t a) { (void)a; return 0xffff; }
static uint8_t sub_r8(uint32_t a) { (void)a; return 0xff; }
static void sub_w16(uint32_t a, uint16_t v) { (void)a; (void)v; }
static void sub_w8(uint32_t a, uint8_t v) { (void)a; (void)v; }

// ---- the i8751 (Space Harrier): the 68000's memory through its data space, the 68000's IRQs from port 1 ----
static uint8_t mcu_xdata_r(void *u, uint16_t offset)
{
	(void)u;
	return main_r8((uint32_t)b.i8751_addr << 16 | (uint32_t)(offset ^ 1));
}
static void mcu_xdata_w(void *u, uint16_t offset, uint8_t data)
{
	(void)u;
	const uint32_t addr = (uint32_t)b.i8751_addr << 16 | (uint32_t)(offset ^ 1);
	if (addr == 0x40385)   // (MAME's hack: the MCU clears what the CPU sets)
		return;
	main_w8(addr, data);
}
static void mcu_port_out(void *u, int port, uint8_t data)   // i8751_p1_w (run with the main CPU selected)
{
	(void)u;
	if (port != 1)
		return;
	b.i8751_addr = (uint8_t)(((data >> 6) & 1) << 4 | (data & 0x38) >> 3);
	const int irq = ~data & 7;
	if (irq)
		m68k_bus_hold_irq(irq);
}
static uint8_t mcu_port_in(void *u, int port) { (void)u; (void)port; return 0xff; }

// ---- sound ----
static uint8_t sound_data_r(void)
{
	i8255_pc6_w(&s_ppi[0], 0);   // (the /ACK)
	return b.to_sound;
}
static uint8_t pcm_r(uint8_t o)
{
	if (s_snd != SND_2203)
		return segapcm_r(&s_pcm, o);
	// segapcm_discrete_device::map: 8 voices, their registers at 0x42-0x47 / 0xc4-0xc6 (select 0x38)
	const uint8_t r = o & 0xc7;
	if ((r >= 0x42 && r <= 0x47) || (r >= 0xc4 && r <= 0xc6))
		return segapcm_r(&s_pcm, (uint8_t)((o & 0x38) | (o & 0x87)));
	return s_pcm.ram[o];
}
static void pcm_w(uint8_t o, uint8_t v)
{
	if (s_snd != SND_2203) {
		segapcm_w(&s_pcm, o, v);
		return;
	}
	const uint8_t r = o & 0xc7;
	if ((r >= 0x42 && r <= 0x47) || (r >= 0xc4 && r <= 0xc6))
		segapcm_w(&s_pcm, (uint8_t)((o & 0x38) | (o & 0x87)), v);
	else
		s_pcm.ram[o] = v;
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0xff;
	if (s_snd == SND_2203) {   // sound_map_2203
		if (a >= 0xc000 && a < 0xd000) return s_zram[a & 0x7ff];
		if (a >= 0xd000 && a < 0xe000) return rbx_ym_read(0, a & 1);
		if (a >= 0xe000 && a < 0xf000) return pcm_r((uint8_t)a);
		return 0xff;
	}
	if (a >= 0xf800) return s_zram[a & 0x7ff];   // sound_map_2151
	if (a >= 0xf000) return pcm_r((uint8_t)a);
	return 0xff;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_snd == SND_2203) {
		if (a >= 0xc000 && a < 0xd000) s_zram[a & 0x7ff] = v;
		else if (a >= 0xd000 && a < 0xe000) rbx_ym_write(0, a & 1, v);
		else if (a >= 0xe000 && a < 0xf000) pcm_w((uint8_t)a, v);
		return;
	}
	if (a >= 0xf800) s_zram[a & 0x7ff] = v;
	else if (a >= 0xf000) pcm_w((uint8_t)a, v);
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p & 0xc0) {
	case 0x00: return s_snd != SND_2203 ? rbx_ym_read(0, p & 1) : 0xff;
	case 0x40: return sound_data_r();
	case 0xc0: return s_snd == SND_2203X2 ? rbx_ym_read(1, p & 1) : 0xff;
	}
	return 0xff;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if ((p & 0xc0) == 0x00 && s_snd != SND_2203)
		rbx_ym_write(0, p & 1, v);
	else if ((p & 0xc0) == 0xc0 && s_snd == SND_2203X2)
		rbx_ym_write(1, p & 1, v);
}
static void ym_irq(int state) { s_zirq = state; }
static void z80_bind(void)
{
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.userdata = NULL;
	s_z80.read_map = s_zmap;
}
static void z_run(unsigned long end) { z80_run(&s_z80, end, &s_zirq, 0); }

// the frame's lines: their start in the main CPU's cycles, the Z80's and the YM's cycles
static uint64_t s_lt[LINES + 1];
static int s_zc[LINES], s_ymc[LINES];
static int s_sl;              // the next line the sound finishes
static uint64_t s_zl0;        // the Z80's cycle at that line's start
static void z_to(uint64_t zt)
{
	if (b.sound_reset) {
		if ((long)((unsigned long)zt - s_z80.cyc) > 0)
			s_z80.cyc = (unsigned long)zt;
	} else if ((long)((unsigned long)zt - s_z80.cyc) > 0)
		z_run((unsigned long)zt);
}
static void sound_line(int line);
static void sound_to(uint64_t t)   // the Z80 (and the lines' sound) up to the main CPU's time t
{
	while (s_sl < LINES && s_lt[s_sl + 1] <= t) {
		z_to(s_zl0 + (uint64_t)s_zc[s_sl]);
		s_zl0 += (uint64_t)s_zc[s_sl];
		sound_line(s_sl);
		s_sl++;
	}
	if (s_sl < LINES && t > s_lt[s_sl])
		z_to(s_zl0 + (t - s_lt[s_sl]) * (uint64_t)s_zc[s_sl] / (s_lt[s_sl + 1] - s_lt[s_sl]));
}
static int s_pcm_gain;
static void sound_line(int line)
{
	const uint32_t clocks = (uint32_t)s_ymc[line];
	const int n = rbx_ym_advance_lr(0, clocks, s_mix_l + s_mix_n, s_mix_r + s_mix_n, s_mix_cap - s_mix_n);
	if (s_snd == SND_2203X2)
		rbx_ym_advance_lr(1, clocks, s_mix_l + s_mix_n, s_mix_r + s_mix_n, n);
	for (int k = 0; k < n; k++) {   // (the PCM at 4 MHz / 128, held between its samples)
		if (b.pcm_acc < PCM_RATE) {
			int32_t l, r;
			segapcm_tick(&s_pcm, &l, &r);
			b.pcm_hl = l * s_pcm_gain / 256;
			b.pcm_hr = r * s_pcm_gain / 256;
			b.pcm_acc += s_ym_rate;
		}
		b.pcm_acc -= PCM_RATE;
		s_mix_l[s_mix_n + k] += b.pcm_hl;
		s_mix_r[s_mix_n + k] += b.pcm_hr;
	}
	s_mix_n += n;
}
static void sound_frame_end(void)
{
	rbx_ym_async_take_lr(0, s_mix_l, s_mix_r, s_mix_n);
	if (b.mute)
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put_stereo(0, 0);
	else
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put_stereo(s_mix_l[i], s_mix_r[i]);
	memset(s_mix_l, 0, sizeof(int32_t) * (size_t)s_mix_n);
	memset(s_mix_r, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

// ---- video ----
static struct {
	uint16_t paletteram[0x800];
	uint16_t tileram[0x4000];
	uint16_t textram[0x800];
	uint16_t spriteram[0x800];
	uint16_t roadram[0x800];
	uint8_t display_enable, flip, colscroll, rowscroll, shadow;
	int pal_dirty;
} *s_snap;
static uint16_t s_pal_conv[0x800];
static int s_pal_valid;
static uint8_t s_pal_normal[32], s_pal_shadow[32], s_pal_hilight[32];
static uint8_t *s_roadgfx;   // 256 rows of 512
static uint16_t (*s_sbuf_hp)[VIS_H][VIS_W];
#define s_sbuf (*s_sbuf_hp)

static void palette_init(void)   // sega_16bit_common_base::palette_init (compute_resistor_weights, 6 resistors)
{
	static const double rn[6] = { 3900, 2000, 1000, 1000.0 / 2, 1000.0 / 4, 0 };
	static const double rs[6] = { 3900, 2000, 1000, 1000.0 / 2, 1000.0 / 4, 470 };
	double wn[6], ws[6];
	for (int set = 0; set < 2; set++) {
		const double *r = set ? rs : rn;
		double *w = set ? ws : wn, max = 0;
		for (int n = 0; n < 6; n++) {
			double r0 = 1.0 / 1e12, r1 = 1.0 / 1e12;
			for (int j = 0; j < 6; j++) {
				if (r[j] == 0)
					continue;
				if (j == n)
					r1 += 1.0 / r[j];
				else
					r0 += 1.0 / r[j];
			}
			r0 = 1.0 / r0;
			r1 = 1.0 / r1;
			double v = 255.0 * r0 / (r1 + r0);
			if (v > 255) v = 255;
			w[n] = r[n] != 0 ? v : 0;
			max += w[n];
		}
		const double scale = 255.0 / max;
		for (int n = 0; n < 6; n++)
			w[n] *= scale;
	}
	for (int v = 0; v < 32; v++) {
		double n = 0, s = 0;
		for (int bit = 0; bit < 5; bit++)
			if ((v >> bit) & 1) {
				n += wn[bit];
				s += ws[bit];
			}
		s_pal_normal[v] = (uint8_t)(int)(n + 0.5);
		s_pal_shadow[v] = (uint8_t)(int)(s + 0.5);
		s_pal_hilight[v] = (uint8_t)(int)(s + ws[5] + 0.5);
	}
}

// the tiles unpacked (gfx_8x8x3_planar): a byte a pixel; a code past the end wraps (MAME's tile_data::set)
static uint8_t *s_tdec;
static uint32_t s_tdec_n;
static void decode_tiles(void)
{
	const uint32_t third = s_tiles_size / 3;
	s_tdec_n = third / 8;
	s_tdec = (uint8_t *)malloc((size_t)s_tdec_n * 64 + 64);
	if (!s_tdec || !s_tdec_n)
		return;
	for (uint32_t c = 0; c < s_tdec_n; c++)
		for (int py = 0; py < 8; py++) {
			const uint32_t o = c * 8 + (uint32_t)py;
			const uint8_t p0 = s_tiles[o], p1 = s_tiles[third + o], p2 = s_tiles[2 * third + o];
			for (int px = 0; px < 8; px++) {
				const int bit = 7 - px;
				s_tdec[c * 64 + (uint32_t)py * 8 + (uint32_t)px] =
					(uint8_t)(((p2 >> bit) & 1) << 2 | ((p1 >> bit) & 1) << 1 | ((p0 >> bit) & 1));
			}
		}
}
static inline const uint8_t *tile_row(uint32_t code, int py) { return s_tdec + (code % s_tdec_n) * 64 + (uint32_t)py * 8; }

static void road_decode(void)   // segaic16_road_hangon_decode
{
	const uint32_t len = s_road_size;
	for (int y = 0; y < 256; y++) {
		const uint8_t *src = s_road + (((uint32_t)(y & 0xff) * 0x40) % len);
		uint8_t *dst = s_roadgfx + y * 512;
		for (int x = 0; x < 512; x++)
			dst[x] = (uint8_t)((((src[x >> 3] >> (~x & 7)) & 1) << 0) | (((src[(x >> 3) + 0x4000] >> (~x & 7)) & 1) << 1));
	}
}

// one line of the road (segaic16_road_hangon_draw: colour bases 0x038, 0x7c0)
static void road_line(int y, uint16_t *dest)
{
	const uint16_t *roadram = s_snap->roadram;
	const uint16_t control = roadram[0x000 + y];
	const int hpos = roadram[0x100 + (control & 0xff)];
	const uint16_t color0 = roadram[0x200 + (control & 0xff)];
	const uint16_t color1 = roadram[0x300 + (control & 0xff)];
	const uint8_t *src = s_roadgfx + (control & 0xff) * 512;
	int ctr9m = hpos & 7, ctr9n9p = (hpos >> 3) & 0xff, ff9j1 = (hpos >> 11) & 1, ff9j2 = 1, ss8j = 0;
	for (int x = -24; x < VIS_W; x++) {
		const int ena = ctr9m == 7;
		if ((ctr9n9p & 0xff) == 0xff)
			ff9j1 = 0;
		if (!(control & 0x100))
			ff9j1 = 1;
		if (!s_sharrier && !(control & 0x200))
			ff9j2 = 1;
		int md = 3;
		if ((!s_sharrier || !(control & 0x200)) && (ctr9n9p & 0xc0) == 0xc0)
			md = (ss8j & 1) ? src[((ctr9n9p & 0x3f) << 3) | ctr9m] : src[((ctr9n9p & 0x3f) << 3) | (ctr9m ^ 7)];
		const int select = (ss8j >> 3) & 1;
		int color;
		if (ff9j2 && md == 3)
			color = ((color0 >> (select ? 0 : 8)) & 0x3f) | 0x7c0;
		else {
			if ((color1 & 0x80) && md == 3)
				md = 0;
			color = (color1 >> ((md << 1) | select)) & 1;
			color |= select << 3;
			color |= md << 1;
			color |= 0x038;
		}
		if (x >= 0)
			dest[x] = (uint16_t)color;
		ctr9m = (ctr9m + 1) & 7;
		if (ena)
			ctr9n9p = ff9j1 ? ctr9n9p + 1 : ctr9n9p - 1;
		ff9j2 = !(!ff9j1 && (ss8j & 0x80));
		ss8j = (ss8j << 1) | ff9j1;
	}
}

// one layer's line of the Hang-On tilemaps (tilemap_16a_draw_layer, 4 pages, colour base 0): drawn where the pen is
// not 0 (d NULL: only the priorities), pri |= lo for the tiles of category 0, hi for category 1
static void layer_line(int which, int y, uint16_t *d, uint8_t *pri, uint8_t lo, uint8_t hi)
{
	const uint16_t *textram = s_snap->textram;
	const uint16_t xscroll = textram[0xff8 / 2 + which] & 0x1ff, yscroll = textram[0xf24 / 2 + which] & 0x0ff;
	uint16_t pages = textram[(s_snap->flip ? 0xe8e / 2 : 0xe9e / 2) - which];
	pages = (uint16_t)((((pages >> 4) & 0x0707) | ((pages << 4) & 0x7070)) & 0x3333);
	uint16_t effx = s_snap->rowscroll ? (textram[0xf80 / 2 + (y / 8) * 2 + which] & 0x1ff) : xscroll;
	effx = (uint16_t)((0xc8 - effx) & 0x3ff);
	for (int x = 0; x < VIS_W;) {
		int ey = yscroll, n = VIS_W - x;
		if (s_snap->colscroll) {   // (columns of 16 pixels)
			ey = textram[0xf30 / 2 + (x / 16) * 2 + which] & 0x0ff;
			n = 16 - (x & 15);
		}
		const int vy = (y + ey) & 0x1ff, py = vy & 0xff;
		const int pbase = ((vy >> 8) & 1) * 8;
		const int end = x + n;
		while (x < end) {
			const int vx = (x + effx) & 0x3ff, px = vx & 0x1ff;
			const int page = (pages >> (pbase + ((vx >> 9) & 1) * 4)) & 15;
			const uint16_t data = s_snap->tileram[(page & 3) * 64 * 32 + (py >> 3) * 64 + (px >> 3)];
			const uint32_t code = (uint32_t)(((data >> 1) & 0x1000) | (data & 0xfff));
			const uint16_t cb = (uint16_t)(((data >> 5) & 0x7f) * 8);
			const uint8_t pv = (data & 0x1000) ? hi : lo;
			const uint8_t *row = tile_row(code, py & 7);
			int k = 8 - (px & 7);
			if (k > end - x)
				k = end - x;
			for (int i = 0; i < k; i++) {
				const uint8_t p = row[(px & 7) + i];
				if (p) {
					if (d)
						d[x + i] = (uint16_t)(cb + p);
					pri[x + i] |= pv;
				}
			}
			x += k;
		}
	}
}

// the sprites of a band [y0, y1) into s_sbuf (sega_hangon_sprite_device / sega_sharrier_sprite_device::draw: origin
// x 189, y -1)
static void draw_sprites(int y0, int y1)
{
	for (int y = y0; y < y1; y++)
		for (int x = 0; x < VIS_W; x++)
			s_sbuf[y][x] = 0xffff;
	const int minx = 189, maxx = 189 + VIS_W - 1;
	const uint8_t *zoom = s_zoom;
	const int nwords = s_sharrier ? 0x800 : 0x400;
	const uint16_t *ram = s_snap->spriteram;
	const uint8_t numbanks = (uint8_t)(s_spr_size / (s_sharrier ? 0x20000 : 0x10000));
	for (const uint16_t *data = ram; data < ram + nwords; data += 8) {
		const int bottom = data[0] >> 8;
		if (bottom > 0xf0)
			break;
		const int top = data[0] & 0xff;
		int bank, colpri, pitch, hzoom, vzoom;
		const int xpos = data[1] & 0x1ff;
		uint16_t addr = data[3];
		if (!s_sharrier) {
			bank = (data[1] >> 12) & 0xf;
			pitch = (int16_t)data[2];
			colpri = (((data[4] >> 8) & 0x3f) << 4) | ((data[4] & 3) << 10);
			vzoom = (data[4] >> 2) & 0x3f;
			hzoom = vzoom << 1;
		} else {
			bank = (data[1] >> 12) & 7;
			colpri = ((data[2] >> 8) & 0xff) << 4;
			pitch = (data[2] & 0x40) ? (int)(data[2] & 0x7f) - 0x80 : (int)(data[2] & 0x7f);
			hzoom = ((data[4] >> 8) & 0x3f) << 1;
			vzoom = data[4] & 0x3f;
		}
		if (top >= bottom)
			continue;
		if (numbanks)
			bank %= numbanks;
		int zaddr = (vzoom & 0x38) << 5;
		const int zmask = 1 << (vzoom & 7);
		for (int y = top; y < bottom; y++) {
			addr = (uint16_t)(addr + pitch);
			if (zaddr < (int)s_zoom_size && (zoom[zaddr] & zmask))
				addr = (uint16_t)(addr + pitch);
			zaddr++;
			const int sy = y + 1;
			if (sy < y0 || sy >= y1)
				continue;
			uint16_t *dest = s_sbuf[sy] - minx;
			int xacc = 0, x = xpos;
			if (!s_sharrier) {
				const uint16_t *sd = (const uint16_t *)s_spr + 0x8000 * bank;
				const int flip = (addr & 0x8000) != 0;
				uint16_t a7 = flip ? (uint16_t)(addr + 1) : (uint16_t)(addr - 1);
				while (x <= maxx) {
					a7 = flip ? (uint16_t)(a7 - 1) : (uint16_t)(a7 + 1);
					const uint16_t pixels = sd[a7 & 0x7fff];
					int pix = 0;
					for (int i = 0; i < 4; i++) {
						pix = (pixels >> (flip ? 4 * i : 12 - 4 * i)) & 15;
						xacc = (xacc & 0xff) + hzoom;
						if (xacc < 0x100) {
							if (x >= minx && x <= maxx && pix != 0 && pix != 15)
								dest[x] = (uint16_t)(colpri | pix);
							x++;
						}
					}
					if (pix == 15)
						break;
				}
			} else {
				const uint32_t *sd = (const uint32_t *)s_spr + 0x8000 * bank;
				const int flip = (addr & 0x8000) != 0;
				uint16_t a7 = flip ? (uint16_t)(addr + 1) : (uint16_t)(addr - 1);
				while (x <= maxx) {
					a7 = flip ? (uint16_t)(a7 - 1) : (uint16_t)(a7 + 1);
					const uint32_t pixels = sd[a7 & 0x7fff];
					int pix = 0;
					for (int i = 0; i < 8; i++) {
						pix = (int)((pixels >> (flip ? 4 * i : 28 - 4 * i)) & 15);
						xacc = (xacc & 0xff) + hzoom;
						if (xacc < 0x100) {
							if (x >= minx && x <= maxx && pix != 0 && pix != 15)
								dest[x] = (uint16_t)(colpri | pix);
							x++;
						}
					}
					if (pix == 15)
						break;
				}
			}
		}
	}
}

static void hang_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	if (!s_snap->display_enable) {
		for (int y = y0; y < y1; y++)
			for (int x = 0; x < VIS_W; x++)
				rbx_video.bitmap[y * rbx_video.pitch + x] = (uint16_t)s_npal;
		return;
	}
	draw_sprites(y0, y1);
	uint8_t pri[VIS_W];
	for (int y = y0; y < y1; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		memset(pri, 0, sizeof(pri));
		// (a foreground road line (PLYCONT != 0) covers the whole line: the layers under it leave their priorities)
		const int fg = ((s_snap->roadram[y] >> 10) & 3) != 0;
		if (!fg)
			road_line(y, d);
		uint16_t *ld = fg ? NULL : d;
		layer_line(1, y, ld, pri, 0x01, 0x02);
		layer_line(0, y, ld, pri, 0x02, 0x04);
		if (fg)
			road_line(y, d);
		// the text (64x28, scrolled 192 pixels left)
		const uint16_t *text = &s_snap->textram[(y >> 3) * 64];
		for (int x = 0; x < VIS_W; x++) {
			const int tx = x + 192;
			const uint16_t data = text[(tx >> 3) & 63];
			const uint8_t pt = tile_row((uint32_t)(data & 0xff), y & 7)[tx & 7];
			if (pt) {
				d[x] = (uint16_t)(((data >> 8) & 7) * 8 + pt);
				pri[x] |= 0x08;
			}
		}
		const uint16_t *sp = s_sbuf[y];
		if (!s_sharrier) {
			const int sh = s_snap->shadow ? 2 * 0x800 : 0x800;
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t pix = sp[x];
				if (pix == 0xffff || (1 << (pix >> 10)) <= pri[x])
					continue;
				if ((pix & 0x3f0) == 0x3f0)
					d[x] = (uint16_t)(d[x] + sh);
				else
					d[x] = (uint16_t)(0x400 | (pix & 0x3ff));
			}
		} else
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t pix = sp[x];
				if (pix == 0xffff || (1 << (((pix >> 9) & 2) | 1)) <= pri[x])
					continue;
				if ((pix & 0x80f) == 0x00a)
					d[x] = (uint16_t)(d[x] + 0x800);
				else
					d[x] = (uint16_t)(0x400 | (pix & 0x3ff));
			}
	}
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, hang_band };
static int hang_help(int helper) { return decoband_help(&s_bands, helper); }

static inline uint32_t rgb(const uint8_t *t, int r, int g, int bb) { return (uint32_t)(t[r] << 16 | t[g] << 8 | t[bb]); }
static void hang_render(void)
{
	if (s_snap->pal_dirty || !s_pal_valid) {
		for (int i = 0; i < 0x800; i++) {
			const uint16_t v = s_snap->paletteram[i];
			if (s_pal_valid && s_pal_conv[i] == v)
				continue;
			s_pal_conv[i] = v;
			const int r = ((v >> 12) & 1) | ((v << 1) & 0x1e), g = ((v >> 13) & 1) | ((v >> 3) & 0x1e),
			          bb = ((v >> 14) & 1) | ((v >> 7) & 0x1e);
			rbx_video.palette[i] = rgb(s_pal_normal, r, g, bb);
			if (!s_sharrier) {   // hangon_paletteram_w: the shadow and hilight sets apart
				rbx_video.palette[i + 0x800] = rgb(s_pal_shadow, r, g, bb);
				rbx_video.palette[i + 0x1000] = rgb(s_pal_hilight, r, g, bb);
			} else   // paletteram_w: the shadow / hilight bit
				rbx_video.palette[i + 0x800] = (v & 0x8000) ? rgb(s_pal_hilight, r, g, bb) : rgb(s_pal_shadow, r, g, bb);
		}
		rbx_video.palette[s_npal] = 0;
		s_pal_valid = 1;
		s_snap->pal_dirty = 0;
	}
	decoband_run(&s_bands);
}

static void vblank_draw(void)
{
	rbx_video_wait_idle();
	if (memcmp(s_snap->paletteram, b.paletteram, sizeof(b.paletteram))) {
		memcpy(s_snap->paletteram, b.paletteram, sizeof(b.paletteram));
		s_snap->pal_dirty = 1;
	}
	memcpy(s_snap->tileram, b.tileram, sizeof(b.tileram));
	memcpy(s_snap->textram, b.textram, sizeof(b.textram));
	memcpy(s_snap->spriteram, b.spriteram, sizeof(b.spriteram));
	memcpy(s_snap->roadram, b.roadram, sizeof(b.roadram));
	s_snap->display_enable = b.display_enable;
	s_snap->flip = b.flip;
	s_snap->colscroll = b.colscroll;
	s_snap->rowscroll = b.rowscroll;
	s_snap->shadow = b.shadow;
	rbx_video_frame_done();
}

// ---- the analog controls (as Out Run's: the pedals from buttons 1 / 2, back to rest when let go; the wheel and the
// sticks moved by the core as MAME's, ADR-258) ----
static void analog_frame(void)
{
	for (int i = 0; i < 4; i++) {
		if (s_port_adc[i] < 0 || s_adc_type[i] < 3)
			continue;
		const int def = s_adc_def[i];
		const int gas = s_adc_type[i] == 3, step = gas ? 20 : 40;
		const int on = (rbx_input_bits(1) & (gas ? RBX_IN_B1 | RBX_IN_PEDAL1 : RBX_IN_B2 | RBX_IN_PEDAL2)) ||
		               (gas && rbx_analog(1, RBX_IPT_PEDAL) > 2);
		int v = b.adc_val[i] + (on ? step : -step);
		v = v < def ? def : v > 255 ? 255 : v;
		b.adc_val[i] = (uint8_t)v;
	}
}

// ---- init / frame ----
static void hang_reset(void)
{
	memset(s_bp, 0, sizeof(*s_bp));
	for (int i = 0; i < 4; i++)
		b.adc_val[i] = s_adc_def[i];
	memset(s_zram, 0, sizeof(s_zram));
	memset(s_pcm.v, 0, sizeof(s_pcm.v));
	memset(s_pcm.ram, 0xff, sizeof(s_pcm.ram));
	z80_init(&s_z80);
	z80_bind();
	s_zirq = 0;
	rbx_ym_reset(0);
	if (s_snd == SND_2203X2)
		rbx_ym_reset(1);
	s_mix_n = 0;
	if (s_fd1094_cpu >= 0) {
		fd1094_change_state(&s_fd1094, FD1094_STATE_RESET);
		fd_update();
	}
	m68k_bus_select(NULL);
	s_cur = 0;
	// the sub CPU, then the main one (left selected)
	m68k_bus_select(&s_bus_sub);
	m68k_bus_irq_reset();
	s_bus_sub.irq_asserted = 0;
	m68k_pulse_reset();
	m68k_get_context(s_ctx[1]);
	s_irqp[1] = 0;
	m68k_bus_select(NULL);
	m68k_bus_irq_reset();
	m68k_bus.irq_asserted = 0;
	m68k_pulse_reset();
	s_irqp[0] = 0;
	ppi_setup();
	i8255_reset(&s_ppi[0]);
	i8255_reset(&s_ppi[1]);
	if (s_mcu_on) {
		mcs51_init(&s_mcu, s_mcu_rom, s_mcu_size);
		s_mcu.xdata_r = mcu_xdata_r;
		s_mcu.xdata_w = mcu_xdata_w;
		s_mcu.port_in = mcu_port_in;
		s_mcu.port_out = mcu_port_out;
		mcs51_reset(&s_mcu);
	}
	s_pal_valid = 0;
}

static void hang_exit(void)
{
	m68k_bus_select(NULL);
	s_cur = 0;
	m68k_bus.op = NULL;
	m68k_bus.op_size = 0;
	if (s_fd1094_cpu >= 0) {
		rbx_m68k_cmpild_hook = NULL;
		rbx_m68k_rte_hook = NULL;
		rbx_m68k_irqack_hook = NULL;
	}
	fd1094_exit(&s_fd1094);
	s_fd1094_cpu = -1;
	free(s_opbuf);
	s_opbuf = NULL;
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix_l);
	free(s_mix_r);
	s_mix_l = s_mix_r = NULL;
	free(s_tdec);
	s_tdec = NULL;
	free(s_roadgfx);
	s_roadgfx = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_sbuf_hp);
	s_sbuf_hp = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int has_prefix(const char *m, const char *p) { return strncmp(m, p, strlen(p)) == 0; }

static int hang_init(const rbx_game *g)
{
	const char *m = g->machine;
	if (!s_bp && !(s_bp = calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	const int hangon = has_prefix(m, "hangon:");
	const int shangupb = has_prefix(m, "shangupb:") || has_prefix(m, "shangonro:");
	s_sharrier = !hangon && !shangupb;
	s_mcu_on = has_prefix(m, "sharrier:");
	s_vblank_irq = !s_mcu_on;
	s_cpu_clock = hangon ? PIX_CLOCK : 10000000;
	s_snd = (shangupb || has_prefix(m, "enduror:") || has_prefix(m, "endurord:")) ? SND_2151
	      : has_prefix(m, "endurob2:") ? SND_2203X2 : SND_2203;
	s_fd1094_cpu = has_prefix(m, "shangonro:") ? 1 : -1;
	s_npal = s_sharrier ? 0x1000 : 0x1800;
	s_adc_cycles = (uint32_t)((uint64_t)74 * s_cpu_clock / ADC_CLOCK);
	uint32_t sz;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_subrom = rbx_region("subcpu", &s_subrom_size);
	s_tiles = rbx_region("gfx1", &s_tiles_size);
	s_spr = rbx_region("sprites", &s_spr_size);
	s_road = rbx_region("segaic16road", &s_road_size);
	s_zrom = rbx_region("soundcpu", &s_zrom_size);
	s_pcmrom = rbx_region("pcm", &s_pcm_size);
	s_zoom = rbx_region("sprites:zoom", &s_zoom_size);
	s_mcu_rom = s_mcu_on ? rbx_region("mcu", &s_mcu_size) : NULL;
	if (!s_rom || s_rom_size < 0x40000 || !s_subrom || s_subrom_size < 0x40000 || !s_tiles || !s_spr || !s_road ||
	    s_road_size < 0x8000 || !s_zrom || !s_pcmrom || !s_zoom || (s_mcu_on && !s_mcu_rom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		hang_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_bus_swap16(s_subrom, s_subrom_size);
	if (!s_sharrier)   // (ROM_REGION16_BE: read as words)
		m68k_bus_swap16(s_spr, s_spr_size);
	free(s_opbuf);
	s_opbuf = NULL;
	if (has_prefix(m, "enduror:") || has_prefix(m, "enduror1:")) {   // the FD1089B
		const uint8_t *key = rbx_region("maincpu:key", &sz);
		s_opbuf = (uint16_t *)malloc(s_rom_size);
		if (!key || sz < 0x2000 || !s_opbuf) {
			rbx_fail("%s: no FD1089 key", g->set);
			hang_exit();
			return -1;
		}
		fd1089_decrypt(1, (uint16_t *)s_rom, s_rom_size, key, s_opbuf);
	} else if (has_prefix(m, "endurobl:") || has_prefix(m, "endurob2:")) {   // init_endurobl / init_endurob2
		s_opbuf = (uint16_t *)calloc(1, 0x40000);
		if (!s_opbuf) {
			rbx_fail("%s: out of memory", g->set);
			hang_exit();
			return -1;
		}
		uint8_t *op = (uint8_t *)s_opbuf;
		if (has_prefix(m, "endurobl:")) {
			memcpy(op + 0x00000, s_rom + 0x30000, 0x10000);
			memcpy(op + 0x10000, s_rom + 0x10000, 0x20000);
		} else
			memcpy(op, s_rom, 0x30000);
	}
	memset(&s_fd1094, 0, sizeof(s_fd1094));
	if (s_fd1094_cpu >= 0) {
		const uint8_t *key = rbx_region("subcpu:key", &sz);
		if (!key || sz < 0x2000) {
			rbx_fail("%s: no FD1094 key", g->set);
			hang_exit();
			return -1;
		}
		fd1094_init(&s_fd1094, (const uint16_t *)s_subrom, s_subrom_size, key);
	}
	decode_tiles();
	s_roadgfx = (uint8_t *)malloc(256 * 512);
	s_snap = calloc(1, sizeof(*s_snap));
	s_sbuf_hp = malloc(sizeof(*s_sbuf_hp));
	if (!s_tdec || !s_tdec_n || !s_roadgfx || !s_snap || !s_sbuf_hp) {
		rbx_fail("%s: out of memory", g->set);
		hang_exit();
		return -1;
	}
	road_decode();
	palette_init();
	{
		s_pcm.rom = s_pcmrom;
		uint32_t p2 = 1;
		while (p2 < s_pcm_size)
			p2 <<= 1;
		s_pcm.mask = p2 - 1;
		s_pcm.bankshift = 12;   // (315-5218 BANK_512; the discrete one has no bank)
		s_pcm.bankmask = s_snd == SND_2203 ? 0 : 0x70;
	}
	{
		static const char *const hdig[4] = { "SERVICE", "COINAGE", "DSW", "UNKNOWN" };   // hangon_inputs_r
		static const char *const sdig[4] = { "SERVICE", "UNKNOWN", "COINAGE", "DSW" };   // sharrier_inputs_r
		for (int i = 0; i < 4; i++)
			s_port_in[i] = rbx_port_find(s_sharrier ? sdig[i] : hdig[i]);
		for (int i = 0; i < 4; i++) {
			char tag[8];
			snprintf(tag, sizeof(tag), "ADC%d", i);
			s_port_adc[i] = rbx_port_find(tag);
			s_adc_def[i] = 0;
			s_adc_type[i] = 0;
			for (const rbx_ipt_port *pt = g->ports; pt && pt->tag; pt++)
				if (!strcmp(pt->tag, tag) && pt->count) {
					const rbx_ipt_field *f = &g->fields[pt->first];
					s_adc_def[i] = (uint8_t)f->def;
					s_adc_type[i] = f->type == RBX_IPT_PEDAL ? 3 : f->type == RBX_IPT_PEDAL2 ? 4 : 0;
				}
		}
	}
	// sound: YM2203 (SSG 0.05, FM 0.15) and the PCM 0.40; YM2151 0.30 and the PCM 0.70
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.clock = YM_CLOCK;
	yc.irq = ym_irq;
	if (s_snd == SND_2151) {
		yc.type = RBX_YM2151;
		yc.gain[0] = yc.gain[1] = 77;
		s_pcm_gain = 179;
	} else {
		yc.type = RBX_YM2203;
		yc.gain[0] = yc.gain[1] = yc.gain[2] = 13;
		yc.gain[3] = 38;
		s_pcm_gain = 102;
	}
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 2)) {
		rbx_fail("%s: out of memory", g->set);
		hang_exit();
		return -1;
	}
	if (s_snd == SND_2203X2) {
		yc.irq = NULL;
		if (rbx_ym_init(1, &yc)) {
			rbx_fail("%s: out of memory", g->set);
			hang_exit();
			return -1;
		}
	}
	s_ym_rate = rbx_ym_rate(0);
	s_mix_cap = (int)(s_ym_rate / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix_l || !s_mix_r || rbx_audio_setup_stereo(s_ym_rate) || rbx_video_setup(VIS_W, VIS_H, s_npal + 1)) {
		rbx_fail("%s: out of memory", g->set);
		hang_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0x80 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	for (uint32_t p = 0; p < 16; p++) {
		if (s_snd == SND_2203)
			s_zmap[0xc0 + p] = s_zram + (p & 7) * 256;
		else if (p >= 8)
			s_zmap[0xf0 + p] = s_zram + (p & 7) * 256;
	}
	if (m68k_context_size() > sizeof(s_ctx[0])) {
		rbx_fail("%s: CPU context too large", g->set);
		hang_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_reset_instr_callback(NULL);
	// the main CPU: the memory mapped straight, the rest through the handlers
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x03ffff, s_rom, 0x40000, 1, 0);
	if (!s_sharrier) {
		m68k_bus_map(0x20c000, 0x20ffff, b.workram, 0x4000, 1, 1);
		m68k_bus_map(0x400000, 0x403fff, b.tileram, 0x4000, 1, 1);
		m68k_bus_map(0x410000, 0x410fff, b.textram, 0x1000, 1, 1);
		m68k_bus_map(0x600000, 0x6007ff, b.spriteram, 0x800, 1, 1);
		m68k_bus_map(0xa00000, 0xa00fff, b.paletteram, 0x1000, 1, 1);
		m68k_bus_map(0xc00000, 0xc3ffff, s_subrom, 0x40000, 1, 0);
		m68k_bus_map(0xc7c000, 0xc7ffff, b.subram, 0x4000, 1, 1);
	} else {
		m68k_bus_map(0x040000, 0x043fff, b.workram, 0x4000, 1, 1);
		m68k_bus_map(0x100000, 0x107fff, b.tileram, 0x8000, 1, 1);
		m68k_bus_map(0x108000, 0x108fff, b.textram, 0x1000, 1, 1);
		m68k_bus_map(0x110000, 0x110fff, b.paletteram, 0x1000, 1, 1);
		m68k_bus_map(0x124000, 0x127fff, b.subram, 0x4000, 1, 1);
		m68k_bus_map(0x130000, 0x130fff, b.spriteram, 0x1000, 1, 1);
	}
	m68k_bus_map(0xc68000, 0xc68fff, b.roadram, 0x1000, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	if (s_opbuf) {
		m68k_bus.op = (const uint8_t *)s_opbuf;
		m68k_bus.op_size = has_prefix(m, "endurobl:") || has_prefix(m, "endurob2:") ? 0x40000 : s_rom_size;
	}
	// the sub CPU (a 19-bit bus: mirrored every 512 KB)
	m68k_bus_select(&s_bus_sub);
	m68k_bus_reset_map();
	for (uint32_t mir = 0; mir < 0x1000000; mir += 0x80000) {
		m68k_bus_map(mir + 0x00000, mir + 0x3ffff, s_subrom, 0x40000, 1, 0);
		m68k_bus_map(mir + 0x68000, mir + 0x68fff, b.roadram, 0x1000, 1, 1);
		m68k_bus_map(mir + 0x7c000, mir + 0x7ffff, b.subram, 0x4000, 1, 1);
	}
	s_bus_sub.read8 = sub_r8;
	s_bus_sub.read16 = sub_r16;
	s_bus_sub.write8 = sub_w8;
	s_bus_sub.write16 = sub_w16;
	m68k_bus_select(NULL);
	if (s_fd1094_cpu >= 0) {
		rbx_m68k_cmpild_hook = fd_cmpild;
		rbx_m68k_rte_hook = fd_rte;
		rbx_m68k_irqack_hook = fd_irqack;
	}
	hang_reset();
	return 0;
}

// the other CPUs up to the main CPU's time t (the sub CPU, the Z80, the MCU: run with the main CPU selected, its IRQs
// held there)
static void run_others(uint64_t t)
{
	if (b.sub_time < t) {
		cpu_switch(1);
		if (b.sub_pulse) {   // (the reset line: the device reset, the FD1094 back to its reset state)
			b.sub_pulse = 0;
			if (s_fd1094_cpu == 1) {
				fd1094_change_state(&s_fd1094, FD1094_STATE_RESET);
				fd_update();
			}
			m68k_pulse_reset();
		}
		m68k_bus_set_line(4, b.sub_int);
		if (b.sub_held)
			b.sub_time = t;
		else {
			s_in_main = 0;
			b.sub_time += (uint64_t)m68k_execute((int)(t - b.sub_time));
		}
		cpu_switch(0);
	}
	sound_to(t);
	if (s_mcu_on) {
		const uint64_t mt = t * MCU_CYCLES / s_cpu_clock;
		if (b.mcu_time < mt)
			b.mcu_time += (uint64_t)mcs51_execute(&s_mcu, (int)(mt - b.mcu_time));
	}
}

// the CPUs in slices up to the main CPU's time end (a timer's: a slice ends there)
static uint32_t s_quantum;
static void run_to(uint64_t end)
{
	while (b.main_time < end) {
		uint64_t q = s_quantum;
		if (s_mcu_on && b.main_time < s_cpu_clock / 100)   // (i8751_sync: a perfect quantum for 10 ms after reset)
			q = 16;
		const uint64_t target = b.main_time + q < end ? b.main_time + q : end;
		cpu_switch(0);
		s_in_main = 1;
		s_sync_pend = 0;
		while (b.main_time < target && !s_sync_pend)
			b.main_time += (uint64_t)m68k_execute((int)(target - b.main_time));
		s_in_main = 0;
		run_others(b.main_time);
		for (int k = 0; k < s_sync_pend; k++)   // (ppi_sync)
			i8255_write(&s_ppi[0], s_sync_off[k], s_sync_val[k]);
		s_sync_pend = 0;
	}
}

static void hang_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	analog_frame();
	// (Space Harrier: slices of 1/16000 s match MAME's frames better than its 1/6000 s quantum, the MCU's IRQs to the
	// 68000 seen sooner; ADR-318)
	s_quantum = s_cpu_clock / (s_mcu_on ? 16000 : 6000);
	uint64_t t = b.frame_t;
	for (int l = 0; l < LINES; l++) {
		s_lt[l] = t;
		t += (uint64_t)rbx_line_cycles(&b.cpu_frac, s_cpu_clock, FRAME_MHZ, LINES);
		s_zc[l] = rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		s_ymc[l] = rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
	}
	s_lt[LINES] = t;
	s_sl = 0;
	s_zl0 = b.z_ideal;
	cpu_switch(0);
	if (s_mcu_on)   // (the vblank's end)
		mcs51_set_input(&s_mcu, MCS51_INT0_LINE, 0);
	run_to(s_lt[VIS_H]);
	cpu_switch(0);
	vblank_draw();   // the frame drawn at the vblank's start, its IRQ 4 (Space Harrier: the MCU's INT0)
	if (s_vblank_irq)
		m68k_bus_hold_irq(4);
	if (s_mcu_on)
		mcs51_set_input(&s_mcu, MCS51_INT0_LINE, 1);
	run_to(s_lt[LINES]);
	sound_to(s_lt[LINES]);
	cpu_switch(0);
	b.frame_t = s_lt[LINES];
	b.z_ideal = s_zl0;
	sound_frame_end();
}

static int hang_state_io(void *ctx, int load)
{
	cpu_switch(0);
	const uint32_t csize = m68k_context_size();
	if (!load)
		m68k_get_context(s_ctx[0]);
	uint32_t irq[4] = { m68k_bus_irq_pending(), m68k_bus.irq_asserted, s_irqp[1], s_bus_sub.irq_asserted };
	z80 z = s_z80;
	int32_t zi = s_zirq;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", s_ctx[0], csize);
	rc |= rbx_state_io(ctx, "m68k_sub", s_ctx[1], csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "hang", s_bp, offsetof(struct hang_state, state_end));
	rc |= rbx_state_io(ctx, "ppi0", (uint8_t *)&s_ppi[0] + I8255_STATE_OFFSET, I8255_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ppi1", (uint8_t *)&s_ppi[1] + I8255_STATE_OFFSET, I8255_STATE_SIZE);
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", &zi, sizeof(zi));
	rc |= rbx_state_io(ctx, "zram", s_zram, sizeof(s_zram));
	rc |= rbx_state_io(ctx, "pcmv", s_pcm.v, sizeof(s_pcm.v));
	rc |= rbx_state_io(ctx, "pcmr", s_pcm.ram, sizeof(s_pcm.ram));
	rc |= rbx_ym_state(0, ctx, load);
	if (s_snd == SND_2203X2)
		rc |= rbx_ym_state(1, ctx, load);
	if (s_mcu_on)
		rc |= rbx_state_io(ctx, "mcu", &s_mcu.st, sizeof(s_mcu.st));
	if (s_fd1094_cpu >= 0) {
		uint8_t fs[2] = { s_fd1094.st, s_fd1094.irqmode };
		rc |= rbx_state_io(ctx, "fd1094", fs, sizeof(fs));
		if (!rc && load) {
			s_fd1094.st = fs[0];
			s_fd1094.irqmode = fs[1];
		}
	}
	if (!rc && load) {
		m68k_set_context(s_ctx[0]);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus.irq_asserted = irq[1];
		s_irqp[1] = irq[2];
		s_bus_sub.irq_asserted = irq[3];
		m68k_bus_update_irq();
		s_z80 = z;
		z80_bind();
		s_zirq = zi;
		fd_update();
		s_pal_valid = 0;
	}
	return rc ? -1 : 0;
}

static int hang_save(void *ctx) { return hang_state_io(ctx, 0); }
static int hang_load(void *ctx) { return hang_state_io(ctx, 1); }
static int hang_supported(const char *machine)
{
	static const char *const ok[] = { "hangon:", "shangupb:", "shangonro:", "sharrier:", "enduror:", "enduror1:",
	                                  "endurord:", "enduror1d:", "endurobl:", "endurob2:", NULL };
	for (int i = 0; ok[i]; i++)
		if (has_prefix(machine, ok[i]))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_segahang = { "Sega Hang-On", hang_init, hang_exit, hang_reset, hang_frame, hang_save, hang_load,
                                      hang_supported, hang_render, hang_help };
