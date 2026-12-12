/*  EFO / Cedar Magnet System: Booby Kids, The Burning Cavern, A Day In Space, Dracula's Castle, Exzisus, Paris Dakar,
    Time Scanner, War Mission (2 sets), Xain'd Sleena.
    Ported from MAME 0.289 src/mame/efo/cedar_magnet.cpp, cedar_magnet_plane.cpp, cedar_magnet_sprite.cpp,
    cedar_magnet_flop.cpp, src/mame/shared/cedar_magnet_board.cpp (BSD-3-Clause, copyright-holders: David Haywood),
    src/mame/shared/efo_zsu.cpp (BSD-3-Clause, copyright-holders: David Haywood, AJR), the Z80 CTC channels of
    src/devices/machine/z80ctc.cpp (BSD-3-Clause, copyright-holders: Wilbert Pol, Tatsuyuki Satoh: per-channel clocks)
    and src/devices/machine/40105.cpp (BSD-3-Clause, copyright-holders: Curt Coder).
    Five Z80s at 4 MHz: the master board (256 KB of banked RAM loaded from the floppy, an 8 KB boot ROM, two PIOs), two
    plane boards (64 KB RAM, a 256 x 256 framebuffer written through ports, scroll), a sprite board (256 KB banked RAM,
    a 256 x 256 framebuffer filled by a blitter) and the sound board (64 KB RAM, two CTCs on its daisy chain, two
    AY-3-8910s, an MSM5205 fed through a 40105 FIFO). The master board loads the other boards' programs into their RAM
    through a bus window while it holds them halted, and starts them through PIO lines (halt / reset, 1-2 us timers).
    Scheduling: MAME runs the master CPU with a perfect quantum. Here every CPU's instruction (or interrupt
    acceptance) is an event at its start time; events run in time order, the master CPU first at equal times, and a
    timer runs before the instructions at its time. The reference schedule (RBX_CEDMAG_LOCKSTEP=1) does exactly that,
    one event at a time over all five CPUs. The normal one steps the master CPU only and lets the other boards run in
    long stretches: a board is brought up to the master's time when the master touches it (the bus window, the sound
    latch), when one of its timers fires and at the vblank. The other boards never read anything the master writes
    except through those, so both give the same results.
    MAME's Z80 stops between the accesses inside an instruction: a board halted at a time inside its instruction runs
    the rest of it after the halt (the steps of z80.lst, src/core/cpu/z80/z80_steps.inc). The master's I/O accesses
    happen 4 cycles before its instruction's end.
    256 x 192 visible (248 x 192 shown, as MAME) at 50 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/z80pio.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5205.h"
#include "../../cpu/z80/z80_steps.inc"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_CYC 80000                   // 4 MHz / 50 Hz
#define VIS_W 248
#define VIS_H 192
#define BLACK_PEN 0x400
#define AY_DIV 8
#define NEVER INT32_MAX
#define DISK_NV 0xf0000

enum { U_MAIN, U_SND, U_P0, U_P1, U_SPR, NU };
// the sampled profile's marks: a CPU's run (CM_PA_CPU + its unit), then the rest
enum { CM_PA_CPU = RBX_PA_DRV, CM_PA_SCHED = CM_PA_CPU + NU, CM_PA_HALT, CM_PA_SOUND, CM_PA_CAPTURE, CM_PA_END };
static const char *const s_cm_pa_names[] = { "z80 main", "z80 sound", "z80 plane0", "z80 plane1", "z80 sprite", "sched",
                                             "halt stop", "ay msm", "capture" };
enum { T_HALT_ON, T_HALT_OFF, T_RESET_ON, T_RESET_OFF };
#define SUSP_HALT 1
#define SUSP_RESET 2

// the sound board's own timers: the CTC channels (ctc0 0-3, ctc1 4-7), then efo_zsu's timers and the MSM capture
enum { ST_FIFO = 8, ST_ADPCM, ST_CK0, ST_CAPTURE, NST };

// CTC control bits (z80ctc.cpp)
#define C_INTERRUPT 0x80
#define C_MODE 0x40
#define C_PRESCALER 0x20
#define C_EDGE 0x10
#define C_TRIGGER 0x08
#define C_CONSTANT 0x04
#define C_RESET 0x02
#define C_CONTROL 0x01
#define C_WAITING 0x100
#define D_INT 1
#define D_IEO 2

typedef struct {
	uint16_t mode, tconst, down;
	uint8_t extclk, int_state;
	uint8_t clk;                          // the channel's own clock period in CPU cycles (0: none)
	uint8_t pad_;
} ctc_ch;

static struct cm_state {
	// scheduling (times in CPU cycles from the last vblank)
	int32_t vbl;
	uint32_t vbl_seq, seq;
	int32_t bt[4][4];                     // the boards' halt / reset timers (NEVER: off)
	uint32_t bseq[4][4];
	uint8_t susp[NU], running[NU], after_ei[NU];
	int32_t over[NU];                     // the cycles a board ran past its halt (run again after the halt)
	int32_t lst[NU];                      // a board's last event run alone: its start (NEVER: none) and steps
	uint16_t lsp[NU];
	int irq[NU];                          // IRQ0 hold lines (master, planes, sprite)
	// master board
	uint8_t pa, pb, pb49, rambank, palbank, paladdr;
	int32_t hack1, hack2;
	uint8_t pal_r[0x400], pal_g[0x400], pal_b[0x400];
	uint32_t rnd;
	// floppy
	uint8_t flopdat, flopcmd, flopsec, flopstat, floptrk, curtrack;
	int32_t secoffs;
	// planes
	struct { int32_t curline, lineoffset; uint8_t pa, pb, sx, sy, cf, pad_[3]; } pl[2];
	// sprite board
	uint8_t s_pio2pb, s_upper, s_lower, s_size, s_pio0pb, s_codelo, s_codehi, s_highwrite, s_uppersprite;
	// sound board
	uint8_t ctc_vector[2];
	ctc_ch ctc[2][4];
	int32_t st[NST], sper[8];
	uint32_t sseq[NST], s_seq;
	uint8_t latch, pending, ay1_porta, vck;
	uint8_t fifo[16], fifo_n, fifo_head, fd, fq, fdir, fdor, fsi, fso;
	int32_t snd_t;
	uint8_t snd_half;
	uint8_t disk_dirty;
	uint8_t state_end;
} b;

static z80 s_z[NU];
static const uint8_t *s_map[NU][256];
static uint8_t *s_mwr[256];               // the master's writable pages
static uint8_t *s_ram0, *s_rom, *s_disk;  // master RAM (256 KB), boot ROM, floppy image
static uint32_t s_rom_size, s_disk_size;
static uint8_t *s_pram[2], *s_sndram, *s_sram;   // plane RAM (64 KB each), sound RAM (64 KB), sprite RAM (256 KB)
static uint8_t *s_fb;                     // framebuffers: plane 0, plane 1, sprite (64 KB each)
static uint8_t *s_vfb;                    // the frame's copy for render
static struct { uint8_t on[2], sx[2], sy[2]; int pal; } s_vp;
static uint32_t s_pens[BLACK_PEN + 1], s_vpens[BLACK_PEN + 1];
static z80pio_t s_pio48, s_pio49, s_ppio[2][2], s_spio[3];
static ay8910_t s_ay[2];
static msm5205_t s_msm;
static int32_t s_mix[1024];
static int s_coin1, s_coin2, s_p1, s_p2, s_test;
static int s_lockstep;
static int32_t s_now;                     // the master's instruction start (its bus accesses' time)
static int32_t s_snow;                    // the sound board's time for its chips (a handler or a timer)
static int s_zero;
static char s_nv_path[512];

static uint32_t cm_rand(void)   // (running_machine::rand)
{
	b.rnd = 1664525u * b.rnd + 1013904223u;
	return (b.rnd >> 16) | (b.rnd << 16);
}

static void catch_up(int u, int32_t x, int incl);

// ---- stepping: one event (an interrupt acceptance or an instruction), the interrupt checked at the start ----
static void step1(int u, int *line, int hold)
{
	z80 *z = &s_z[u];
	if (*line && z->iff1 && !b.after_ei[u]) {
		z80_check_interrupts(z, 1);
		if (hold)
			*line = 0;
		b.after_ei[u] = 0;
		return;
	}
	s_zero = 0;
	z80_break = 0;
	z80_run(z, z->cyc + 1, &s_zero, 0);
	b.after_ei[u] = (uint8_t)z80_after_ei(z);
}

// ---- master board memory ----
static void map_main(void)
{
	const int cfg = (b.pa >> 5) & 3;
	const uint32_t rb = (uint32_t)(b.rambank & 3) << 16;
	for (int p = 0; p < 256; p++) {
		uint8_t *ram = s_ram0 + ((rb | (uint32_t)p << 8) & 0x3ffff);
		const uint8_t *q = NULL;
		uint8_t *w = NULL;
		switch (cfg) {
		case 0: q = w = ram; break;
		case 1:
			if (p < 0xe0) q = w = ram;
			else q = s_rom + ((p - 0xe0) << 8);
			break;
		case 2:
			if (p < 0xc0) q = w = ram;
			break;
		default: q = s_rom + ((p & 0x1f) << 8); break;
		}
		s_map[U_MAIN][p] = q;
		s_mwr[p] = w;
	}
}

static void map_sprite(void)
{
	const uint32_t bo = (uint32_t)(b.s_pio2pb & 3) << 16;
	for (int p = 0; p < 256; p++)
		s_map[U_SPR][p] = (p >= 4 && p < 8) ? NULL : s_sram + bo + ((uint32_t)p << 8);
}

static uint8_t spr_rd(uint16_t a)
{
	if (a >= 0x400 && a < 0x800) {   // exzisus_hack_r
		const uint16_t pc = s_z[U_SPR].pc;
		if (pc >= 0x3e0 && pc <= 0x800)
			return s_sram[a];
		return s_sram[a + (uint32_t)(b.s_pio2pb & 3) * 0x10000];
	}
	return s_sram[((uint32_t)(b.s_pio2pb & 3) << 16) | a];
}

// read_cpu_bus / write_cpu_bus: the board's program space, brought up to the master's time first
static uint8_t bus_rd(int u, uint16_t a)
{
	catch_up(u, s_now, 1);
	switch (u) {
	case U_SND: return s_sndram[a];
	case U_P0: return s_pram[0][a];
	case U_P1: return s_pram[1][a];
	default: return spr_rd(a);
	}
}
static void bus_wr(int u, uint16_t a, uint8_t v)
{
	catch_up(u, s_now, 1);
	switch (u) {
	case U_SND: s_sndram[a] = v; break;
	case U_P0: s_pram[0][a] = v; break;
	case U_P1: s_pram[1][a] = v; break;
	default: s_sram[((uint32_t)(b.s_pio2pb & 3) << 16) | a] = v; break;
	}
}

static uint8_t other_cpu_r(uint16_t off)
{
	const uint16_t a = (uint16_t)(off + ((b.pb49 >> 2) & 3) * 0x4000);
	uint8_t r = 0;
	if (((b.pb >> 4) & 7) == 1) r |= bus_rd(U_SPR, a);
	if ((b.pa & 7) == 1) r |= bus_rd(U_P0, a);
	if ((b.pb & 7) == 1) r |= bus_rd(U_P1, a);
	if (((b.pb49 >> 4) & 7) == 1) r |= bus_rd(U_SND, a);
	return r;
}
static void other_cpu_w(uint16_t off, uint8_t v)
{
	const uint16_t a = (uint16_t)(off + ((b.pb49 >> 2) & 3) * 0x4000);
	if (((b.pb >> 4) & 7) == 1) bus_wr(U_SPR, a, v);
	if ((b.pa & 7) == 1) bus_wr(U_P0, a, v);
	if ((b.pb & 7) == 1) bus_wr(U_P1, a, v);
	if (((b.pb49 >> 4) & 7) == 1) bus_wr(U_SND, a, v);
}

static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_map[U_MAIN][a >> 8];
	if (p)
		return p[a & 0xff];
	return other_cpu_r((uint16_t)(a - 0xc000));   // (configuration 2's window)
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	uint8_t *p = s_mwr[a >> 8];
	if (p)
		p[a & 0xff] = v;
	else if (((b.pa >> 5) & 3) == 2 && a >= 0xc000)
		other_cpu_w((uint16_t)(a - 0xc000), v);
}

// ---- the sub boards' halt / reset lines (cedar_magnet_board_interface: 1 / 2 us timers) ----
// an I/O access happens 4 cycles before the instruction's end (the core adds the cycles first)
static int32_t io_now(void) { return (int32_t)s_z[U_MAIN].cyc - 4; }
static void fire_due(int32_t t);

static void btimer(int u, int k, int32_t t)
{
	b.bt[u - 1][k] = t;
	b.bseq[u - 1][k] = b.seq++;
}
static void board_lines(int u, int o, int n)
{
	if (o == n)
		return;
	const int32_t now = io_now();
	btimer(u, (n & 4) ? T_RESET_ON : T_RESET_OFF, now + 4);
	btimer(u, (n & 2) ? T_HALT_OFF : T_HALT_ON, now + 8);
}

static uint8_t port_rd(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }

static uint8_t pio48_pa_r(void *u)
{
	(void)u;
	uint8_t r = b.pa & ~0x08;
	r |= (uint8_t)((port_rd(s_coin1) & 1) << 3);
	if (!b.running[U_P0]) r &= ~0x01;
	r &= ~0x10;
	return r;
}
static void pio48_pa_w(void *u, uint8_t v)
{
	(void)u;
	const int o = b.pa & 7;
	b.pa = v;
	map_main();
	board_lines(U_P0, o, v & 7);
}
static uint8_t pio48_pb_r(void *u)
{
	(void)u;
	uint8_t r = b.pb & ~0x80;
	r |= (uint8_t)((port_rd(s_coin2) & 1) << 7);
	if (!b.running[U_SPR]) r &= ~0x10;
	if (!b.running[U_P1]) r &= ~0x01;
	return r;
}
static void pio48_pb_w(void *u, uint8_t v)
{
	(void)u;
	const int o1 = b.pb & 7, os = (b.pb >> 4) & 7;
	b.pb = v;
	board_lines(U_P1, o1, v & 7);
	board_lines(U_SPR, os, (v >> 4) & 7);
}
static uint8_t pio49_pb_r(void *u)
{
	(void)u;
	uint8_t r = b.pb49;
	if (!b.running[U_SND]) r &= ~0x10;
	return r;
}
static void pio49_pb_w(void *u, uint8_t v)
{
	(void)u;
	const int o = (b.pb49 >> 4) & 7;
	b.pb49 = v;
	board_lines(U_SND, o, (v >> 4) & 7);
}

// (read_alt / write_alt: A1 = port B, A0 = control)
static int alt(uint8_t p) { return ((p >> 1) & 1) | (p & 1) << 1; }

// ---- palette (the master board's memory sub-board) ----
static uint32_t pal4(uint8_t v) { return (uint32_t)(v & 0x0f) * 0x11; }
static void set_pen(int off)
{
	s_pens[off ^ 0xff] = pal4(b.pal_r[off]) << 16 | pal4(b.pal_g[off]) << 8 | pal4(b.pal_b[off]);
}
static void palupload_w(uint8_t v)
{
	const int bank = ((b.palbank & 0xc0) >> 6) | (b.palbank & 0x3c);
	const int a = (bank * 0x100 + b.paladdr) & 0x3fff;
	if (a >= 0x2400 && a < 0x2800) { b.pal_r[a - 0x2400] = v; set_pen(a - 0x2400); }
	else if (a >= 0x2800 && a < 0x2c00) { b.pal_g[a - 0x2800] = v; set_pen(a - 0x2800); }
	else if (a >= 0x3000 && a < 0x3400) { b.pal_b[a - 0x3000] = v; set_pen(a - 0x3000); }
}

// ---- floppy (cedar_magnet_flop.cpp: the disk image as NVRAM) ----
static int flop_base(void)
{
	const int side = (b.flopcmd & 0x02) >> 1;
	return b.flopsec * 0x400 + b.curtrack * 0x3000 + side * 0x1800;
}
static uint8_t flop_r(int o)
{
	switch (o) {
	case 0: return b.flopstat;
	case 1: return b.curtrack;
	case 3: {
		uint8_t ret = (uint8_t)cm_rand();
		if ((b.flopcmd & 0xf0) == 0x90) {
			if (b.secoffs < 1024) {
				b.flopstat |= 0x05;
				ret = s_disk[(uint32_t)(flop_base() + b.secoffs) & 0xfffff];
				if (++b.secoffs == 1024) {
					b.flopstat &= ~0x05;
					b.secoffs = 0;
					b.flopsec++;
				}
			} else {
				b.secoffs++;
			}
		}
		return ret;
	}
	}
	return 0;
}
static void flop_w(int o, uint8_t v)
{
	switch (o) {
	case 0:
		b.flopcmd = v;
		switch (v & 0xf0) {
		case 0x00: b.flopstat = 0x06; b.curtrack = 0; break;
		case 0x10: b.curtrack = b.flopdat; break;
		case 0x90: case 0xb0: b.flopstat |= 0x07; b.secoffs = 0; break;
		}
		break;
	case 2: b.flopsec = (uint8_t)(v - 200); break;
	case 3:
		b.flopdat = v;
		if ((b.flopcmd & 0xf0) == 0xb0 && b.secoffs < 1024) {
			b.flopstat |= 0x05;
			s_disk[(uint32_t)(flop_base() + b.secoffs) & 0xfffff] = v;
			b.disk_dirty = 1;
			if (++b.secoffs == 1024) {
				b.flopstat &= ~0x05;
				b.secoffs = 0;
				b.flopsec++;
			}
		}
		break;
	}
}

static void snd_latch_w(uint8_t v);

static uint8_t main_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x18: return 0x00;
	case 0x19: return 0x04;
	case 0x1a: return 0x00;
	case 0x20: case 0x21: case 0x22: case 0x23: fire_due(io_now()); return z80pio_read(&s_pio48, alt(p));
	case 0x40: case 0x41: case 0x42: case 0x43: fire_due(io_now()); return z80pio_read(&s_pio49, alt(p));
	case 0x60: case 0x61: case 0x62: case 0x63: return flop_r(p & 3);
	case 0x64: return port_rd(s_p1);
	case 0x68: return port_rd(s_p2);
	case 0x6c: return port_rd(s_test);
	case 0x78: return 0x00;   // (watchdog)
	case 0x7c: return 0x01;
	}
	return 0x00;
}
static void main_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x20: case 0x21: case 0x22: case 0x23: z80pio_write(&s_pio48, alt(p), v); break;
	case 0x40: case 0x41: case 0x42: case 0x43: z80pio_write(&s_pio49, alt(p), v); break;
	case 0x60: case 0x61: case 0x62: case 0x63: flop_w(p & 3, v); break;
	case 0x70:   // rambank_palbank_w
		b.rambank = v & 3;
		b.palbank = v;
		map_main();
		break;
	case 0x74: palupload_w(v); break;
	case 0x78: b.paladdr = v; break;
	case 0xff: snd_latch_w(v); break;
	}
}

// ---- plane boards ----
static uint8_t plane_r0(void *u, uint16_t a) { (void)u; return s_pram[0][a]; }
static uint8_t plane_r1(void *u, uint16_t a) { (void)u; return s_pram[1][a]; }
static void plane_w0(void *u, uint16_t a, uint8_t v) { (void)u; s_pram[0][a] = v; }
static void plane_w1(void *u, uint16_t a, uint8_t v) { (void)u; s_pram[1][a] = v; }
static uint8_t plane_in(z80 *z, uint8_t p)
{
	const int k = z == &s_z[U_P1];
	if (p >= 0xc0 && p < 0xc4) return z80pio_read(&s_ppio[k][0], alt(p));
	if (p >= 0xc4 && p < 0xc8) return z80pio_read(&s_ppio[k][1], alt(p));
	return 0x00;
}
static void plane_out(z80 *z, uint8_t p, uint8_t v)
{
	const int k = z == &s_z[U_P1];
	if (p >= 0xc0 && p < 0xc4) { z80pio_write(&s_ppio[k][0], alt(p), v); return; }
	if (p >= 0xc4 && p < 0xc8) { z80pio_write(&s_ppio[k][1], alt(p), v); return; }
	switch (p) {
	case 0xcc:
		s_fb[k * 0x10000 + (b.pl[k].curline & 0xff) * 0x100 + (b.pl[k].lineoffset & 0xff)] = v;
		if (b.pl[k].pa & 0x01) b.pl[k].lineoffset++;
		else b.pl[k].curline++;
		break;
	case 0xcd: b.pl[k].lineoffset = v; break;
	case 0xce: b.pl[k].curline = v; break;
	case 0xcf: b.pl[k].cf = v; break;
	}
}
static void ppio_pa_w(void *u, uint8_t v) { b.pl[(intptr_t)u].pa = v; }
static void ppio_pb_w(void *u, uint8_t v) { b.pl[(intptr_t)u].pb = v; }
static void ppio_sx_w(void *u, uint8_t v) { b.pl[(intptr_t)u].sx = v; }
static void ppio_sy_w(void *u, uint8_t v) { b.pl[(intptr_t)u].sy = v; }

// ---- sprite board ----
static uint8_t spr_r(void *u, uint16_t a) { (void)u; return spr_rd(a); }
static void spr_w(void *u, uint16_t a, uint8_t v) { (void)u; s_sram[((uint32_t)(b.s_pio2pb & 3) << 16) | a] = v; }

static void do_blit(void)
{
	int size = 0, erase = 0;
	switch (b.s_size & 0x7f) {
	case 0: size = 8; break;
	case 1: size = 16; break;
	case 2: size = 32; break;
	case 3: size = 64; break;
	}
	uint32_t source = (uint32_t)(b.s_codehi << 8 | b.s_codelo);
	if (source == 0)
		erase = 1;
	source &= ~0x3fu;
	uint8_t *fb = s_fb + 2 * 0x10000;
	const uint32_t bank = (uint32_t)(b.s_uppersprite & 3) * 0x10000;
	for (int y = 0; y < size; y++) {
		for (int x = 0; x < size; x++) {
			int xpos = b.s_lower + x;
			const int ypos = (b.s_upper + y) & 0xff;
			uint8_t data = s_sram[(source + bank) & 0x3ffff];
			if (!(b.s_pio0pb & 0x02))
				data = (uint8_t)cm_rand();
			source++;
			xpos &= 0xff;
			if (!erase) {
				if (!(b.s_pio0pb & 0x40)) {
					if (xpos >= 0xff - 64)
						continue;
				} else if (xpos < 64) {
					continue;
				}
			}
			const int off = ypos * 256 + xpos;
			if (erase)
				fb[off] = 0;
			else if (data)
				fb[off] = data;
		}
	}
}

static uint8_t spr_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p >= 0xc0 && p < 0xcc)
		return z80pio_read(&s_spio[(p - 0xc0) >> 2], alt(p));
	return 0x00;
}
static void spr_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p >= 0xc0 && p < 0xcc) {
		z80pio_write(&s_spio[(p - 0xc0) >> 2], alt(p), v);
		return;
	}
	switch (p) {
	case 0x80: b.s_codelo = v; do_blit(); break;
	case 0x84: b.s_codehi = v; b.s_highwrite = 1; break;
	case 0x88: b.s_upper = v; break;
	case 0x8c: s_fb[2 * 0x10000 + (b.s_upper << 8 | b.s_lower)] = v; break;
	}
}
static void spio0_pa_w(void *u, uint8_t v) { (void)u; b.s_size = v; }
static void spio0_pb_w(void *u, uint8_t v) { (void)u; b.s_pio0pb = v; }
static void spio2_pa_w(void *u, uint8_t v) { (void)u; b.s_lower = v; }
static void spio2_pb_w(void *u, uint8_t v)
{
	(void)u;
	if (b.s_highwrite) {
		b.s_uppersprite = v & 3;
		b.s_highwrite = 0;
		return;
	}
	b.s_pio2pb = v;
	map_sprite();
}

// ---- sound board: the CTCs (z80ctc.cpp with each channel's own clock) ----
static void stimer(int k, int32_t t, int32_t period)
{
	b.st[k] = t;
	b.sseq[k] = b.s_seq++;
	if (t != NEVER)
		z80_break = 1;   // (the sound CPU's run ends after this instruction: its end was before this timer)
	if (k < 8)
		b.sper[k] = period;
}
static void irq_changed(void) { z80_break = 1; }   // (ends the sound CPU's stretch: its line is looked at again)

static int ctc_state(int c)
{
	int s = 0;
	for (int ch = 0; ch < 4; ch++) {
		if (b.ctc[c][ch].int_state & D_IEO) {
			s |= D_IEO;
			break;
		}
		s |= b.ctc[c][ch].int_state;
	}
	return s;
}
static int32_t ctc_period(int c, int ch)
{
	const ctc_ch *h = &b.ctc[c][ch];
	if (h->mode & C_RESET)
		return NEVER;
	if (h->mode & C_MODE)
		return h->clk ? (int32_t)h->clk * h->tconst : NEVER;
	return ((h->mode & C_PRESCALER) ? 256 : 16) * (int32_t)h->tconst;
}
static void ctc_adjust(int c, int ch, int32_t now, int32_t delay, int periodic)
{
	if (delay == NEVER)
		stimer(c * 4 + ch, NEVER, 0);
	else
		stimer(c * 4 + ch, now + delay, periodic ? delay : 0);
}
static uint8_t ctc_ch_read(int c, int ch, int32_t now)
{
	const ctc_ch *h = &b.ctc[c][ch];
	const int32_t t = b.st[c * 4 + ch];
	if (t == NEVER || (h->mode & C_WAITING))
		return (uint8_t)h->down;
	const int32_t unit = (h->mode & C_MODE) ? h->clk : ((h->mode & C_PRESCALER) ? 256 : 16);
	if (!unit)
		return (uint8_t)h->down;
	const int32_t rem = t > now ? t - now : 0;
	return (uint8_t)(rem / unit + 1);
}
static void zc_w(int c, int ch, int32_t now);
static void ctc_timer_cb(int c, int ch, int32_t now)
{
	ctc_ch *h = &b.ctc[c][ch];
	if (h->mode & C_WAITING) {
		ctc_adjust(c, ch, now, ctc_period(c, ch), 1);
		h->mode &= ~C_WAITING;
		return;
	}
	if (h->mode & C_INTERRUPT) {
		h->int_state |= D_INT;
		irq_changed();
	}
	zc_w(c, ch, now);
	h->down = h->tconst;
}
static void ctc_write(int c, int ch, uint8_t data, int32_t now)
{
	ctc_ch *h = &b.ctc[c][ch];
	if (h->mode & C_CONSTANT) {
		h->tconst = data ? data : 0x100;
		h->mode &= ~(C_CONSTANT | C_RESET);
		if ((h->mode & C_MODE) || !(h->mode & C_TRIGGER)) {
			ctc_adjust(c, ch, now, ctc_period(c, ch), 1);
		} else {
			h->mode |= C_WAITING;
			ctc_adjust(c, ch, now, h->clk ? h->clk : NEVER, 0);
		}
		h->down = h->tconst;
	} else if (!(data & C_CONTROL) && ch == 0) {
		b.ctc_vector[c] = data & 0xf8;
	} else if (data & C_CONTROL) {
		if (!(h->mode & C_MODE) && (data & C_MODE) && !(data & C_RESET))
			stimer(c * 4 + ch, NEVER, 0);
		if (data & C_RESET) {
			h->down = ctc_ch_read(c, ch, now);
			stimer(c * 4 + ch, NEVER, 0);
		}
		h->mode = data;
		if (!(data & C_INTERRUPT) && (h->int_state & D_INT)) {
			h->int_state &= ~D_INT;
			irq_changed();
		}
	}
}
static void ctc_trg(int c, int ch, int state, int32_t now)
{
	ctc_ch *h = &b.ctc[c][ch];
	state = state != 0;
	if (state == h->extclk)
		return;
	h->extclk = (uint8_t)state;
	if (((h->mode & C_EDGE) && state) || (!(h->mode & C_EDGE) && !state)) {
		if ((h->mode & C_WAITING) && !(h->mode & C_MODE))
			ctc_adjust(c, ch, now, ctc_period(c, ch), 1);
		h->mode &= ~C_WAITING;
		if (h->mode & C_MODE) {
			if (--h->down == 0)
				ctc_timer_cb(c, ch, now);
		}
	}
}
static void ctc_reset(int c)
{
	for (int ch = 0; ch < 4; ch++) {
		ctc_ch *h = &b.ctc[c][ch];
		h->mode = C_RESET;
		h->tconst = 0x100;
		stimer(c * 4 + ch, NEVER, 0);
		h->int_state = 0;
	}
	irq_changed();
}
static uint8_t ctc_ack(int c)
{
	for (int ch = 0; ch < 4; ch++) {
		ctc_ch *h = &b.ctc[c][ch];
		if (h->int_state & D_INT) {
			h->int_state = D_IEO;
			irq_changed();
			return (uint8_t)(b.ctc_vector[c] + ch * 2);
		}
	}
	return b.ctc_vector[c];
}
static void ctc_reti(int c)
{
	for (int ch = 0; ch < 4; ch++) {
		ctc_ch *h = &b.ctc[c][ch];
		if (h->int_state & D_IEO) {
			h->int_state &= ~D_IEO;
			irq_changed();
			return;
		}
	}
}

// the daisy chain: ctc1, then ctc0; outside it the latch (vector 0xff from the pull-ups)
static int snd_line(void)
{
	return (ctc_state(0) & D_INT) || (ctc_state(1) & D_INT) || b.pending;
}
static uint8_t daisy_ack(void)
{
	static const int order[2] = { 1, 0 };
	for (int i = 0; i < 2; i++) {
		const int s = ctc_state(order[i]);
		if (s & D_INT)
			return ctc_ack(order[i]);
		if (s & D_IEO)
			return 0xff;
	}
	return 0xff;
}
static void snd_reti(z80 *z)
{
	if (z != &s_z[U_SND])
		return;
	if (ctc_state(1) & D_IEO)
		ctc_reti(1);
	else if (ctc_state(0) & D_IEO)
		ctc_reti(0);
}

// ---- sound board: the 40105 FIFO, the MSM5205 clocking (efo_zsu.cpp) ----
static void snd_render_to(int32_t t);
static void fifo_dor_w(int state, int32_t now)
{
	if (b.st[ST_FIFO] == NEVER)
		ctc_trg(0, 3, !state, now);
}
static void fifo_output_ready(int32_t now)
{
	if (!b.fifo_n)
		return;
	b.fq = b.fifo[b.fifo_head];
	msm5205_data_w(&s_msm, b.fq);
	b.fdor = 1;
	fifo_dor_w(1, now);
}
static void fifo_load_input(void)
{
	if (b.fifo_n == 16)
		return;
	b.fifo[(b.fifo_head + b.fifo_n) & 15] = b.fd;
	b.fifo_n++;
	if (b.fifo_n == 16)
		b.fdir = 0;
}
static void fifo_si_w(int state, int32_t now)
{
	if (b.fdir && !b.fsi && state)
		fifo_load_input();
	else if (b.fsi && !state && b.fifo_n > 0 && !b.fdor)
		fifo_output_ready(now);
	b.fsi = (uint8_t)state;
}
static void fifo_so_w(int state, int32_t now)
{
	if (b.fdor && b.fso && !state) {
		b.fifo_head = (b.fifo_head + 1) & 15;
		b.fifo_n--;
		b.fdor = 0;
		fifo_dor_w(0, now);
		if (b.fifo_n > 0)
			fifo_output_ready(now);
		if (!b.fdir) {
			b.fdir = 1;
			if (b.fsi)
				fifo_load_input();
		}
	}
	b.fso = (uint8_t)state;
}
static void fifo_reset(int32_t now)
{
	b.fifo_n = 0;
	b.fifo_head = 0;
	b.fdir = 1;
	b.fdor = 0;
	fifo_dor_w(0, now);
}

static void vclk_w(int state, int32_t now)
{
	if (b.vck && !state)
		stimer(ST_CAPTURE, now + 48, 0);   // (6 clocks at 500 kHz)
	b.vck = (uint8_t)state;
}

static void zc_w(int c, int ch, int32_t now)   // ZC/TO rising edges (the falling ones do nothing here)
{
	if (c != 0)
		return;
	if (ch == 0) {   // ctc0_z0_w
		b.ctc[0][0].clk = 0;
		stimer(ST_CK0, now + 128, 0);
	} else if (ch == 2) {   // ctc0_z2_w
		stimer(ST_FIFO, now + 16, 0);
		stimer(ST_ADPCM, now + 128, 0);
		fifo_so_w(0, now);
		ctc_trg(0, 3, 0, now);
		vclk_w(1, now);
	}
}

static void ay1_porta_w(void *u, uint8_t data)
{
	(void)u;
	msm5205_reset_w(&s_msm, data & 1);
	if (data & 1)
		fifo_reset(s_snow);
	if ((data & 0x60) != (b.ay1_porta & 0x60)) {
		if (data & 0x40) b.ctc[0][2].clk = 4;
		else if (data & 0x20) b.ctc[0][2].clk = 8;
		else if (data & 0x10) b.ctc[0][2].clk = 16;
		else b.ctc[0][2].clk = 0;
	}
	b.ay1_porta = data;
}

// a CTC channel whose fires change nothing the sound CPU sees until it looks at the CTC: periodic, no interrupt,
// not waiting, no trigger counting it, and its ZC/TO not wired (ctc0 ch1, ctc1) or only stopping its own clock for
// 128 cycles (ctc0 ch0, at a period of 128 or less: the restart never comes while it runs). The lazy schedule does
// not stop the sound CPU at its fires: they are done when it is looked at (ctc_sync), the ones a stepped CPU would
// have seen by then
static int ctc_inert(int k)
{
	return b.sper[k] > 0 && (k == 1 || k >= 4 || (k == 0 && b.sper[0] <= 128)) &&
	       !(b.ctc[k >> 2][k & 3].mode & (C_INTERRUPT | C_WAITING));
}
static void ctc_sync(int k, int32_t f)   // (the fires at f and before done)
{
	if (b.st[k] == NEVER || b.st[k] > f || !ctc_inert(k))
		return;
	const int32_t n = (f - b.st[k]) / b.sper[k] + 1;
	b.st[k] += n * b.sper[k];
	if (k == 0) {   // (ctc0_z0_w at the last one)
		b.ctc[0][0].clk = 0;
		stimer(ST_CK0, b.st[0] - b.sper[0] + 128, 0);
	}
}

static int skip_lazy(int i)
{
	if (i < 8)
		return ctc_inert(i);
	return i == ST_CK0 && b.st[0] != NEVER && b.st[ST_CK0] >= b.st[0] && ctc_inert(0);   // (moved on again first)
}
static int snd_next(int *k, int lazy)
{
	int32_t t = NEVER;
	uint32_t sq = 0;
	*k = -1;
	for (int i = 0; i < NST; i++)
		if (b.st[i] != NEVER && (b.st[i] < t || (b.st[i] == t && b.sseq[i] < sq)) && !(lazy && skip_lazy(i))) {
			t = b.st[i];
			sq = b.sseq[i];
			*k = i;
		}
	return t;
}
static void snd_fire(int k)
{
	const int32_t t = b.st[k];
	s_snow = t;
	if (k < 8) {
		if (b.sper[k] > 0)
			stimer(k, t + b.sper[k], b.sper[k]);
		else
			b.st[k] = NEVER;
		ctc_timer_cb(k >> 2, k & 3, t);
		return;
	}
	b.st[k] = NEVER;
	switch (k) {
	case ST_FIFO:
		fifo_so_w(1, t);
		if (!b.fdor)
			ctc_trg(0, 3, 1, t);
		break;
	case ST_ADPCM: vclk_w(0, t); break;
	case ST_CK0: b.ctc[0][0].clk = 2; break;
	case ST_CAPTURE:
		snd_render_to(t);
		msm5205_vclk_capture(&s_msm);
		break;
	}
}

static void snd_render_to(int32_t t)
{
	const int32_t dc = t - b.snd_t;
	if (dc <= 0)
		return;
	const unsigned pa = rbx_prof_enter(CM_PA_SOUND);
	b.snd_t = t;
	const uint32_t clocks = (uint32_t)(dc + b.snd_half) >> 1;   // (the AYs at 2 MHz)
	b.snd_half = (uint8_t)((dc + b.snd_half) & 1);
	if (clocks) {
		const int n = ay8910_render(&s_ay[0], clocks, s_mix, 1024);
		ay8910_render(&s_ay[1], clocks, s_mix, 1024);
		const int32_t m = msm5205_output(&s_msm) * 3 / 2;   // (routes 0.5 + 1.0)
		for (int i = 0; i < n; i++) {
			rbx_audio_put(s_mix[i] + m);
			s_mix[i] = 0;
		}
	}
	rbx_prof_leave(pa);
}

static uint8_t snd_r(void *u, uint16_t a) { (void)u; return s_sndram[a]; }
static void snd_w(void *u, uint16_t a, uint8_t v) { (void)u; s_sndram[a] = v; }
// the start of the IN or OUT running now (its cycles are already counted): the CTC timers due by then have fired
static int32_t snd_op_start(const z80 *z)
{
	const uint8_t op = s_sndram[(uint16_t)(z->pc - 2)], op2 = s_sndram[(uint16_t)(z->pc - 1)];
	int len = 11;   // (in a,(n) / out (n),a)
	if (op == 0xed)
		len = (op2 & 0xc0) == 0x80 ? 16 : 12;   // (the block ones, else in r,(c) / out (c),r)
	return (int32_t)z->cyc - len;
}
static uint8_t snd_in(z80 *z, uint8_t p)
{
	const int32_t now = (int32_t)z->cyc;
	if (p < 0x08) {
		ctc_sync(p & 7, snd_op_start(z));
		return ctc_ch_read(p >> 2, p & 3, now);
	}
	if (p == 0x14) {   // the latch: reading it clears the pending line
		b.pending = 0;
		return b.latch;
	}
	return 0xff;
}
static void snd_out(z80 *z, uint8_t p, uint8_t v)
{
	const int32_t now = (int32_t)z->cyc;
	s_snow = now;
	if (p < 0x08) {
		ctc_sync(p & 7, snd_op_start(z));
		ctc_write(p >> 2, p & 3, v, now);
		return;
	}
	switch (p) {
	case 0x08:   // adpcm_fifo_w
		b.fd = v & 0x0f;
		fifo_si_w(1, now);
		fifo_si_w(0, now);
		break;
	case 0x0c: snd_render_to(now); ay8910_address_w(&s_ay[0], v); break;
	case 0x0d: snd_render_to(now); ay8910_data_w(&s_ay[0], v); break;
	case 0x10: snd_render_to(now); ay8910_address_w(&s_ay[1], v); break;
	case 0x11: snd_render_to(now); ay8910_data_w(&s_ay[1], v); break;
	}
}

// the steps of the board's next event (z80.lst: the points MAME's Z80 stops at between its accesses and delays)
static const uint8_t *event_steps(int u)
{
	static const uint8_t irq1[] = { 2, 5, 3, 3, 0, 0 }, irq2[] = { 2, 5, 3, 3, 3, 3, 0, 0 }, fetch[] = { 2, 2, 0, 0 };
	z80 *z = &s_z[u];
	const int line = u == U_SND ? snd_line() : b.irq[u];
	if (line && z->iff1 && !b.after_ei[u])
		return z->interrupt_mode == 2 ? irq2 : irq1;
	if (z->halted)
		return fetch;
	const uint16_t pc = z->pc;
	const uint8_t o0 = z->read_byte(NULL, pc);
	int tb = 0, op = o0;
	if (o0 == 0xcb || o0 == 0xed) {
		tb = o0 == 0xcb ? 1 : 3;
		op = z->read_byte(NULL, (uint16_t)(pc + 1));
	} else if (o0 == 0xdd || o0 == 0xfd) {
		op = z->read_byte(NULL, (uint16_t)(pc + 1));
		tb = o0 == 0xdd ? 2 : 4;
		if (op == 0xcb) {
			tb = 5;
			op = z->read_byte(NULL, (uint16_t)(pc + 3));
		}
	}
	return z80_steps_pool + z80_steps_at[tb][op];
}

static void note_event(int u)
{
	b.lst[u] = (int32_t)s_z[u].cyc;
	b.lsp[u] = (uint16_t)(event_steps(u) - z80_steps_pool);
}

static void snd_step(void)
{
	z80 *z = &s_z[U_SND];
	if (snd_line() && z->iff1 && !b.after_ei[U_SND]) {
		z->int_data = daisy_ack();
		z80_check_interrupts(z, 1);
		b.after_ei[U_SND] = 0;
		return;
	}
	s_zero = 0;
	z80_break = 0;
	z80_run(z, z->cyc + 1, &s_zero, 0);
	b.after_ei[U_SND] = (uint8_t)z80_after_ei(z);
}

// the sound board's events before x (its own timers at x too with incl)
static void snd_run(int32_t x, int incl)
{
	const unsigned pa = rbx_prof_enter(CM_PA_CPU + U_SND);
	z80 *z = &s_z[U_SND];
	for (;;) {
		int k;
		const int32_t tl = snd_next(&k, !s_lockstep);
		const int32_t l = b.susp[U_SND] ? NEVER : (int32_t)z->cyc;
		if (tl <= l && (tl < x || (incl && tl == x))) {
			snd_fire(k);
			continue;
		}
		if (l >= x)
			break;
		if (snd_line()) {
			note_event(U_SND);
			snd_step();
			continue;
		}
		int32_t end = tl < x ? tl : x;
		if (end > x - 24) {   // (the events near x one at a time: a halt at x stops inside the last one)
			if (l < x - 24)
				end = x - 24;
			else {
				note_event(U_SND);
				end = l + 1;
			}
		}
		s_zero = 0;
		z80_break = 0;
		z80_run(z, (unsigned long)end, &s_zero, 0);
		z80_break = 0;
		b.after_ei[U_SND] = (uint8_t)z80_after_ei(z);
	}
	rbx_prof_leave(pa);
}

static void snd_latch_w(uint8_t v)
{
	catch_up(U_SND, s_now, 1);
	b.latch = v;
	b.pending = 1;
}

// the planes' and the sprite board's events before x
static void sub_run(int u, int32_t x)
{
	if (b.susp[u])
		return;
	const unsigned pa = rbx_prof_enter(CM_PA_CPU + (unsigned)u);
	z80 *z = &s_z[u];
	while ((int32_t)z->cyc < x) {
		if (b.irq[u]) {
			note_event(u);
			step1(u, &b.irq[u], 1);
			continue;
		}
		int32_t end = x - 24;   // (the events near x one at a time: a halt at x stops inside the last one)
		if ((int32_t)z->cyc >= end) {
			note_event(u);
			end = (int32_t)z->cyc + 1;
		}
		s_zero = 0;
		z80_break = 0;
		z80_run(z, (unsigned long)end, &s_zero, 0);
		b.after_ei[u] = (uint8_t)z80_after_ei(z);
	}
	rbx_prof_leave(pa);
}

static void catch_up(int u, int32_t x, int incl)
{
	if (s_lockstep)
		return;   // (everything before the master's event has run)
	if (u == U_SND)
		snd_run(x, incl);
	else
		sub_run(u, x);
}

// ---- the global timers: the vblank and the boards' lines ----
static void cpu_reset(int u)   // (z80_device::device_reset)
{
	z80 *z = &s_z[u];
	z->pc = 0;
	z->mem_ptr = 0;
	z->i = 0;
	z->r = 0;
	z->iff1 = z->iff2 = 0;
	z->iff_delay = 0;
	z->halted = 0;
	z->nmi_pending = 0;
	b.after_ei[u] = 0;
}
static void resume(int u, int why, int32_t t)
{
	if (!(b.susp[u] & why))
		return;
	b.susp[u] &= (uint8_t)~why;
	if (!b.susp[u]) {
		s_z[u].cyc = (unsigned long)(t + b.over[u]);
		b.over[u] = 0;
		b.lst[u] = NEVER;
	}
}
static void run_before(int u, int32_t x)
{
	if (u == U_SND)
		snd_run(x, 0);
	else
		sub_run(u, x);
}

// runs the board's events before t and returns the cycles of the last one MAME runs after a stop at t: it stops at
// the first of the event's step ends at or after t
static int32_t run_to_stop(int u, int32_t t)
{
	const unsigned pa = rbx_prof_enter(CM_PA_HALT);
	run_before(u, t);
	rbx_prof_leave(pa);
	const int32_t c = (int32_t)s_z[u].cyc;
	if (b.susp[u] || c <= t)
		return 0;
	const int32_t s0 = b.lst[u], n = c - s0;
	if (s0 == NEVER || s0 >= t)
		return c - t;
	for (const uint8_t *st = z80_steps_pool + b.lsp[u]; *st; st++) {   // the path with this length
		int32_t sum = 0, at = -1;
		const uint8_t *q = st;
		for (; *q; q++) {
			sum += *q;
			if (at < 0 && s0 + sum >= t)
				at = sum;
		}
		if (sum == n && at >= 0)
			return n - at;
		st = q;
	}
	return c - t;
}

static void board_fire(int u, int k)
{
	const int32_t t = b.bt[u - 1][k];
	b.bt[u - 1][k] = NEVER;
	// (also in the reference schedule: the timer may fall inside the master's instruction)
	const int32_t rest = k == T_HALT_ON ? run_to_stop(u, t) : 0;
	if (k != T_HALT_ON)
		run_before(u, t);
	switch (k) {
	case T_HALT_ON:
		// the CPU stops inside its instruction: the rest of it runs after the halt
		if (!b.susp[u])
			b.over[u] = rest;
		b.susp[u] |= SUSP_HALT;
		b.running[u] = 0;
		break;
	case T_HALT_OFF:
		b.running[u] = 1;
		resume(u, SUSP_HALT, t);
		break;
	case T_RESET_ON:
		b.susp[u] |= SUSP_RESET;
		if (u == U_SND) {
			ctc_sync(0, t - 1);
			ctc_reset(0);
			ctc_reset(1);
		}
		break;
	case T_RESET_OFF:
		if (b.susp[u] & SUSP_RESET) {
			cpu_reset(u);
			b.over[u] = 0;
		}
		resume(u, SUSP_RESET, t);
		break;
	}
}
static int32_t glob_next(int *w)
{
	int32_t t = b.vbl;
	uint32_t sq = b.vbl_seq;
	*w = -1;
	for (int i = 0; i < 16; i++) {
		const int32_t x = b.bt[i >> 2][i & 3];
		if (x != NEVER && (x < t || (x == t && b.bseq[i >> 2][i & 3] < sq))) {
			t = x;
			sq = b.bseq[i >> 2][i & 3];
			*w = i;
		}
	}
	return t;
}

static int32_t find_hack(uint8_t first, uint8_t second)
{
	const uint8_t *p = s_ram0, *end = s_ram0 + (0x3ffff - 4);
	while (p < end) {
		const uint8_t *q = memchr(p, first, (size_t)(end - p));
		if (!q)
			break;
		if (q[1] == second && q[2] == 0x3e && q[3] == 0xff)
			return (int32_t)(q - s_ram0) + 2;
		p = q + 1;
	}
	return -1;
}
static void kludge_protection(void)
{
	if (b.hack1 == -1)
		b.hack1 = find_hack(0x7f, 0xc8);
	else if (s_ram0[b.hack1] == 0x3e && s_ram0[b.hack1 + 1] == 0xff)
		s_ram0[b.hack1] = 0xc9;
	if (b.hack2 == -1)
		b.hack2 = find_hack(0x10, 0xdd);
	else if (s_ram0[b.hack2] == 0x3e && s_ram0[b.hack2 + 1] == 0xff)
		s_ram0[b.hack2] = 0xc9;
}

static void capture(void)
{
	const unsigned pa = rbx_prof_enter(CM_PA_CAPTURE);
	rbx_video_wait_idle();
	memcpy(s_vfb, s_fb, 3 * 0x10000);
	memcpy(s_vpens, s_pens, sizeof(s_pens));
	for (int k = 0; k < 2; k++) {
		s_vp.on[k] = (b.pl[k].pa & 0x40) != 0;
		s_vp.sx[k] = b.pl[k].sx;
		s_vp.sy[k] = b.pl[k].sy;
	}
	s_vp.pal = b.palbank >> 6;
	rbx_video_frame_done();
	rbx_prof_leave(pa);
}

static void rebase(int32_t v)
{
	for (int u = 0; u < NU; u++) {
		z80 *z = &s_z[u];
		const int ei = z80_ei_cpu == z && z80_ei_cyc == z->cyc;
		if ((int32_t)z->cyc < v)
			z->cyc = (unsigned long)v;   // (a suspended CPU: it resumes at the resume time or later)
		z->cyc -= (unsigned long)v;
		if (ei)
			z80_ei_cyc = z->cyc;
	}
	for (int i = 0; i < 16; i++)
		if (b.bt[i >> 2][i & 3] != NEVER)
			b.bt[i >> 2][i & 3] -= v;
	for (int i = 0; i < 8; i++)   // (the sound CPU's fires before v are done)
		ctc_sync(i, v - 1);
	for (int i = 0; i < NST; i++)
		if (b.st[i] != NEVER)
			b.st[i] -= v;
	for (int u = 0; u < NU; u++)
		if (b.lst[u] != NEVER)
			b.lst[u] -= v;
	b.vbl -= v;
	b.snd_t -= v;
}

static void vblank(void)
{
	const int32_t v = b.vbl;
	for (int u = U_SND; u < NU; u++)
		catch_up(u, v, 0);
	snd_render_to(v);
	capture();
	kludge_protection();
	b.irq[U_MAIN] = b.irq[U_P0] = b.irq[U_P1] = b.irq[U_SPR] = 1;
	b.vbl = v + FRAME_CYC;
	b.vbl_seq = b.seq++;
	rebase(v);
}

static void main_step(void)
{
	s_now = (int32_t)s_z[U_MAIN].cyc;
	rbx_prof_set(CM_PA_CPU + U_MAIN);
	step1(U_MAIN, &b.irq[U_MAIN], 1);
	rbx_prof_set(CM_PA_SCHED);
}

// the boards' line timers due by t (an I/O read inside the master's instruction)
static void fire_due(int32_t t)
{
	for (;;) {
		int w;
		if (glob_next(&w) > t || w < 0)
			return;
		board_fire((w >> 2) + 1, w & 3);
	}
}

static void frame_lazy(void)
{
	z80 *m = &s_z[U_MAIN];
	for (;;) {
		int w;
		const int32_t tg = glob_next(&w);
		if (tg <= (int32_t)m->cyc) {
			if (w < 0) {
				vblank();
				return;
			}
			board_fire((w >> 2) + 1, w & 3);
			continue;
		}
		if (m->halted && !(b.irq[U_MAIN] && m->iff1) && z80_halt_skip(m, (unsigned long)tg, b.irq[U_MAIN]))
			continue;
		main_step();
	}
}

static void frame_lockstep(void)
{
	for (;;) {
		int w, k;
		const int32_t tg = glob_next(&w);
		const int32_t ts = snd_next(&k, 0);
		int bu = -1;
		int32_t bl = NEVER;
		for (int u = 0; u < NU; u++)
			if (!b.susp[u] && (int32_t)s_z[u].cyc < bl) {
				bl = (int32_t)s_z[u].cyc;
				bu = u;
			}
		if (tg <= ts && tg <= bl) {
			if (w < 0) {
				vblank();
				return;
			}
			board_fire((w >> 2) + 1, w & 3);
			continue;
		}
		if (ts <= bl) {
			snd_fire(k);
			continue;
		}
		if (bu != U_MAIN)
			note_event(bu);   // (for a halt inside its next event)
		switch (bu) {
		case U_MAIN: main_step(); break;
		case U_SND: snd_step(); break;
		default: step1(bu, &b.irq[bu], 1); break;
		}
	}
}

static void cm_frame(void)
{
	rbx_audio.frame_mhz = 50000;
	rbx_prof_set(CM_PA_SCHED);
	z80_reti_hook = snd_reti;
	if (s_lockstep)
		frame_lockstep();
	else
		frame_lazy();
	rbx_prof_set(RBX_PA_DRIVER);
}

// ---- the video ----
static void cm_render(void)
{
	memcpy(rbx_video.palette, s_vpens, sizeof(s_vpens));
	uint16_t *const bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = BLACK_PEN;
	const uint16_t base = (uint16_t)(s_vp.pal * 0x100);
	for (int k = 1; k >= 0; k--) {
		if (!s_vp.on[k])
			continue;
		const uint8_t *fb = s_vfb + k * 0x10000;
		for (int y = 0; y < 256; y++) {
			const int dy = (y - s_vp.sy[k]) & 0xff;
			if (dy >= VIS_H)
				continue;
			const uint8_t *row = fb + y * 256;
			uint16_t *d = bm + dy * pitch;
			for (int x = 0; x < 256; x++) {
				const uint8_t pix = row[x];
				if (pix) {
					const int dx = (x - s_vp.sx[k]) & 0xff;
					if (dx < VIS_W)
						d[dx] = (uint16_t)(pix + base);
				}
			}
		}
	}
	const uint8_t *fb = s_vfb + 2 * 0x10000;
	for (int y = 0; y < VIS_H; y++) {
		const uint8_t *row = fb + y * 256;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++)
			if (row[x])
				d[x] = (uint16_t)(row[x] + base);
	}
}

// ---- setup ----
static void pio_cb(z80pio_t *p, void *user)
{
	memset(p, 0, sizeof(*p));
	p->user = user;
}

static void cpu_setup(void)
{
	static uint8_t (*const rd[NU])(void *, uint16_t) = { main_r, snd_r, plane_r0, plane_r1, spr_r };
	static void (*const wr[NU])(void *, uint16_t, uint8_t) = { main_w, snd_w, plane_w0, plane_w1, spr_w };
	static uint8_t (*const in[NU])(z80 *, uint8_t) = { main_in, snd_in, plane_in, plane_in, spr_in };
	static void (*const out[NU])(z80 *, uint8_t, uint8_t) = { main_out, snd_out, plane_out, plane_out, spr_out };
	for (int u = 0; u < NU; u++) {
		s_z[u].read_byte = rd[u];
		s_z[u].write_byte = wr[u];
		s_z[u].port_in = in[u];
		s_z[u].port_out = out[u];
		s_z[u].userdata = NULL;
		s_z[u].op_rom = NULL;
		s_z[u].read_map = s_map[u];
	}
}

static void maps_setup(void)
{
	for (int p = 0; p < 256; p++) {
		s_map[U_SND][p] = s_sndram + (p << 8);
		s_map[U_P0][p] = s_pram[0] + (p << 8);
		s_map[U_P1][p] = s_pram[1] + (p << 8);
	}
	map_main();
	map_sprite();
}

static void pios_setup(void)
{
	pio_cb(&s_pio48, NULL);
	s_pio48.in_p[0] = pio48_pa_r;
	s_pio48.out_p[0] = pio48_pa_w;
	s_pio48.in_p[1] = pio48_pb_r;
	s_pio48.out_p[1] = pio48_pb_w;
	pio_cb(&s_pio49, NULL);
	s_pio49.in_p[1] = pio49_pb_r;
	s_pio49.out_p[1] = pio49_pb_w;
	for (int k = 0; k < 2; k++) {
		pio_cb(&s_ppio[k][0], (void *)(intptr_t)k);
		s_ppio[k][0].out_p[0] = ppio_pa_w;
		s_ppio[k][0].out_p[1] = ppio_pb_w;
		pio_cb(&s_ppio[k][1], (void *)(intptr_t)k);
		s_ppio[k][1].out_p[0] = ppio_sx_w;
		s_ppio[k][1].out_p[1] = ppio_sy_w;
	}
	for (int k = 0; k < 3; k++)
		pio_cb(&s_spio[k], NULL);
	s_spio[0].out_p[0] = spio0_pa_w;
	s_spio[0].out_p[1] = spio0_pb_w;
	s_spio[2].out_p[0] = spio2_pa_w;
	s_spio[2].out_p[1] = spio2_pb_w;
}

static void cm_reset(void)
{
	rbx_video_wait_idle();
	const int32_t h1 = b.hack1, h2 = b.hack2;
	memset(&b, 0, sizeof(b));
	b.hack1 = h1;
	b.hack2 = h2;
	b.rnd = 0x9d14abd7u;
	memset(s_ram0, 0, 0x40000);
	memset(s_pram[0], 0, 0x10000);
	memset(s_pram[1], 0, 0x10000);
	memset(s_sndram, 0, 0x10000);
	memset(s_sram, 0, 0x40000);
	memset(s_fb, 0, 3 * 0x10000);
	for (int i = 0; i <= BLACK_PEN; i++)
		s_pens[i] = 0;
	for (int u = 0; u < NU; u++) {
		z80_init(&s_z[u]);
		s_z[u].int_data = 0xff;
		// (z80_device::device_start's registers)
		s_z[u].sp = 0;
		s_z[u].a = 0;
		s_z[u].sf = s_z[u].zf = s_z[u].yf = s_z[u].hf = s_z[u].xf = s_z[u].pf = s_z[u].nf = s_z[u].cf = 0;
		s_z[u].ix = s_z[u].iy = 0xffff;
	}
	cpu_setup();
	for (int i = 0; i < 16; i++)
		b.bt[i >> 2][i & 3] = NEVER;
	for (int i = 0; i < NST; i++)
		b.st[i] = NEVER;
	for (int u = 0; u < NU; u++)
		b.lst[u] = NEVER;
	b.vbl = FRAME_CYC;   // (the screen counts its first vblank as at time 0, the next one comes a frame later)
	b.vbl_seq = b.seq++;
	// master board (constructor, machine_reset)
	b.pa = b.pb = b.pb49 = 0xff;
	b.rambank = 3;
	maps_setup();
	// the boards halt themselves 2 us after the reset (interface_pre_reset; the sprite board's device_reset again)
	btimer(U_SND, T_HALT_ON, 8);
	btimer(U_P0, T_HALT_ON, 8);
	btimer(U_P1, T_HALT_ON, 8);
	btimer(U_SPR, T_HALT_ON, 8);
	b.s_size = 0xff;
	pios_setup();
	z80pio_reset(&s_pio48);
	z80pio_reset(&s_pio49);
	for (int k = 0; k < 2; k++) {
		z80pio_reset(&s_ppio[k][0]);
		z80pio_reset(&s_ppio[k][1]);
	}
	for (int k = 0; k < 3; k++)
		z80pio_reset(&s_spio[k]);
	// sound board, in its devices' order: the CTCs, the AYs (port A's first write), the FIFO, the MSM5205
	b.ctc[0][0].clk = 2;   // 2 MHz
	b.ctc[0][1].clk = 2;
	b.ctc[1][0].clk = b.ctc[1][1].clk = b.ctc[1][2].clk = 4;   // 1 MHz
	ctc_reset(0);
	ctc_reset(1);
	s_snow = 0;
	ay8910_reset(&s_ay[0]);
	ay8910_reset(&s_ay[1]);
	fifo_reset(0);
	msm5205_reset(&s_msm);
	b.vck = 0;
	map_main();
	map_sprite();
	z80_break = 0;
}

static int cm_supported(const char *machine) { return !strcmp(machine, "cedar_magnet"); }

static void nv_save(void)
{
	if (!s_nv_path[0] || !b.disk_dirty || !s_disk)
		return;
	FILE *f = fopen(s_nv_path, "wb");
	if (f) {
		fwrite(s_disk, 1, DISK_NV, f);
		fclose(f);
	}
}

static void cm_exit(void)
{
	rbx_video_wait_idle();
	nv_save();
	s_nv_path[0] = 0;
	z80_reti_hook = NULL;
	free(s_ram0);
	free(s_pram[0]);
	free(s_pram[1]);
	free(s_sndram);
	free(s_sram);
	free(s_fb);
	free(s_vfb);
	s_ram0 = s_pram[0] = s_pram[1] = s_sndram = s_sram = s_fb = s_vfb = NULL;
}

static int cm_init(const rbx_game *g)
{
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_disk = rbx_region("flop:disk", &s_disk_size);
	if (!s_rom || s_rom_size < 0x2000 || !s_disk || s_disk_size < 0x100000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_lockstep = getenv("RBX_CEDMAG_LOCKSTEP") && atoi(getenv("RBX_CEDMAG_LOCKSTEP"));
	rbx_prof_name(RBX_PA_DRV, s_cm_pa_names, CM_PA_END - RBX_PA_DRV);
	s_coin1 = rbx_port_find("COIN1");
	s_coin2 = rbx_port_find("COIN2");
	s_p1 = rbx_port_find("P1_IN");
	s_p2 = rbx_port_find("P2_IN");
	s_test = rbx_port_find("TEST");
	s_ram0 = calloc(1, 0x40000);
	s_pram[0] = calloc(1, 0x10000);
	s_pram[1] = calloc(1, 0x10000);
	s_sndram = calloc(1, 0x10000);
	s_sram = calloc(1, 0x40000);
	s_fb = calloc(3, 0x10000);
	s_vfb = calloc(3, 0x10000);
	for (int i = 0; i < 2; i++) {
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, 2000000, AY8910_LEGACY_OUTPUT, 128, AY_DIV, 0);   // (route 0.5)
		s_ay[i].user = NULL;
	}
	s_ay[1].port_a_write = ay1_porta_w;
	msm5205_init(&s_msm, 500000, MSM5205_SEX_4B, NULL);
	if (!s_ram0 || !s_pram[0] || !s_pram[1] || !s_sndram || !s_sram || !s_fb || !s_vfb ||
	    rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS_W, VIS_H, BLACK_PEN + 1)) {
		rbx_fail("%s: out of memory", g->set);
		cm_exit();
		return -1;
	}
	// the floppy image kept as NVRAM (MAME floppy_nvram: the first 0xf0000 bytes)
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t *tmp = malloc(DISK_NV);
				if (tmp && fread(tmp, 1, DISK_NV, f) == DISK_NV)
					memcpy(s_disk, tmp, DISK_NV);
				free(tmp);
				fclose(f);
			}
		}
	}
	b.hack1 = b.hack2 = -1;
	cm_reset();
	return 0;
}

static int cm_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "cedmag", &b, (uint32_t)offsetof(struct cm_state, state_end));
	rc |= rbx_state_io(ctx, "ram0", s_ram0, 0x40000);
	rc |= rbx_state_io(ctx, "pram0", s_pram[0], 0x10000);
	rc |= rbx_state_io(ctx, "pram1", s_pram[1], 0x10000);
	rc |= rbx_state_io(ctx, "sndram", s_sndram, 0x10000);
	rc |= rbx_state_io(ctx, "sram", s_sram, 0x40000);
	rc |= rbx_state_io(ctx, "fb", s_fb, 3 * 0x10000);
	rc |= rbx_state_io(ctx, "disk", s_disk, DISK_NV);
	rc |= rbx_state_io(ctx, "ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay1", &s_ay[1], ay8910_state_size());
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	z80pio_t *pios[9] = { &s_pio48, &s_pio49, &s_ppio[0][0], &s_ppio[0][1], &s_ppio[1][0], &s_ppio[1][1],
	                      &s_spio[0], &s_spio[1], &s_spio[2] };
	for (int i = 0; i < 9; i++)
		rc |= rbx_state_io(ctx, "pio", (uint8_t *)pios[i] + Z80PIO_STATE_OFFSET, (uint32_t)Z80PIO_STATE_SIZE);
	z80 zs[NU];
	memcpy(zs, s_z, sizeof(zs));
	for (int u = 0; u < NU; u++)
		rc |= rbx_state_io(ctx, "z80", &zs[u], sizeof(z80));
	if (!rc && load) {
		memcpy(s_z, zs, sizeof(zs));
		cpu_setup();
		map_main();
		map_sprite();
		for (int i = 0; i < 0x400; i++)
			set_pen(i);
	}
	return rc ? -1 : 0;
}

static int cm_save(void *ctx) { return cm_state_io(ctx, 0); }
static int cm_load(void *ctx) { return cm_state_io(ctx, 1); }

const rbx_driver rbx_drv_cedmag = { "EFO Cedar Magnet System", cm_init, cm_exit, cm_reset, cm_frame, cm_save, cm_load,
                                    cm_supported, cm_render, NULL };
