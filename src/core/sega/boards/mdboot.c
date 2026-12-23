/*  Sega Mega Drive based arcade bootlegs. Ported from MAME src/mame/sega/megadriv_acbl.cpp (BSD-3-Clause,
    copyright-holders: David Haywood, Stephane Humbert) and the Mega Drive base of src/mame/sega/megadriv.cpp
    (BSD-3-Clause, David Haywood) with src/devices/machine/sega_md_ioport.cpp (BSD-3-Clause, Vas Crabb).
    A 68000 at MCLK / 7 (7.67 MHz), the 315-5313 VDP (video/c2_vdp.c with the Mega Drive's interrupt wiring and its
    colour RAM), a Z80 at MCLK / 15 with 8 KB of RAM (bus request / reset by the 68000, its window on the 68000's
    space), a YM2612 at MCLK / 7 and the VDP's SN76489; the three I/O ports (3 or 6 button pads, the third port the
    bootleg's coins). Each bootleg's descrambling and protection as MAME: the PIC16C57 of Aladdin / Bare Knuckle II /
    Jurassic Park, the DIP switches at 0x770070, the Conny boards' check address, coin NMI and 3 in 1 banking.
    Sega Mega-Tech, ported from MAME src/mame/sega/megatech.cpp (BSD-3-Clause, copyright-holders: David Haywood,
    Barry Rodewald) with src/devices/machine/cxd1095.cpp (BSD-3-Clause, AJR): the cartridge's Mega Drive game, or its
    SMS game on the Mega Drive's Z80 with the VDP in mode 4 (video/sms_vdp.c), and the BIOS board (a Z80, its
    315-5246 VDP and two CXD1095 I/O chips) that selects and resets the game. Only the game's screen is shown.
    Sega Mega Play, ported from MAME src/mame/sega/megaplay.cpp (BSD-3-Clause, copyright-holders: David Haywood,
    Barry Rodewald): the same BIOS board idea, its 315-5246 drawn over the game (stretched 256 to the game's width),
    the RAM shared with the sound Z80 and the BIOS's window on the 68000's space.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cheat_cpu.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m68k_spin.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/pic16c5x/pic16c5x.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/sn76496.h"
#include "../../sound/okim6295.h"
#include "../video/c2_vdp.h"
#include "../video/sms_vdp.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MCLK 53693175u
#define CPU_CLOCK (MCLK / 7)
#define Z80_CLOCK (MCLK / 15)
#define YM_CLOCK (MCLK / 7)
#define PSG_CLOCK (MCLK / 15)
#define PIC_CLOCK (4000000 / 4)
#define FRAME_MHZ_MD 59922       // MCLK / 10 / 262 / 342
#define FRAME_MHZ s_frame_mhz    // (megadriv_ybox: set_framerate(60))
#define LINES 262
#define VIS_W 320
#define VIS_H 224
#define NPENS (512 * 3)
#define BLACK NPENS
#define TH_IDLE_LINES 24
#define SLICES 4                 // the Z80 / YM steps a line         // the 6 button pad's 1.5 ms timeout

extern void (*rbx_m68k_int_hook)(int level);
extern unsigned int m68k_read_memory_8(unsigned int address);
extern unsigned int m68k_read_memory_16(unsigned int address);
extern void m68k_write_memory_8(unsigned int address, unsigned int value);

enum { MAP_MD, MAP_BOOTLEG, MAP_MCU, MAP_SSF2, MAP_CONNY, MAP_CONNY3, MAP_YBOX, MAP_MEGATECH, MAP_MEGAPLAY };
#define MT_BIOS (s_map == MAP_MEGATECH || s_map == MAP_MEGAPLAY)   // (a BIOS board: its Z80 and 315-5246)
// (megadriv_ybox: puckpkmn / jingling / puckpkmnb map the 0x4b2476 and 0x70001c values and drop the Z80 window's
// writes as MAME's puckpkmnb_map, jzth its 0x710000 counter, songjang / shuifeng the protval latch)
enum { Y_PUCKPKMN, Y_JINGLING, Y_PUCKPKMNB, Y_JZTH, Y_SONGJANG, Y_SHUIFENG };
enum { X_NONE, X_DSW770, X_BAREK2CH, X_BAREK3, X_SONIC2MB, X_CONNY };
enum { P_PAD1, P_PAD2, P_EXP, P_DSW, P_DSWA, P_DSWB, P_DSWC, P_IN0, P_COINS, P_YP2, P_YP1, P_YUNK, P_YDSW1, P_YDSW2,
       P_BDSW0, P_BDSW1, P_BIN0, P_BIN1, P_TEST, P_COIN, P_DSW0, P_NPORTS };

// ---- configuration ----
static int s_map, s_extra, s_6button, s_mcu, s_biohzd, s_version, s_ybox;
static okim6295_t s_oki;
static uint32_t s_frame_mhz = FRAME_MHZ_MD;
static uint32_t s_conny_addr, s_conny_val;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static const uint8_t *s_pic_rom;
static uint32_t s_pic_size;
static pic16c5x_t s_pic;
static sn76496_t s_psg;
static z80 s_z80;
static int s_port[P_NPORTS];
static uint32_t s_cover[P_NPORTS];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int s_line_cycles, s_slice_base;
static m68k_spin_t s_spin;
// the visible lines drawn on the rbx_aux2 worker: each queued at its start, drawn from the VDP as it is. The worker
// may be several lines behind: the emulation waits for it before anything the drawing reads or writes changes or is
// read (a VDP write, a status read while the collision flag is clear, the vblank's copy, the save state); data and
// H/V counter reads, the PSG's port and the line starts' interrupt counters do not touch it: the same drawing as at
// each line's start
static int s_rq[256];
static volatile unsigned s_rq_head, s_rq_tail;   // (head: the emulation's, tail: the drawer's)
static int s_rpending;
static void draw_line(int line);
static void render_job(void)
{
	unsigned tl = __atomic_load_n(&s_rq_tail, __ATOMIC_ACQUIRE);
	const unsigned hd = __atomic_load_n(&s_rq_head, __ATOMIC_ACQUIRE);
	while (tl != hd) {
		draw_line(s_rq[tl & 255]);
		tl++;
		__atomic_store_n(&s_rq_tail, tl, __ATOMIC_RELEASE);
	}
}
static void vdp_sync(void)
{
	if (s_rpending) {
		rbx_aux2_sync();
		s_rpending = 0;
	}
}
static void vdp_sync_read(uint32_t o)   // (a VDP read: only a status read with the collision flag still clear)
{
	if ((o & 0x1c) == 0x04 && !c2vdp_collision())
		vdp_sync();
}
static void vdp_sync_write(uint32_t o)
{
	if ((o & 0x1e) < 0x10 || (o & 0x1e) > 0x16)   // (0x10-0x16: the PSG)
		vdp_sync();
}
static const uint8_t *s_zmap[256];   // (the Z80's RAM pages, read directly)
static uint32_t s_zrom_lo, s_zrom_hi; // (the 68000 ROM the Z80's window reads directly)

// ---- state ----
static struct {
	uint16_t ram[0x8000];      // 0xe00000 (host words)
	uint16_t bram[0x1200];     // md_bootleg 0x200000-0x2023ff
	uint8_t zram[0x2000];
	uint16_t fb[VIS_H * VIS_W];   // (not used any more: kept for the save states' layout; the lines go to s_fbs)
	int32_t width;
	// Z80 control
	int32_t z80_is_reset, z80_has_bus, z80_irq;
	uint32_t z80_bank;
	// I/O ports (sega_md_ioport: data, ctrl, s_ctrl; the pads' TH and 6 button phase)
	uint8_t io_data[3], io_ctrl[3], io_sctrl[3], io_tx[3];
	uint8_t th[2], phase[2];
	int32_t th_idle[2];
	// PIC (md_boot_mcu_state)
	uint8_t mcu_porta, mcu_portc, in_lsb, in_msb, out_lsb, out_msb;
	// Conny: the coin NMI, the 3 in 1 bank
	int32_t nmi_lines;        // positive: pending pulse; negative: acknowledged pulse, counting back to zero
	uint8_t coin_prev, coin_imp, gamebank;
	uint32_t rnd;
	uint32_t frame;
	uint64_t cpu_frac, z80_frac, ym_frac, psg_frac, pic_frac;
	// megadriv_ybox: the protection, the OKI held at the YM's rate
	int32_t protcount;
	uint16_t protval;
	uint32_t oki_frac;
	int32_t oki_last;
	uint8_t state_end;
} *t;

static struct {
	const uint16_t *fb;
	const uint16_t *ov;          // (Mega Play: the BIOS's layer, 256 wide; OV_NONE where not shown)
	const uint8_t *ovrow;
	int width;
} *s_snap;
// the lines drawn into one of two frames: at vblank the render thread gets it and the next frame goes to the other
// (the render thread is done with that one: rbx_video_wait_idle), no frame copy on the emulation thread
static uint16_t *s_fbs[2];
static int s_draw;

static uint32_t s_pens[NPENS];
#define SMS_PEN (BLACK + 1)      // (the 315-5313's SMS colours: Mega-Tech; the 315-5124's: Mega Play)
#define OV_NONE 0xffff

// ---- Mega-Tech: the state (the code after the Z80's) ----
#define MT_HPOS 342              // (the SMS VDPs' line: 228 Z80 cycles)
#define MT_VPOS0 27              // (the screens' first visible line in the 315-5124's frame)
static int s_mt_sms;             // the cartridge is an SMS game (its "sms_pin")
static const uint8_t *s_mt_bios;
static smsvdp_t s_mt_vdp1;       // the BIOS's 315-5246
static smsvdp_t s_mt_svdp;       // the 315-5313's mode 4 (the SMS games)
static z80 s_bz80;
static const uint8_t *s_bmap[256];
static unsigned long s_mt_gbase, s_mt_bbase;   // (the Z80s' cycle counts at the line's start)
static struct {
	uint8_t ram[0x2000];         // the BIOS's 0x4000-0x5fff
	uint8_t bram[0x8000];        // the BIOS's 0x3000-0x3fff: a page per cartridge slot
	uint8_t vram1[0x4000];
	uint8_t svram[0x4000];
	uint8_t sram[0x2000];        // the SMS game's RAM (0xc000-0xdfff)
	uint8_t latch[2][5], dir[2][5];   // the CXD1095s
	uint8_t cart_sel, port_ctrl, svdp_latch, run68k;
	uint8_t page[3];             // the SMS game's ROM pages
	int32_t birq, sirq;
	uint32_t bank_addr;
	uint64_t bz80_frac;
	// Mega Play (mplay_state)
	uint8_t ic3[0x1000];         // the BIOS's 0x6800-0x77ff
	uint8_t bios_mode, bios_bank, bios_width, b6600, b6403, b6404, io_exp, readpos;
	uint16_t game_banksel;
	uint8_t state_end;
} *mt;
static struct {
	uint16_t ic36[0x8000];       // (MAME's old code: a byte in each word; the sound Z80 sees the words' bytes)
	uint8_t ic37[0x10000];
} *mp;
static sn76496_t s_mp_psg;       // the BIOS VDP's PSG
static uint16_t *s_ovs[2];       // the BIOS's layer, a frame each (as s_fbs)
static uint8_t s_ovrow[2][VIS_H];   // (a line of it shows something)
#define MP_IC36B ((uint8_t *)mp->ic36)   // (the sound Z80's view: the host's byte order, as MAME on a little endian host)
// ---- inputs ----
static uint32_t port_rd(int i)
{
	if (s_port[i] < 0)
		return 0;   // (MAME: an unmapped read is 0)
	return rbx_port_read(s_port[i]) & s_cover[i];
}

// md_ctrl_state ioport_in_3button / 6button
static uint8_t pad_in(int n)
{
	uint32_t pad = port_rd(n ? P_PAD2 : P_PAD1);
	if (s_map == MAP_MEGAPLAY)   // (start1_r / start2_r: the start buttons through the BIOS)
		pad = (pad & ~0x80u) | ((uint32_t)(mt->bios_bank >> (4 + n)) & 1) << 7;
	const int ph = s_6button ? t->phase[n] : 0;
	if (ph == 2 && !t->th[n])
		return (uint8_t)(((pad >> 6) & 3) << 4);
	if (ph == 3)
		return t->th[n] ? (uint8_t)((((pad >> 4) & 3) << 4) | ((pad >> 8) & 0x0f)) : (uint8_t)((((pad >> 6) & 3) << 4) | 0x0f);
	if (t->th[n])
		return (uint8_t)(pad & 0x3f);
	return (uint8_t)((((pad >> 6) & 3) << 4) | (pad & 3));
}

static void pad_out(int n, uint8_t data)
{
	const uint8_t th = (data >> 6) & 1;
	if (s_6button) {
		if (!th)
			t->th_idle[n] = 0;
		else if (!t->th[n]) {
			t->th_idle[n] = TH_IDLE_LINES;
			t->phase[n] = (uint8_t)((t->phase[n] + 1) & 3);
		}
	}
	t->th[n] = th;
}

static uint8_t io_data_r(int p)
{
	const uint8_t outmask = (uint8_t)(t->io_ctrl[p] | 0x80), inmask = (uint8_t)~outmask;
	uint8_t r = (uint8_t)((t->io_data[p] & outmask) | (0x40 & inmask));
	if (inmask & 0x3f) {
		const uint8_t in = p < 2 ? pad_in(p) : s_map == MAP_MEGAPLAY ? mt->io_exp : (uint8_t)(s_port[P_EXP] >= 0 ? port_rd(P_EXP) : 0x3f);
		r |= in & inmask;
	}
	return r;
}
static void io_update_out(int p)
{
	if (p < 2)
		pad_out(p, (uint8_t)((t->io_data[p] | ~t->io_ctrl[p]) & 0x7f));
	else if (s_map == MAP_MEGAPLAY)   // mp_io_exp_out
		mt->io_exp = (uint8_t)(((t->io_data[2] | ~t->io_ctrl[2]) & 0x07) | (mt->io_exp & 0xf8));
}
static void io_data_w(int p, uint8_t v) { t->io_data[p] = v; io_update_out(p); }
static void io_ctrl_w(int p, uint8_t v) { t->io_ctrl[p] = v; io_update_out(p); }

static uint8_t io_r8(uint32_t a)   // 0xa10000-0xa1001f (a byte; both halves of the word read the same)
{
	const int o = (int)((a >> 1) & 0x0f);
	switch (o) {
	case 0: return (uint8_t)s_version;
	case 1: case 2: case 3: return io_data_r(o - 1);
	case 4: case 5: case 6: return t->io_ctrl[o - 4];
	case 7: case 10: case 13: return t->io_tx[(o - 7) / 3];
	case 8: case 11: case 14: return 0;
	default: return t->io_sctrl[(o - 9) / 3];
	}
}
static void io_w8(uint32_t a, uint8_t v)
{
	const int o = (int)((a >> 1) & 0x0f);
	switch (o) {
	case 1: case 2: case 3: io_data_w(o - 1, v); break;
	case 4: case 5: case 6: io_ctrl_w(o - 4, v); break;
	case 7: case 10: case 13: t->io_tx[(o - 7) / 3] = v; break;
	case 9: case 12: case 15: t->io_sctrl[(o - 9) / 3] = (uint8_t)(v & 0xf8); break;
	default: break;
	}
}

// ---- interrupts ----
static void update_irq(void)
{
	m68k_set_irq(t->nmi_lines > 0 ? 7 : c2vdp_irq6() ? 6 : c2vdp_irq4() ? 4 : 0);
}
static void int_taken(int level)
{
	if (level == 7 && t->nmi_lines > 0)
		t->nmi_lines = -t->nmi_lines;
	if (level == 6 || level == 4)
		c2vdp_ack_md();
	update_irq();
}

static void conny_nmi_tick(void)
{
	if (t->nmi_lines > 0) {
		if (--t->nmi_lines == 0)
			update_irq();
	} else if (t->nmi_lines < 0)
		t->nmi_lines++;
}

static void mt_sync_pages(void);
static uint8_t m_read8(uint32_t a);
static void m_write8(uint32_t a, uint8_t d);
static uint8_t mt_sms_in(uint8_t p);
static void mt_sms_out(uint8_t p, uint8_t v);

// ---- the Z80 ----
static uint32_t rnd16(void)
{
	t->rnd = t->rnd * 1103515245u + 12345u;
	return (t->rnd >> 16) & 0xffff;
}
static int z80_ok(void) { return !t->z80_has_bus && !t->z80_is_reset; }   // (the 68000 may touch the Z80's side)

static void z80_reset_line(void)
{
	if (t->z80_is_reset) {
		rbx_ym_reset(0);
		return;
	}
}

static void bank_w(uint8_t bit) { t->z80_bank = ((t->z80_bank >> 1) | ((uint32_t)(bit & 1) << 23)) & 0xff8000; }

static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (s_mt_sms && a < 0xe000)   // (set_genz80_as_sms: the ROM and RAM, the rest still the 68000's window)
		return a >= 0xc000 ? mt->sram[a & 0x1fff] : s_rom[(uint32_t)mt->page[a >> 14] * 0x4000 + (a & 0x3fff)];
	if (a < 0x4000) return (s_map == MAP_MEGAPLAY && a >= 0x2000) ? MP_IC36B[a - 0x2000] : t->zram[a & 0x1fff];
	if (a < 0x6000) return rbx_ym_read(0, a & 3);
	if (a < 0x7f00) return 0xff;
	if (a < 0x8000) {   // megadriv_z80_vdp_read
		const int o = a & 0xff;
		if ((o & ~1) >= 0x04 && (o & ~1) <= 0x0e) {
			vdp_sync_read((uint32_t)(o & 0x1e));
			c2vdp_set_line_cycle(0, s_line_cycles);
			const uint16_t w = c2vdp_read((uint32_t)(o & 0x1e));
			return (uint8_t)((o & 1) ? w : w >> 8);
		}
		return (uint8_t)rnd16();
	}
	const uint32_t ad = t->z80_bank + (a & 0x7fff);
	if (ad >= s_zrom_lo && ad < s_zrom_hi)   // (plain ROM: what m68k_read_memory_8 reads there)
		return s_rom[ad ^ 1];
	return (uint8_t)m68k_read_memory_8(ad);
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_mt_sms) {
		if (a < 0xc000)
			return;
		if (a < 0xe000) {
			mt->sram[a & 0x1fff] = v;
			return;
		}
		if (a >= 0xfffc) {   // mt_sms_standard_rom_bank_w
			mt->sram[0x1ffc + (a & 3)] = v;
			if (a & 3) {
				mt->page[(a & 3) - 1] = v & 0x1f;
				mt_sync_pages();
			}
			return;
		}
		m68k_write_memory_8(t->z80_bank + (a & 0x7fff), v);
		return;
	}
	if (a < 0x4000) {
		if (s_map == MAP_MEGAPLAY && a >= 0x2000)
			MP_IC36B[a - 0x2000] = v;
		else
			t->zram[a & 0x1fff] = v;
	} else if (a < 0x6000) rbx_ym_write(0, a & 3, v);
	else if (a < 0x6100) bank_w(v);
	else if (a >= 0x7f00 && a < 0x8000) {
		const int o = a & 0xff;
		if (o == 0x11 || o == 0x13 || o == 0x15 || o == 0x17)
			sn76496_write(&s_psg, v);
	} else if (a >= 0x8000)
		m68k_write_memory_8(t->z80_bank + (a & 0x7fff), v);
}
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; return s_mt_sms ? mt_sms_in(p) : 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; if (s_mt_sms) mt_sms_out(p, v); }

static void z_setup(void)
{
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_zmap;
	s_z80.int_data = 0xff;
}

// ---- Mega-Tech ----
static void mt_sync_pages(void)
{
	for (int p = 0; p < 0xc0; p++)
		s_zmap[p] = s_rom + (uint32_t)mt->page[p >> 6] * 0x4000 + (uint32_t)(p & 0x3f) * 256;
	for (int p = 0xc0; p < 0xe0; p++)
		s_zmap[p] = mt->sram + (p & 0x1f) * 256;
	for (int p = 0xe0; p < 0x100; p++)
		s_zmap[p] = NULL;
}

static int mt_hpos(const z80 *z, unsigned long base) { return (int)((z->cyc - base) * 3 / 2); }

// the SMS game's ports (set_genz80_as_sms; the rest is the Mega Drive Z80's nop map)
static uint8_t mt_pad(int n) { return (uint8_t)port_rd(n ? P_PAD2 : P_PAD1); }
static uint8_t mt_dc(void) { return (uint8_t)((mt_pad(0) & 0x3f) | ((mt_pad(1) & 0x03) << 6)); }
static uint8_t mt_dd(void) { return (uint8_t)(((mt_pad(1) & 0x3c) >> 2) | 0x10); }
static uint8_t mt_sms_in(uint8_t p)
{
	s_mt_svdp.hpos = mt_hpos(&s_z80, s_mt_gbase);
	if (p >= 0x40 && p < 0x80)
		return (p & 1) ? 0 : smsvdp_vcount(&s_mt_svdp);   // (the H counter is only latched by a light gun)
	if (p >= 0x80 && p < 0xc0) {
		if (!(p & 1))
			return smsvdp_data_r(&s_mt_svdp);
		const uint8_t r = smsvdp_ctrl_r(&s_mt_svdp);
		mt->sirq = smsvdp_int(&s_mt_svdp);
		return r;
	}
	if (p == 0xdc)
		return mt_dc();
	if (p == 0x10 || (p >= 0xdd && p <= 0xdf))
		return mt_dd();
	return 0;
}
static void mt_sms_out(uint8_t p, uint8_t v)
{
	s_mt_svdp.hpos = mt_hpos(&s_z80, s_mt_gbase);
	if (p >= 0x40 && p < 0x80)
		sn76496_write(&s_psg, v);
	else if (p >= 0x80 && p < 0xc0) {
		if (!(p & 1))
			smsvdp_data_w(&s_mt_svdp, v);
		else {
			smsvdp_ctrl_w(&s_mt_svdp, v);
			mt->sirq = smsvdp_int(&s_mt_svdp);
		}
	}
}

// switch_cart: the game reset, then started on its CPU (the 68000, or the Z80 for an SMS game); the other slots
// are empty: their game stays in reset and the 68000's ROM reads 0
static void mt_switch_cart(void)
{
	vdp_sync();
	t->z80_is_reset = 1;
	rbx_ym_reset(0);
	c2vdp_reset();
	sn76496_reset(&s_psg);
	smsvdp_reset(&s_mt_svdp);
	if (mt->cart_sel) {
		mt->run68k = 0;
		return;
	}
	if (!s_mt_sms) {
		mt->run68k = 1;
		m68k_pulse_reset();
		update_irq();
		return;
	}
	mt->run68k = 0;
	memset(mt->sram, 0, sizeof(mt->sram));
	mt->page[0] = 0;
	mt->page[1] = 1;
	mt->page[2] = 2;
	mt_sync_pages();
	s_mt_svdp.md_latch = 0;
	mt->sirq = 0;
	const unsigned long cyc = s_z80.cyc;   // (the line's position kept)
	z_setup();
	s_z80.cyc = cyc;
	t->z80_is_reset = 0;
	t->z80_has_bus = 1;
}

// the CXD1095s: 0 (DSW0, DSW1, the cartridge select on E), 1 (IN0, IN1, the lamps)
static uint8_t mt_cxd_r(int c, int o)
{
	if (o >= 5)
		return 0;
	uint8_t mask = mt->dir[c][o];
	if (o == 4)
		mask &= 0x0f;
	uint8_t in = 0;
	if (mask && o < 2)
		in = (uint8_t)(port_rd(c ? (o ? P_BIN1 : P_BIN0) : (o ? P_BDSW1 : P_BDSW0)) & mask);
	return (uint8_t)(in | (mt->latch[c][o] & ~mt->dir[c][o]));
}
static void mt_cxd_w(int c, int o, uint8_t d)
{
	if (o < 5) {
		if (o == 4)
			d &= 0x0f;
		mt->latch[c][o] = d;
		if (c == 0 && o == 4) {   // cart_select_w
			mt->cart_sel = (uint8_t)(d & ~mt->dir[0][4] & 0x07);
			mt_switch_cart();
		}
	} else if (o == 6) {
		for (int p = 0; p < 4; p++, d >>= 2)
			mt->dir[c][p] = (uint8_t)(((d & 1) ? 0x0f : 0) | ((d & 2) ? 0xf0 : 0));
	} else if (o == 7)
		mt->dir[c][4] = (uint8_t)((d & 0x0f) | 0xf0);
}

// the BIOS Z80 (megatech_bios_map / megatech_bios_portmap)
static uint8_t b_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x3000 || (a >= 0x7000 && a < 0x7800)) return s_mt_bios[a];
	if (a < 0x4000) return mt->bram[(a & 0xfff) + 0x1000u * mt->cart_sel];
	if (a < 0x6000) return mt->ram[a & 0x1fff];
	if (a >= 0x6400 && a < 0x6408) return mt_cxd_r(0, a & 7);
	if (a >= 0x6800 && a < 0x6808) return mt_cxd_r(1, a & 7);
	if (a >= 0x8000 && a < 0xa000) {
		const uint32_t ad = mt->bank_addr + (a & 0x1fff);
		return (mt->cart_sel && ad < 0x400000) ? 0 : (uint8_t)m68k_read_memory_8(ad);
	}
	return 0;
}
static void b_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x3000 && a < 0x4000) mt->bram[(a & 0xfff) + 0x1000u * mt->cart_sel] = v;
	else if (a >= 0x4000 && a < 0x6000) mt->ram[a & 0x1fff] = v;
	else if (a == 0x6000) mt->bank_addr = ((mt->bank_addr >> 1) | ((uint32_t)v << 23)) & 0xff8000;
	else if (a >= 0x6400 && a < 0x6408) mt_cxd_w(0, a & 7, v);
	else if (a >= 0x6800 && a < 0x6808) mt_cxd_w(1, a & 7, v);
	else if (a >= 0x8000 && a < 0xa000) m68k_write_memory_8(mt->bank_addr + (a & 0x1fff), v);
}
static uint8_t b_in(z80 *z, uint8_t p)
{
	(void)z;
	s_mt_vdp1.hpos = mt_hpos(&s_bz80, s_mt_bbase);
	if (p >= 0x40 && p < 0x80)
		return (p & 1) ? 0 : smsvdp_vcount(&s_mt_vdp1);
	if (p >= 0x80 && p < 0xc0) {
		if (!(p & 1))
			return smsvdp_data_r(&s_mt_vdp1);
		const uint8_t r = smsvdp_ctrl_r(&s_mt_vdp1);
		mt->birq = smsvdp_int(&s_mt_vdp1);
		return r;
	}
	if (p == 0xdc || p == 0xdd) {   // bios_joypad_r
		if (mt->port_ctrl == 0x55)
			return (uint8_t)(((mt_pad(0) & 0x40) >> 2) | ((mt_pad(1) & 0x40) >> 4) | 0xeb);
		return p == 0xdc ? mt_dc() : (uint8_t)(((mt_pad(1) & 0x3c) >> 2) | 0xf0);
	}
	return 0;
}
static void b_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	s_mt_vdp1.hpos = mt_hpos(&s_bz80, s_mt_bbase);
	if (p == 0x3f)
		mt->port_ctrl = v;
	else if (p >= 0x80 && p < 0xc0) {
		if (!(p & 1))
			smsvdp_data_w(&s_mt_vdp1, v);
		else {
			smsvdp_ctrl_w(&s_mt_vdp1, v);
			mt->birq = smsvdp_int(&s_mt_vdp1);
		}
	}
}

// ---- Mega Play: the BIOS Z80 (megaplay_bios_map / megaplay_bios_io_map) ----
#define MP_ROM 1
static uint8_t mp_bank_r(uint16_t o)   // bank_r (0x8000-0xffff)
{
	const uint32_t ad = mt->bank_addr + o;
	if (ad <= 0x3fffff) {
		if (mt->bios_mode == MP_ROM)
			return s_mt_bios[((mt->bios_bank >> 6) & 3) * 0x8000u + o];
		if (mt->bios_width & 0x08)
			return o >= 0x2000 ? (uint8_t)mp->ic36[o - 0x2000] : mp->ic37[0x2000u * (mt->bios_bank & 3) + o];
		return ad < s_rom_size ? s_rom[ad ^ 1] : 0;
	}
	if (ad >= 0xa10000 && ad <= 0xa1001f)
		return m_read8(ad);
	return 0;
}
static void mp_bank_w(uint16_t o, uint8_t v)
{
	const uint32_t ad = mt->bank_addr + o;
	if (ad <= 0x3fffff && (mt->bios_width & 0x08)) {
		if (o >= 0x2000)
			mp->ic36[o - 0x2000] = v;
		else
			mp->ic37[0x2000u * (mt->bios_bank & 3) + o] = v;
	} else if (ad >= 0xa10000 && ad <= 0xa1001f)
		m_write8(ad, v);
}
static void mp_game_w(uint8_t v)   // game_w: the 68000 bank, a bit a write
{
	if (mt->readpos == 1)
		mt->game_banksel = 0;
	mt->game_banksel |= (uint16_t)((1u << (mt->readpos - 1)) * (v & 1));
	if (++mt->readpos > 9) {
		mt->bios_mode = 0;
		mt->readpos = 1;
	}
	mt->bank_addr = ((mt->bank_addr >> 1) | ((uint32_t)v << 23)) & 0xff8000;
}
// the CXD1095s: 0 at 0x6200 (DSW0, DSW1, -, the bank select, the width), 1 at 0x6400 (TEST, COIN, the expansion,
// the game select, the reset)
static uint8_t mp_cxd_in(int c, int o)
{
	switch (c * 8 + o) {
	case 0: return (uint8_t)port_rd(P_DSW0);
	case 1: return (uint8_t)port_rd(P_YDSW1);
	case 4: return mt->io_exp;                          // bios_6204_r
	case 8: return (uint8_t)port_rd(P_TEST);
	case 9: return (uint8_t)port_rd(P_COIN);
	case 10: return mt->io_exp;                         // bios_6402_r
	case 12: return (uint8_t)((mt->b6403 & 0x10) >> 4);   // bios_6404_r
	default: return 0;
	}
}
static void mp_cxd_out(int c, int o, uint8_t d)
{
	switch (c * 8 + o) {
	case 3:   // bios_banksel_w
		mt->bios_bank = d;
		mt->bios_mode = MP_ROM;
		break;
	case 4:   // bios_width_w
		mt->bios_width = d;
		mt->io_exp = (uint8_t)((mt->io_exp & 0x07) | (d & 0xf8));
		break;
	case 10:   // bios_6402_w
		mt->io_exp = (uint8_t)((mt->io_exp & 0x07) | ((d & 0x70) >> 1));
		break;
	case 11:   // bios_gamesel_w
		mt->b6403 = d;
		mt->bios_mode = (d >> 4) & 1;
		break;
	case 12:   // bios_6404_w: the 68000's reset pulsed
		if (!(mt->b6404 & 0x0c) && (d & 0x0c) == 0x0c)
			m68k_pulse_reset();
		mt->b6404 = d;
		break;
	default: break;
	}
}
static uint8_t mp_cxd_r(int c, int o)
{
	if (o >= 5)
		return 0;
	uint8_t mask = mt->dir[c][o];
	if (o == 4)
		mask &= 0x0f;
	const uint8_t in = mask ? (uint8_t)(mp_cxd_in(c, o) & mask) : 0;
	return (uint8_t)(in | (mt->latch[c][o] & ~mt->dir[c][o]));
}
static void mp_cxd_w(int c, int o, uint8_t d)
{
	if (o < 5) {
		if (o == 4)
			d &= 0x0f;
		mt->latch[c][o] = d;
		mp_cxd_out(c, o, (uint8_t)(d & ~mt->dir[c][o]));
	} else if (o == 6) {
		for (int p = 0; p < 4; p++, d >>= 2)
			mt->dir[c][p] = (uint8_t)(((d & 1) ? 0x0f : 0) | ((d & 2) ? 0xf0 : 0));
	} else if (o == 7)
		mt->dir[c][4] = (uint8_t)((d & 0x0f) | 0xf0);
}
static uint8_t mp_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return s_mt_bios[a];
	if (a < 0x6000) return mt->ram[a & 0x1fff];
	if (a >= 0x6200 && a < 0x6208) return mp_cxd_r(0, a & 7);
	if (a >= 0x6400 && a < 0x6408) return mp_cxd_r(1, a & 7);
	if (a == 0x6600) return mt->b6600;
	if (a >= 0x6800 && a < 0x7800) return mt->ic3[a - 0x6800];
	if (a >= 0x8000) return mp_bank_r((uint16_t)(a - 0x8000));
	return 0;
}
static void mp_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x6000) mt->ram[a & 0x1fff] = v;
	else if (a == 0x6000) mp_game_w(v);
	else if (a >= 0x6200 && a < 0x6208) mp_cxd_w(0, a & 7, v);
	else if (a >= 0x6400 && a < 0x6408) mp_cxd_w(1, a & 7, v);
	else if (a == 0x6600) mt->b6600 = v;
	else if (a >= 0x6800 && a < 0x7800) mt->ic3[a - 0x6800] = v;
	else if (a >= 0x8000) mp_bank_w((uint16_t)(a - 0x8000), v);
}
static uint8_t mp_in(z80 *z, uint8_t p)
{
	(void)z;
	s_mt_vdp1.hpos = mt_hpos(&s_bz80, s_mt_bbase);
	if (p >= 0x40 && p < 0x80)
		return (p & 1) ? 0 : smsvdp_vcount(&s_mt_vdp1);   // (the H counter: only latched by a light gun)
	if (p >= 0x80 && p < 0xc0) {
		if (!(p & 1))
			return smsvdp_data_r(&s_mt_vdp1);
		const uint8_t r = smsvdp_ctrl_r(&s_mt_vdp1);
		mt->birq = smsvdp_int(&s_mt_vdp1);
		return r;
	}
	return 0;
}
static void mp_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	s_mt_vdp1.hpos = mt_hpos(&s_bz80, s_mt_bbase);
	if (p == 0x7f)
		sn76496_write(&s_mp_psg, v);
	else if (p >= 0x80 && p < 0xc0) {
		if (!(p & 1))
			smsvdp_data_w(&s_mt_vdp1, v);
		else {
			smsvdp_ctrl_w(&s_mt_vdp1, v);
			mt->birq = smsvdp_int(&s_mt_vdp1);
		}
	}
}

static void b_hooks(z80 *z)
{
	const int mpl = s_map == MAP_MEGAPLAY;
	z->read_byte = mpl ? mp_read : b_read;
	z->write_byte = mpl ? mp_write : b_write;
	z->port_in = mpl ? mp_in : b_in;
	z->port_out = mpl ? mp_out : b_out;
	z->userdata = NULL;
	z->read_map = s_bmap;
	z->op_rom = NULL;
}
static void b_setup(void)
{
	z80_init(&s_bz80);
	b_hooks(&s_bz80);
	s_bz80.int_data = 0xff;
}
static void b_run_to(unsigned long end)   // (to a cycle count: the overshoot carried into the next step)
{
	mt->birq = smsvdp_int(&s_mt_vdp1);
	z80_run(&s_bz80, end, &mt->birq, 0);
}

static void mt_reset(void)
{
	memset(mt, 0, offsetof(__typeof__(*mt), state_end));
	for (int c = 0; c < 2; c++)
		memset(mt->dir[c], 0xff, 5);
	smsvdp_reset(&s_mt_vdp1);
	b_setup();
	if (s_map == MAP_MEGAPLAY) {   // (machine_reset; the expansion port's reset output: its low bits high)
		mt->bios_mode = MP_ROM;
		mt->readpos = 1;
		mt->io_exp = 0x07;
		sn76496_reset(&s_mp_psg);
	} else
		mt_switch_cart();   // (machine_reset: switch_cart(0))
	s_mt_gbase = s_z80.cyc;
	s_mt_bbase = s_bz80.cyc;
}

// ---- the PIC (md_boot_mcu_state) ----
static uint8_t pic_read(void *ctx, int port)
{
	(void)ctx;
	if (port == 1)
		return (uint8_t)(port_rd(P_IN0) & 0xff);
	if (port == 2) {   // mcu_portc_r
		uint8_t d = 0xff;
		if (!((t->mcu_porta >> 3) & 1))
			d &= (uint8_t)port_rd(P_DSW);
		if (!((t->mcu_porta >> 1) & 1))
			d &= (t->mcu_porta & 1) ? t->in_msb : t->in_lsb;
		return d;
	}
	return 0xff;
}
static void pic_write(void *ctx, int port, uint8_t data, uint8_t mask)
{
	(void)ctx;
	(void)mask;
	if (port == 0) {   // mcu_porta_w
		if (!((data >> 2) & 1) && ((data >> 1) & 1)) {
			if (data & 1)
				t->out_msb = t->mcu_portc;
			else
				t->out_lsb = t->mcu_portc;
		}
		t->mcu_porta = data;
	} else if (port == 2)
		t->mcu_portc = data;
}

// ---- the 68000 bus ----
static void map_conny3(void)
{
	m68k_bus_map(0, 0x0fffff, s_rom + (uint32_t)(t->gamebank & 3) * 0x100000, 0x100000, 1, 0);
}

static uint16_t board_r16(uint32_t a, int *hit)   // the bootlegs' own addresses
{
	*hit = 1;
	if (s_extra == X_DSW770 && a >= 0x770070 && a <= 0x770075)
		return (uint16_t)port_rd(P_DSWA + (int)((a - 0x770070) >> 1));
	if (s_biohzd && a == 0x770078)
		return (uint16_t)port_rd(P_COINS);
	if (s_extra == X_BAREK2CH) {
		if (a == 0x380070) return (uint16_t)port_rd(P_IN0);
		if (a == 0x380078) return (uint16_t)port_rd(P_DSWA);
		if (a == 0x38007a) return (uint16_t)port_rd(P_DSWB);
	}
	if (s_extra == X_BAREK3) {
		if (a == 0x380070) return (uint16_t)port_rd(P_COINS);
		if (a == 0x380078) return (uint16_t)port_rd(P_DSW);
		if (a >= 0x380000 && a < 0x381000 && a < s_rom_size)   // (the ROM around the installed ports)
			return m68k_word(s_rom, a);
	}
	if (s_extra == X_SONIC2MB && a == 0x300000)
		return (uint16_t)port_rd(P_DSW);
	if (s_mcu && (a == 0x300000 || a == 0x330000))
		return (uint16_t)(t->out_msb << 8 | t->out_lsb);
	if (s_map == MAP_CONNY || s_map == MAP_CONNY3) {
		if (a == 0x800000) return (uint16_t)port_rd(P_DSW);
		if (a == 0x840000) return t->coin_imp;
		if (s_map == MAP_CONNY && a == s_conny_addr) return (uint16_t)s_conny_val;
	}
	if (s_map == MAP_CONNY3 && a == s_conny_addr)
		return (uint16_t)s_conny_val;
	if (s_map == MAP_YBOX) {
		if (a >= 0x700010 && a <= 0x700018) return (uint16_t)port_rd(P_YP2 + (int)((a - 0x700010) >> 1));
		if (a == 0x700022) return oki_read(&s_oki);
		if (s_ybox <= Y_PUCKPKMNB) {
			if (a == 0xa10002 || a == 0xa10004 || a == 0xa11100) return 0;   // (noprw)
			if (s_ybox != Y_PUCKPKMNB) {
				if (a == 0x4b2476) return s_ybox == Y_JINGLING ? 0x3400 : 0x3100;
				if (a == 0x70001c) return 0x000e;
			}
		}
		if (s_ybox == Y_JZTH && a == 0x710000) {   // (bl_710000_r)
			const int c = t->protcount;
			t->protcount = 0;
			return c == 4 ? 0x4 : c == 5 ? 0x5 : c == 6 ? 0xe : 0xf;
		}
		if (s_ybox >= Y_SONGJANG) {
			if (a == 0x70001c) return s_ybox == Y_SHUIFENG ? 0x0031 : 0x0002;
			if (a >= 0x400000 && a < 0x500000) return t->protval;   // (protval_r and the unhandled reads alike)
		}
	}
	*hit = 0;
	return 0;
}

static uint16_t m_read16(uint32_t a)
{
	a &= 0xfffffe;
	int hit;
	const uint16_t b = board_r16(a, &hit);
	if (hit)
		return b;
	if ((a & 0xefffe0) == 0xc00000) {   // (0xc00000 and 0xd00000)
		vdp_sync_read(a & 0x1f);
		c2vdp_set_line_cycle(s_slice_base + m68k_cycles_run(), s_line_cycles);
		return c2vdp_read(a & 0x1f);
	}
	if (s_map == MAP_MEGAPLAY && a >= 0xa02000 && a < 0xa04000) {   // extra_ram_r
		const uint32_t o = (a - 0xa02000) & ~1u;
		return (uint16_t)(mp->ic36[o ^ 1] | mp->ic36[o] << 8);
	}
	if (a >= 0xa00000 && a < 0xa02000) {
		if (!z80_ok())
			return (uint16_t)rnd16();
		return (uint16_t)(t->zram[a & 0x1fff] << 8 | t->zram[(a & 0x1fff) | 1]);
	}
	if (a >= 0xa04000 && a < 0xa04004) {
		if (!z80_ok())
			return 0;
		const uint8_t hi = rbx_ym_read(0, a & 3), lo = rbx_ym_read(0, (a & 3) | 1);
		return (uint16_t)(hi << 8 | lo);
	}
	if (a >= 0xa10000 && a < 0xa10020) {
		const uint8_t v = io_r8(a);
		return (uint16_t)(v << 8 | v);
	}
	if (a == 0xa11100) {
		const uint16_t nv = (uint16_t)rnd16();
		return (t->z80_has_bus || t->z80_is_reset) ? (uint16_t)(nv | 0x0100) : (uint16_t)(nv & 0xfeff);
	}
	return 0;
}
static uint8_t m_read8(uint32_t a)
{
	a &= 0xffffff;
	if (s_map == MAP_YBOX && s_ybox <= Y_PUCKPKMNB && (a | 1) == 0xa11101)   // (puckpkmnb_map: noprw)
		return 0;
	if (a == 0xa11101)   // (the LSB of the bus status)
		return (t->z80_has_bus || t->z80_is_reset) ? 1 : 0;
	if (a >= 0xa00000 && a < 0xa02000)
		return z80_ok() ? t->zram[a & 0x1fff] : (uint8_t)rnd16();
	if (a >= 0xa04000 && a < 0xa04004)
		return z80_ok() ? rbx_ym_read(0, a & 3) : 0;
	const uint16_t w = m_read16(a);
	return (uint8_t)((a & 1) ? w : w >> 8);
}

// megadriv_ybox writes (1: taken)
static int ybox_w(uint32_t a, uint16_t d, uint16_t mask)
{
	if (a == 0x700022) {
		if (mask & 0xff) oki_write(&s_oki, (uint8_t)d);
		return 1;
	}
	if (s_ybox <= Y_PUCKPKMNB)   // (puckpkmnb_map: nopw / noprw)
		return (a >= 0xa00000 && a < 0xa00552) || a == 0xa10002 || a == 0xa10004 || a == 0xa11100 || a == 0xa11200;
	if (s_ybox == Y_JZTH && a == 0x710000) {
		t->protcount++;
		return 1;
	}
	if (s_ybox >= Y_SONGJANG) {
		if (a >= 0x01c000 && a < 0x01d000) return 1;
		if (a >= 0x400000 && a < 0x500000) {   // (protval_w and the unhandled writes alike: data & 0xff00)
			t->protval = d & 0xff00;
			return 1;
		}
	}
	return 0;
}

static int s_mp_resync;   // (Mega Play: the Z80's bus given back in the slice)
static void z80_bus_w(int on)
{
	if (s_map == MAP_MEGAPLAY && on == t->z80_has_bus && !on) {   // (z80_run_timer at zero: the Z80 catches up now)
		s_mp_resync = 1;
		m68k_end_timeslice();
	}
	t->z80_has_bus = !on;
}
static void z80_reset_w(int release)
{
	const int was = t->z80_is_reset;
	t->z80_is_reset = !release;
	if (t->z80_is_reset)
		z80_reset_line();
	else if (was)
		z_setup();   // (the Z80 starts again from 0 when its reset is released)
}

static void m_write16(uint32_t a, uint16_t d)
{
	a &= 0xfffffe;
	if ((a & 0xefffe0) == 0xc00000) {
		vdp_sync_write(a & 0x1f);
		c2vdp_set_line_cycle(s_slice_base + m68k_cycles_run(), s_line_cycles);
		c2vdp_write(a & 0x1f, d);
		return;
	}
	if (s_map == MAP_YBOX && ybox_w(a, d, 0xffff))
		return;
	if (s_mcu && (a == 0x100000 || a == 0x200000 || a == 0x220000)) {   // mcu_w
		t->in_lsb = (uint8_t)d;
		t->in_msb = (uint8_t)(d >> 8);
		return;
	}
	if (s_map == MAP_MEGAPLAY && a >= 0xa02000 && a < 0xa04000) {   // extra_ram_w (a word: the high byte only)
		mp->ic36[a - 0xa02000] = (uint8_t)(d >> 8);
		return;
	}
	if (a >= 0xa00000 && a < 0xa04000) {
		if (z80_ok())
			t->zram[a & 0x1fff] = (uint8_t)(d >> 8);   // (a word write: the high byte, MAME)
		return;
	}
	if (a >= 0xa04000 && a < 0xa04004) {
		if (z80_ok()) {
			rbx_ym_write(0, a & 3, (uint8_t)(d >> 8));
			rbx_ym_write(0, (a & 3) | 1, (uint8_t)d);
		}
		return;
	}
	if (a == 0xa06000) { bank_w((uint8_t)d); return; }
	if (a >= 0xa10000 && a < 0xa10020) { io_w8(a, (uint8_t)d); return; }
	if (a == 0xa11100) { z80_bus_w((d >> 8) & 1); return; }
	if (a == 0xa11200) { z80_reset_w((d >> 8) & 1); return; }
}
static void m_write8(uint32_t a, uint8_t d)
{
	a &= 0xffffff;
	if ((a & 0xefffe0) == 0xc00000) {   // (byte writes reach both halves of the VDP's bus)
		vdp_sync_write(a & 0x1f);
		c2vdp_set_line_cycle(s_slice_base + m68k_cycles_run(), s_line_cycles);
		c2vdp_write(a & 0x1f, (uint16_t)(d | d << 8));
		return;
	}
	if (s_map == MAP_YBOX && ybox_w(a & ~1u, (uint16_t)(d << (a & 1 ? 0 : 8)), (uint16_t)(a & 1 ? 0x00ff : 0xff00)))
		return;
	if (s_map == MAP_CONNY3 && a == 0x820000) {   // game_bank_w
		t->gamebank = d & 3;
		map_conny3();
		return;
	}
	if (s_map == MAP_MEGAPLAY && a >= 0xa02000 && a < 0xa04000) {   // extra_ram_w (a byte)
		mp->ic36[a - 0xa02000] = d;   // (even: (offset << 1), odd: (offset << 1) ^ 1, the same index)
		return;
	}
	if (a >= 0xa00000 && a < 0xa04000) {
		if (z80_ok())
			t->zram[a & 0x1fff] = d;
		return;
	}
	if (a >= 0xa04000 && a < 0xa04004) {
		if (z80_ok())
			rbx_ym_write(0, a & 3, d);
		return;
	}
	if (a == 0xa11100) { z80_bus_w(d & 1); return; }
	if (a == 0xa11101) { z80_bus_w(d & 1); return; }
	if (a == 0xa11200 || a == 0xa11201) { z80_reset_w(d & 1); return; }
	if (a >= 0xa10000 && a < 0xa10020) {
		if (a & 1)
			io_w8(a, d);
		return;
	}
	if (a == 0xa06000 || a == 0xa06001) { bank_w(d); return; }
	if (s_mcu && ((a & ~1u) == 0x100000 || (a & ~1u) == 0x200000 || (a & ~1u) == 0x220000)) {
		// (mcu_w on a byte write: the 68000 puts the byte on both halves of its data bus)
		t->in_lsb = t->in_msb = d;
	}
}

static uint16_t vdp_dma_read(uint32_t a) { return (uint16_t)m68k_read_memory_16(a & 0xfffffe); }
static void psg_write(uint8_t d) { sn76496_write(&s_psg, d); }

// ---- video ----
static void build_pens(void)   // sega315_5313_palette: normal, shadow, highlight
{
	static const uint8_t level[15] = { 0, 29, 52, 70, 87, 101, 116, 130, 144, 158, 172, 187, 206, 228, 255 };
	for (int i = 0; i < 512; i++) {
		const int r = i & 7, g = (i >> 3) & 7, b = (i >> 6) & 7;
		s_pens[i] = (uint32_t)level[r << 1] << 16 | (uint32_t)level[g << 1] << 8 | level[b << 1];
		s_pens[i + 512] = (uint32_t)level[r] << 16 | (uint32_t)level[g] << 8 | level[b];
		s_pens[i + 1024] = (uint32_t)level[7 + r] << 16 | (uint32_t)level[7 + g] << 8 | level[7 + b];
	}
}

static void md_render(void)
{
	uint32_t *pal = rbx_video.palette;
	memcpy(pal, s_pens, sizeof(s_pens));
	pal[BLACK] = 0;
	if (s_map == MAP_MEGATECH) {   // sega315_5313_palette: the SMS compatible colours
		static const uint8_t sl[4] = { 0, 99, 162, 255 };
		for (int i = 0; i < 64; i++)
			pal[SMS_PEN + i] = (uint32_t)sl[i & 3] << 16 | (uint32_t)sl[(i >> 2) & 3] << 8 | sl[(i >> 4) & 3];
	} else if (s_map == MAP_MEGAPLAY) {   // sega315_5246_palette
		static const uint8_t lv[4] = { 0, 89, 174, 255 };
		for (int i = 0; i < 64; i++)
			pal[SMS_PEN + i] = (uint32_t)lv[i & 3] << 16 | (uint32_t)lv[(i >> 2) & 3] << 8 | lv[(i >> 4) & 3];
	}
	const int w = s_snap->width;
	rbx_video.width = w;
	static uint16_t ovx[VIS_W];   // (the overlay's column for each pixel: x * 256 / w)
	static int ovw;
	if (s_map == MAP_MEGAPLAY && ovw != w) {
		for (int x = 0; x < w; x++)
			ovx[x] = (uint16_t)(x * 256 / w);
		ovw = w;
	}
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		memcpy(d, s_snap->fb + y * VIS_W, (size_t)w * sizeof(uint16_t));
		if (s_map == MAP_MEGAPLAY && s_snap->ov && s_snap->ovrow[y]) {   // screen_update_megplay: the overlay where its Y1 is set
			const uint16_t *o = s_snap->ov + y * 256;
			for (int x = 0; x < w; x++) {
				const uint16_t v = o[ovx[x]];
				if (v != OV_NONE)
					d[x] = v;
			}
		}
	}
}

static void draw_line(int line)
{
	uint16_t idx[320], clut[64];
	uint16_t *d = s_fbs[s_draw] + line * VIS_W;
	const int w = c2vdp_width();
	if (!line)
		t->width = w;
	c2vdp_render_line(line, idx);
	const uint16_t *cram = c2vdp_cram();
	const int full = (c2vdp_reg(0) & 0x04) != 0;   // (MEGADRIVE_REG0_SPECIAL_PAL off: only the colours' low bits)
	for (int i = 0; i < 64; i++) {
		const uint16_t c = cram[i];
		uint16_t v = (uint16_t)(((c & 0xe) >> 1) | ((c & 0xe0) >> 2) | ((c & 0xe00) >> 3));
		if (!full)
			v &= 0x49;
		clut[i] = v;
	}
	if (!(c2vdp_reg(12) & 0x08) && (c2vdp_reg(1) & 0x40)) {   // (no shadow / highlight, display on: no raw pixels)
		for (int x = 0; x < w; x++)
			d[x] = clut[idx[x] & 0x3f];
		return;
	}
	for (int x = 0; x < w; x++) {
		const uint16_t v = idx[x];
		if (v < C2VDP_IDX_RAW)
			d[x] = clut[v & 0x3f];
		else {
			const int c = v & 0x3f;
			switch (v & 0xc0) {
			case C2VDP_SHADOW: d[x] = (uint16_t)(512 + clut[c]); break;
			case C2VDP_HIGHLIGHT: d[x] = (uint16_t)(1024 + clut[c]); break;
			default: d[x] = clut[c]; break;
			}
		}
	}
}

static void vblank_capture(void)
{
	vdp_sync();
	rbx_video_wait_idle();
	s_snap->fb = s_fbs[s_draw];
	s_snap->ov = s_ovs[s_draw];
	s_snap->ovrow = s_ovrow[s_draw];
	s_draw ^= 1;
	s_snap->width = t->width ? t->width : 256;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void md_reset(void)
{
	vdp_sync();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->z80_is_reset = 1;
	t->z80_has_bus = 1;
	t->th[0] = t->th[1] = 1;
	for (int p = 0; p < 3; p++)
		t->io_data[p] = 0xff;
	t->rnd = 0x1234567;
	t->gamebank = 1;
	if (s_map == MAP_CONNY3)
		map_conny3();
	c2vdp_reset();
	sn76496_reset(&s_psg);
	rbx_ym_reset(0);
	z_setup();
	if (s_mcu)
		pic16c5x_reset(&s_pic);
	if (s_map == MAP_YBOX)
		oki_reset(&s_oki);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	rbx_m68k_int_hook = int_taken;
	m68k_spin_clear(&s_spin);
	m68k_pulse_reset();
	update_irq();
	if (MT_BIOS)
		mt_reset();
}

static void md_exit(void);

static uint8_t bitswap8(uint8_t v, int b7, int b6, int b5, int b4, int b3, int b2, int b1, int b0)
{
	return (uint8_t)(((v >> b7) & 1) << 7 | ((v >> b6) & 1) << 6 | ((v >> b5) & 1) << 5 | ((v >> b4) & 1) << 4 |
	                 ((v >> b3) & 1) << 3 | ((v >> b2) & 1) << 2 | ((v >> b1) & 1) << 1 | ((v >> b0) & 1));
}
static uint16_t bitswap16(uint16_t v, const int *b)
{
	uint16_t r = 0;
	for (int i = 0; i < 16; i++)
		r |= (uint16_t)(((v >> b[i]) & 1) << (15 - i));
	return r;
}

// the inits (MAME's byte loops on its little-endian host's 16 bit words: the same bytes as ours after m68k_bus_swap16)
static void init_scrambled(const char *init)
{
	uint8_t *rom = s_rom;
	const uint32_t n = s_rom_size;
#define LOOP(from, to) for (uint32_t x = (from); x < (to) && x < n; x += 2)
	if (!strcmp(init, "puckpkmn")) {   // (init_puckpkmn)
		for (uint32_t x = 0; x < n; x++)
			rom[x] = bitswap8(rom[x], 1, 4, 2, 0, 7, 5, 3, 6);
		return;
	}
	if (!strcmp(init, "mk3mdb")) {
		LOOP(0x000001, 0x100001) {
			if (x & 0x80000) rom[x] = bitswap8(rom[x] ^ 0xff, 0, 3, 2, 5, 4, 6, 7, 1);
			else rom[x] = bitswap8(rom[x] ^ 0xff, 4, 0, 7, 1, 3, 6, 2, 5);
		}
		LOOP(0x100001, 0x400000) {
			if (x & 0x80000) rom[x] = bitswap8(rom[x] ^ 0xff, 2, 7, 5, 4, 1, 0, 3, 6);
			else rom[x] = bitswap8(rom[x], 6, 1, 4, 2, 7, 0, 3, 5);
		}
		rom[0x01] = 0x01; rom[0x00] = 0x00; rom[0x03] = 0x00; rom[0x02] = 0x00;
		rom[0x05] = 0x00; rom[0x04] = 0x00; rom[0x07] = 0x02; rom[0x06] = 0x10;
	} else if (!strcmp(init, "srmdb")) {
		LOOP(0x00001, 0x40000) rom[x] = bitswap8(rom[x] ^ 0xff, 5, 1, 6, 2, 4, 3, 7, 0);
		LOOP(0x40001, 0x80000) rom[x] = bitswap8(rom[x], 2, 6, 1, 5, 0, 7, 3, 4);
		rom[0x01] = 0x01; rom[0x00] = 0x00; rom[0x03] = 0x00; rom[0x02] = 0x00;
		rom[0x06] = 0xd2; rom[0x07] = 0x00;
	} else if (!strcmp(init, "barekch")) {
		static const int b[16] = { 15, 9, 12, 8, 14, 13, 11, 10, 7, 6, 5, 4, 3, 2, 1, 0 };
		uint16_t *src = (uint16_t *)rom;
		for (uint32_t i = 0; i < 0x80000 / 2 && i * 2 < n; i++)
			src[i] = bitswap16((uint16_t)(src[i] ^ 0xff00), b);
	} else if (!strcmp(init, "barek2ch")) {
		static const int b[16] = { 8, 11, 10, 13, 12, 14, 15, 9, 7, 6, 5, 4, 3, 2, 1, 0 };
		uint16_t *src = (uint16_t *)rom;
		for (uint32_t i = 0; i < 0x200000 / 2 && i * 2 < n; i++)
			src[i] = bitswap16(src[i], b);
		src[0x06 / 2] = 0x0210;
	} else if (!strcmp(init, "barek3")) {
		LOOP(0x00001, 0x300000) rom[x] = bitswap8(rom[x], 6, 2, 4, 0, 7, 1, 3, 5);
	} else if (!strcmp(init, "bk3ssrmb")) {
		LOOP(0x00001, 0x80000) rom[x] = bitswap8(rom[x] ^ 0xff, 3, 1, 6, 4, 7, 0, 2, 5);
		LOOP(0x80001, 0x100000) rom[x] = bitswap8(rom[x], 3, 7, 0, 5, 1, 6, 2, 4);
		LOOP(0x100001, 0x300000) rom[x] = bitswap8(rom[x], 1, 7, 6, 4, 5, 2, 3, 0);
		LOOP(0x300001, 0x380000) rom[x] = bitswap8(rom[x] ^ 0xff, 3, 1, 6, 4, 7, 0, 2, 5);
	} else if (!strcmp(init, "srssf2mb")) {
		LOOP(0x00001, 0x100000) rom[x] = bitswap8(rom[x] ^ 0xff, 3, 1, 6, 4, 7, 0, 2, 5);
		LOOP(0x100001, 0x180000) rom[x] = bitswap8(rom[x] ^ 0xff, 2, 4, 0, 7, 1, 3, 5, 6);
		LOOP(0x180001, 0x200000) rom[x] = bitswap8(rom[x], 3, 7, 0, 5, 1, 6, 2, 4);
		LOOP(0x200001, 0x700000) rom[x] = bitswap8(rom[x], 1, 7, 6, 4, 5, 2, 3, 0);
	} else if (!strcmp(init, "biohzdmb")) {
		LOOP(0x00001, 0x80000) rom[x] = bitswap8(rom[x] ^ 0xff, 0, 3, 2, 5, 4, 6, 7, 1);
		LOOP(0x80001, 0x100000) rom[x] = bitswap8(rom[x], 6, 4, 0, 5, 1, 3, 2, 7);
		rom[0x04] = 0x00; rom[0x05] = 0x00; rom[0x06] = 0x04; rom[0x07] = 0x02;
	}
#undef LOOP
}

static int md_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[48];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	s_map = !strncmp(mach, "megatech", 8) ? MAP_MEGATECH : !strcmp(mach, "megaplay") ? MAP_MEGAPLAY : !strcmp(mach, "md_bootleg") ? MAP_BOOTLEG : !strcmp(mach, "md_boot_mcu") ? MAP_MCU : !strcmp(mach, "ssf2mdb") ? MAP_SSF2 :
	        !strcmp(mach, "conny") ? MAP_CONNY : !strcmp(mach, "conny3in1") ? MAP_CONNY3 :
	        !strcmp(init, "puckpkmn") ? MAP_YBOX : MAP_MD;
	s_frame_mhz = s_map == MAP_YBOX ? 60000 : FRAME_MHZ_MD;
	s_ybox = !strcmp(mach, "jingling") ? Y_JINGLING : !strcmp(mach, "puckpkmnb") ? Y_PUCKPKMNB : !strcmp(mach, "jzth") ? Y_JZTH :
	         !strcmp(mach, "songjang") ? (!strcmp(g->set, "shuifeng") ? Y_SHUIFENG : Y_SONGJANG) : Y_PUCKPKMN;
	s_6button = !strcmp(mach, "megadrvb_6b") || !strcmp(mach, "ssf2mdb");
	s_mcu = s_map == MAP_MCU;
	s_biohzd = !strcmp(init, "biohzdmb");
	s_extra = (!strcmp(init, "mk3mdb") || !strcmp(init, "srmdb") || !strcmp(init, "barekch") || !strcmp(init, "bk3ssrmb") ||
	           !strcmp(init, "srssf2mb") || s_biohzd || s_map == MAP_SSF2) ? X_DSW770
	        : !strcmp(init, "barek2ch") ? X_BAREK2CH : !strcmp(init, "barek3") ? X_BAREK3 : !strcmp(init, "sonic2mb") ? X_SONIC2MB : X_NONE;
	s_version = !strcmp(init, "mk3mdb") || !strcmp(init, "srmdb") || MT_BIOS ? 0xa0 : 0x20;   // (init_megadriv: export, else Japan)
	s_conny_addr = 0;
	s_conny_val = 0;
	if (!strncmp(init, "conny_bit", 9)) {
		const char *lt = strchr(init, '<');
		s_conny_addr = lt ? (uint32_t)strtoul(lt + 1, NULL, 16) : 0;
		s_conny_val = init[9] == '6' ? 0x40 : 0x80;
	}
	s_mt_sms = 0;
	free(mt);
	mt = NULL;
	free(mp);
	mp = NULL;
	if (s_map == MAP_MEGAPLAY) {   // (init_megaplay: the game's instructions copied to 0x300000, both bytes of a word)
		uint32_t bs = 0, us = 0;
		s_mt_bios = rbx_region("mtbios", &bs);
		const uint8_t *ins = rbx_region("user1", &us);
		s_rom = rbx_region("maincpu", &s_rom_size);
		mt = calloc(1, sizeof(*mt));
		mp = calloc(1, sizeof(*mp));
		s_ovs[0] = (uint16_t *)malloc(VIS_H * 256 * sizeof(uint16_t));
		s_ovs[1] = (uint16_t *)malloc(VIS_H * 256 * sizeof(uint16_t));
		if (!s_mt_bios || bs < 0x20000 || !ins || us < 0x8000 || !s_rom || s_rom_size < 0x310000 || !mt || !mp || !s_ovs[0] || !s_ovs[1]) {
			rbx_fail("%s: ROM regions missing", g->set);
			md_exit();
			return -1;
		}
		for (int i = 0; i < VIS_H * 256; i++)
			s_ovs[0][i] = s_ovs[1][i] = OV_NONE;
		for (uint32_t o = 0; o < 0x8000; o++)
			s_rom[0x300000 + o * 2] = s_rom[0x300001 + o * 2] = ins[o];
		s_mt_vdp1.vram = mt->vram1;
		s_mt_vdp1.md = 0;
		s_mt_vdp1.a5246 = 1;
		memset(s_bmap, 0, sizeof(s_bmap));
		for (int p = 0; p < 0x40; p++)
			s_bmap[p] = s_mt_bios + p * 256;
		for (int p = 0x40; p < 0x60; p++)
			s_bmap[p] = mt->ram + (p & 0x1f) * 256;
		for (int p = 0x68; p < 0x78; p++)
			s_bmap[p] = mt->ic3 + (p - 0x68) * 256;
		sn76496_init(&s_mp_psg, PSG_CLOCK, 0x8000, 0x01, 0x08, 1, 8, 64, 32, 1);   // (SEGAPSG in the 315-5246, 0.25)
		sn76496_set_sega(&s_mp_psg, 1);
	} else if (s_map == MAP_MEGATECH) {   // (switch_cart copies the cartridge over "maincpu": the cartridge used as it)
		uint32_t bs = 0, ps = 0;
		s_mt_bios = rbx_region("mtbios", &bs);
		const uint8_t *pin = rbx_region("sms_pin", &ps);
		s_rom = rbx_region("mt_slot1:cart", &s_rom_size);
		mt = calloc(1, sizeof(*mt));
		if (!s_mt_bios || bs < 0x8000 || !pin || !ps || !s_rom || !mt) {
			rbx_fail("%s: ROM regions missing", g->set);
			md_exit();
			return -1;
		}
		s_mt_sms = pin[0] != 0;
		s_mt_vdp1.vram = mt->vram1;
		s_mt_vdp1.md = 0;
		s_mt_vdp1.a5246 = 1;
		s_mt_svdp.vram = mt->svram;
		s_mt_svdp.md = 1;
		memset(s_bmap, 0, sizeof(s_bmap));
		for (int p = 0; p < 0x30; p++)
			s_bmap[p] = s_mt_bios + p * 256;
		for (int p = 0x40; p < 0x60; p++)
			s_bmap[p] = mt->ram + (p & 0x1f) * 256;
		for (int p = 0x70; p < 0x78; p++)
			s_bmap[p] = s_mt_bios + p * 256;
	} else
		s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom || s_rom_size < 0x80000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	init_scrambled(init);
	s_pic_rom = NULL;
	if (s_mcu) {
		s_pic_rom = rbx_region("mcu", &s_pic_size);
		if (!s_pic_rom) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		pic16c5x_init(&s_pic, PIC16C57, s_pic_rom, s_pic_size < 0x1000 ? s_pic_size : 0x1000, NULL);
		s_pic.read_port = pic_read;
		s_pic.write_port = pic_write;
		s_pic.spin_any = 1;   // (pic_read has no side effects)
	}
	static const C2VdpBus bus = { vdp_dma_read, psg_write };
	s_snap = calloc(1, sizeof(*s_snap));
	s_fbs[0] = (uint16_t *)calloc(VIS_H * VIS_W, sizeof(uint16_t));
	s_fbs[1] = (uint16_t *)calloc(VIS_H * VIS_W, sizeof(uint16_t));
	s_draw = 0;
	if (s_snap)
		s_snap->fb = s_fbs[1];
	if (!s_snap || !s_fbs[0] || !s_fbs[1] || c2vdp_init(&bus)) {
		rbx_fail("%s: out of memory", g->set);
		md_exit();
		return -1;
	}
	c2vdp_set_md(1);
	s_rq_head = s_rq_tail = 0;
	s_rpending = 0;
	rbx_aux2_set_job(render_job);
	rbx_aux2_set_spin(100);
	// (CPU2 on the Vita below the render thread, whose drawing here is a copy: on CPU1 the lines shared the core with
	// the YM2612 worker and the sound thread, and the emulation thread waited for both)
	rbx_aux2_set_alone(RBX_AUX2_BY_RENDER);
	build_pens();
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2612;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = 64;   // (0.50 to each side; mono = the two sides averaged)
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		md_exit();
		return -1;
	}
	const uint32_t rate = rbx_ym_rate(0);
	sn76496_init(&s_psg, PSG_CLOCK, 0x8000, 0x01, 0x08, 1, 8, 64, 32, 1);   // (SEGAPSG; 0.5 in the VDP x 0.5)
	sn76496_set_sega(&s_psg, 1);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, MT_BIOS ? SMS_PEN + 64 : BLACK + 1)) {
		rbx_fail("%s: out of memory", g->set);
		md_exit();
		return -1;
	}
	if (s_map == MAP_YBOX) {   // (OKI at 4 MHz / 4, pin 7 high, 0.25)
		uint32_t os = 0;
		const uint8_t *oki = rbx_region("oki", &os);
		if (!oki) {
			rbx_fail("%s: ROM regions missing", g->set);
			md_exit();
			return -1;
		}
		oki_init(&s_oki, 1000000, 1, oki, os, 64);
	}
	static const char *const names[P_NPORTS] = { "PAD1", "PAD2", "EXP", "DSW", "DSWA", "DSWB", "DSWC", "IN0", "COINS",
	                                             "P2", "P1", "UNK", "DSW1", "DSW2", "BIOS_DSW0", "BIOS_DSW1", "BIOS_IN0",
	                                             "BIOS_IN1", "TEST", "COIN", "DSW0" };
	for (int i = 0; i < P_NPORTS; i++) {
		s_port[i] = rbx_port_find(names[i]);
		s_cover[i] = 0;
		for (int k = 0; g->ports[k].tag; k++)
			if (!strcmp(g->ports[k].tag, names[i]))
				for (int f = g->ports[k].first; f < g->ports[k].first + g->ports[k].count; f++)
					s_cover[i] |= g->fields[f].mask;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	const uint32_t rom_end = (s_map == MAP_BOOTLEG || s_map == MAP_MCU) ? 0x1fffff : 0x3fffff;
	const uint32_t msz = s_rom_size < rom_end + 1 ? s_rom_size : rom_end + 1;
	if (s_extra == X_BAREK3 && msz > 0x381000) {   // (the ports installed over the ROM at 0x380070: that page by hand)
		m68k_bus_map(0, 0x37ffff, s_rom, 0x380000, 1, 0);
		m68k_bus_map(0x381000, msz - 1, s_rom + 0x381000, msz - 0x381000, 1, 0);
	} else
		m68k_bus_map(0, msz - 1, s_rom, msz, 1, 0);
	if (s_map == MAP_SSF2 && s_rom_size >= 0x600000)
		m68k_bus_map(0x400000, 0x5fffff, s_rom + 0x400000, 0x200000, 1, 0);
	if (s_map == MAP_BOOTLEG)
		m68k_bus_map(0x200000, 0x2023ff, t->bram, 0x2400, 1, 1);
	m68k_bus_map(0xe00000, 0xffffff, t->ram, sizeof(t->ram), 1, 1);
	m68k_bus.read8 = m_read8;
	m68k_bus.read16 = m_read16;
	m68k_bus.write8 = m_write8;
	m68k_bus.write16 = m_write16;
	s_zrom_lo = s_map == MAP_CONNY3 ? 0x100000 : 0;
	s_zrom_hi = (s_extra == X_BAREK3 && msz > 0x380000) ? 0x380000 : msz;
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x40; p++)
		s_zmap[p] = (s_map == MAP_MEGAPLAY && p >= 0x20) ? MP_IC36B + (p - 0x20) * 256 : t->zram + (p & 0x1f) * 256;
	md_reset();
	if (MT_BIOS) {   // (the cheats: "maincpu" the game's CPU, "mtbios" the BIOS's Z80)
		rbx_cheat_alias("mtbios", &s_bz80);
		if (s_mt_sms)
			rbx_cheat_prefer_cpu(&s_z80);
	}
	return 0;
}

static void md_exit(void)
{
	rbx_aux2_set_job(NULL);
	s_rpending = 0;
	s_rq_head = s_rq_tail = 0;
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_m68k_int_hook = NULL;
	rbx_ym_exit(0);
	c2vdp_exit();
	m68k_spin_free(&s_spin);
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_fbs[0]);
	free(s_fbs[1]);
	s_fbs[0] = s_fbs[1] = NULL;
	free(t);
	t = NULL;
	free(mt);
	mt = NULL;
	free(mp);
	mp = NULL;
	free(s_ovs[0]);
	free(s_ovs[1]);
	s_ovs[0] = s_ovs[1] = NULL;
	s_mt_sms = 0;
}

// an SMS game's frame: the two Z80s and the two VDPs' line events (MAME's 315-5124 line timer)
static void mt_run_to(int hpos)
{
	const unsigned long bc = (unsigned long)(hpos * 228 / MT_HPOS);
	b_run_to(s_mt_bbase + bc);
	if (!t->z80_is_reset) {
		mt->sirq = smsvdp_int(&s_mt_svdp);
		z80_run(&s_z80, s_mt_gbase + bc, &mt->sirq, 0);
	}
}
static void mt_draw_sms(int vpos)
{
	uint8_t col[256], y1[256];
	const int shown = smsvdp_draw(&s_mt_svdp, col, y1);
	const int y = vpos - MT_VPOS0;
	if (y < 0 || y >= VIS_H)
		return;
	uint16_t *d = s_fbs[s_draw] + y * VIS_W;
	if (!y)
		t->width = 256;
	if (!shown) {   // (the borders: the backdrop colour)
		const uint8_t b = (uint8_t)(s_mt_svdp.cram[(0x10 + (s_mt_svdp.reg[7] & 0x0f)) & 0x1f] & 0x3f);
		for (int x = 0; x < 256; x++)
			d[x] = (uint16_t)(SMS_PEN + b);
		return;
	}
	for (int x = 0; x < 256; x++)
		d[x] = (uint16_t)(SMS_PEN + col[x]);
}
static void mt_frame_sms(void)
{
	static int32_t psg[256];
	for (int vpos = 0; vpos < LINES; vpos++) {
		mt_run_to(2);
		smsvdp_line_start(&s_mt_svdp, vpos);
		smsvdp_line_start(&s_mt_vdp1, vpos);
		mt_run_to(SMSVDP_VINT_HPOS);
		smsvdp_vint(&s_mt_vdp1);
		mt_run_to(26);
		smsvdp_hint(&s_mt_vdp1);
		smsvdp_vint(&s_mt_svdp);
		mt_run_to(27);
		smsvdp_hint(&s_mt_svdp);
		mt_run_to(SMSVDP_DRAW_HPOS);
		mt_draw_sms(vpos);
		if (vpos == MT_VPOS0 + VIS_H)
			vblank_capture();
		mt_run_to(MT_HPOS);
		smsvdp_line_end(&s_mt_svdp);
		smsvdp_line_end(&s_mt_vdp1);
		s_mt_gbase += 228;
		s_mt_bbase += 228;
		const uint32_t yc = (uint32_t)rbx_line_cycles(&t->ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		const int n = rbx_ym_advance(0, yc, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		const uint32_t pc = (uint32_t)rbx_line_cycles(&t->psg_frac, PSG_CLOCK, FRAME_MHZ, LINES);
		const int m = sn76496_render(&s_psg, pc, psg, 256);
		for (int i = 0; i < n; i++)
			s_mix[s_mix_n + i] += m > 0 ? psg[(i * m) / n] : 0;
		if (m > 0)
			memset(psg, 0, sizeof(int32_t) * (size_t)m);
		s_mix_n += n;
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	t->frame++;
}

// the BIOS VDP's line (MD line + 27 in its frame) into the overlay: its colour where Y1 is set (MAME's
// m_y1_bitmap: the borders show the backdrop when the backdrop colour is not 0)
static void mp_draw_overlay(int line)
{
	uint8_t col[256], y1[256];
	uint16_t *d = s_ovs[s_draw] + line * 256;
	if (!smsvdp_draw(&s_mt_vdp1, col, y1)) {
		const smsvdp_t *v = &s_mt_vdp1;
		const uint16_t b = (v->reg[7] & 0x0f) ? (uint16_t)(SMS_PEN + (v->cram[(0x10 + (v->reg[7] & 0x0f)) & 0x1f] & 0x3f)) : OV_NONE;
		for (int x = 0; x < 256; x++)
			d[x] = b;
		s_ovrow[s_draw][line] = b != OV_NONE;
		return;
	}
	uint8_t any = 0;
	for (int x = 0; x < 256; x++) {
		d[x] = y1[x] ? (uint16_t)(SMS_PEN + col[x]) : OV_NONE;
		any |= y1[x];
	}
	s_ovrow[s_draw][line] = any;
}

static void md_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (s_map == MAP_CONNY || s_map == MAP_CONNY3) {   // COINS bit 0: PORT_IMPULSE(1), an NMI on each change (1 ms)
		const uint8_t now = (uint8_t)(rbx_port_read(s_port[P_COINS]) & 1);
		const uint8_t imp = (uint8_t)(now && !t->coin_prev);
		t->coin_prev = now;
		if (imp != t->coin_imp) {
			t->coin_imp = imp;
			t->nmi_lines = 16;
		}
	}
	if (s_map == MAP_MEGATECH && s_mt_sms) {
		mt_frame_sms();
		return;
	}
	static int32_t psg[256];
	for (int line = 0; line < LINES; line++) {
		if (line == 0 || line >= VIS_H)   // (line 0 clears the collision flag and may change the visible height)
			vdp_sync();
		if (MT_BIOS)
			smsvdp_line_start(&s_mt_vdp1, (line + MT_VPOS0) % LINES);
		c2vdp_line_start(line);
		t->z80_irq = c2vdp_z80_irq();
		for (int n = 0; n < 2; n++)
			if (t->th_idle[n] > 0 && --t->th_idle[n] == 0)
				t->phase[n] = 0;
		update_irq();
		if (line < VIS_H) {
			s_rq[s_rq_head & 255] = line;
			__atomic_store_n(&s_rq_head, s_rq_head + 1, __ATOMIC_RELEASE);
			s_rpending = 1;
			rbx_aux2_kick();
		}
		if (line == VIS_H)
			vblank_capture();
		s_line_cycles = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		const int zc = rbx_line_cycles(&t->z80_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		const uint32_t yc = (uint32_t)rbx_line_cycles(&t->ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		int n = 0;
		s_slice_base = 0;
		for (int k = 0; k < SLICES; k++) {   // (the CPUs and the YM in steps: the Z80's bus requests, the DAC's samples)
			const int zk = zc * (k + 1) / SLICES - zc * k / SLICES;
			const int ck = s_line_cycles * (k + 1) / SLICES - s_line_cycles * k / SLICES;
			const unsigned long z0 = s_z80.cyc;
			if (s_map != MAP_MEGAPLAY && !t->z80_is_reset && t->z80_has_bus)
				z80_run(&s_z80, s_z80.cyc + (unsigned long)zk, &t->z80_irq, 0);
			if (MT_BIOS) {
				b_run_to(s_mt_bbase + (unsigned long)(228 * (k + 1) / SLICES));
				if (k == 0) {
					smsvdp_vint(&s_mt_vdp1);
					smsvdp_hint(&s_mt_vdp1);
					if (s_map == MAP_MEGAPLAY && line < VIS_H)
						mp_draw_overlay(line);
				}
			}
			if (s_map == MAP_MEGAPLAY) {   // (the 68000 first; the Z80 brought up to it when it gets its bus back)
				const int base = s_slice_base;
				for (int done = 0; done < ck;) {
					s_mp_resync = 0;
					const int r = m68k_spin_execute(&s_spin, ck - done, 0);
					done += r > 0 ? r : ck - done;
					s_slice_base = base + done;
					if (s_mp_resync && !t->z80_is_reset)
						z80_run(&s_z80, z0 + (unsigned long)((long)zk * done / ck), &t->z80_irq, 0);
				}
				s_slice_base = base;
				if (!t->z80_is_reset && t->z80_has_bus)
					z80_run(&s_z80, z0 + (unsigned long)zk, &t->z80_irq, 0);
			} else if (s_map != MAP_MEGATECH || mt->run68k)
				m68k_spin_execute(&s_spin, ck, 0);
			s_slice_base += ck;
			const uint32_t yk = yc * (uint32_t)(k + 1) / SLICES - yc * (uint32_t)k / SLICES;
			n += rbx_ym_advance(0, yk, s_mix + s_mix_n + n, s_mix_cap - s_mix_n - n);
		}
		if (MT_BIOS) {
			smsvdp_line_end(&s_mt_vdp1);
			s_mt_bbase += 228;
		}
		if (s_mcu)
			pic16c5x_execute(&s_pic, rbx_line_cycles(&t->pic_frac, PIC_CLOCK, FRAME_MHZ, LINES));
		conny_nmi_tick();
		const uint32_t pc = (uint32_t)rbx_line_cycles(&t->psg_frac, PSG_CLOCK, FRAME_MHZ, LINES);
		int m = sn76496_render(&s_psg, pc, psg, 256);   // (psg[] kept zero between lines: cleared after use)
		if (s_map == MAP_MEGAPLAY) {   // (the BIOS VDP's PSG, the same clock: added into the same samples)
			const int m2 = sn76496_render(&s_mp_psg, pc, psg, 256);
			if (m2 > m)
				m = m2;
		}
		for (int i = 0; i < n; i++)
			s_mix[s_mix_n + i] += m > 0 ? psg[(i * m) / n] : 0;
		if (s_map == MAP_YBOX) {
			const uint32_t yr = rbx_ym_rate(0);
			for (int i = 0; i < n; i++) {
				t->oki_frac += s_oki.rate;
				while (t->oki_frac >= yr) {
					t->oki_frac -= yr;
					t->oki_last = oki_sample(&s_oki);
				}
				s_mix[s_mix_n + i] += t->oki_last;
			}
		}
		if (m > 0)
			memset(psg, 0, sizeof(int32_t) * (size_t)m);
		s_mix_n += n;
	}
	vdp_sync();
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	t->frame++;
}

static int md_state(void *ctx, int load)
{
	vdp_sync();
	int rc = rbx_state_io(ctx, "md", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	rc |= rbx_state_io(ctx, "md_m68k", cpu, csize);
	if (!rc && load)
		m68k_set_context(cpu);
	free(cpu);
	z80 c = s_z80;
	rc |= rbx_state_io(ctx, "md_z80", &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = z_read;
		c.write_byte = z_write;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = s_zmap;
		c.op_rom = NULL;
		s_z80 = c;
	}
	rc |= c2vdp_state(ctx, load);
	rc |= rbx_state_io(ctx, "md_psg", &s_psg, (uint32_t)sn76496_state_size());
	if (s_mcu)
		rc |= rbx_state_io(ctx, "md_pic", &s_pic, (uint32_t)pic16c5x_state_size());
	if (s_map == MAP_YBOX)
		rc |= rbx_state_io(ctx, "md_oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	rc |= rbx_ym_state(0, ctx, load);
	if (s_map == MAP_MEGAPLAY) {
		rc |= rbx_state_io(ctx, "mp_ram", mp, (uint32_t)sizeof(*mp));
		rc |= rbx_state_io(ctx, "mp_psg", &s_mp_psg, (uint32_t)sn76496_state_size());
	}
	if (MT_BIOS) {
		if (!load)
			mt->svdp_latch = s_mt_svdp.md_latch;
		rc |= rbx_state_io(ctx, "mt", mt, (uint32_t)offsetof(__typeof__(*mt), state_end));
		z80 b = s_bz80;
		rc |= rbx_state_io(ctx, "mt_z80", &b, sizeof(b));
		rc |= rbx_state_io(ctx, "mt_vdp1", (uint8_t *)&s_mt_vdp1 + SMSVDP_STATE_OFFSET, (uint32_t)SMSVDP_STATE_SIZE);
		rc |= rbx_state_io(ctx, "mt_svdp", (uint8_t *)&s_mt_svdp + SMSVDP_STATE_OFFSET, (uint32_t)SMSVDP_STATE_SIZE);
		uint64_t bases[2] = { s_mt_gbase, s_mt_bbase };
		rc |= rbx_state_io(ctx, "mt_base", bases, sizeof(bases));
		if (!rc && load) {
			s_bz80 = b;
			b_hooks(&s_bz80);
			s_mt_svdp.md_latch = mt->svdp_latch;
			s_mt_gbase = (unsigned long)bases[0];
			s_mt_bbase = (unsigned long)bases[1];
			if (s_mt_sms)
				mt_sync_pages();
		}
	}
	if (!rc && load) {
		if (s_map == MAP_CONNY3)
			map_conny3();
		rbx_m68k_int_hook = int_taken;
		update_irq();
	}
	return rc ? -1 : 0;
}

static int md_save(void *ctx) { return md_state(ctx, 0); }
static int md_load(void *ctx) { return md_state(ctx, 1); }
static int md_supported(const char *machine)
{
	// (not sonic3mb, barek3mba, twinktmb: their PIC undumped; bk3ssrmb, srssf2mb: MAME's not working)
	static const char *const bad[] = { "md_bootleg:sonic3mb", "megadrvb:barek3a", "md_bootleg:twinktmb", "megadrvb_6b:bk3ssrmb",
	                                  "megadrvb_6b:srssf2mb" };
	for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); i++)
		if (!strcmp(machine, bad[i]))
			return 0;
	static const char *const ok[] = { "megadrvb", "md_bootleg", "md_boot_mcu", "megadrvb_6b", "ssf2mdb", "conny", "conny3in1",
	                                  "puckpkmn", "jingling", "puckpkmnb", "jzth", "songjang", "megatech_fixedslot", "megaplay" };
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_mdboot = { "Sega Mega Drive Bootleg", md_init, md_exit, md_reset, md_frame, md_save, md_load,
                                    md_supported, md_render, NULL };
