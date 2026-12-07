/*  Video System F-1 Grand Prix and F-1 Grand Prix Part II. Ported from MAME 0.289 src/mame/vsystem/f1gp.cpp,
    vsystem_spr.cpp, vsystem_spr2.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria, David Haywood) and
    src/devices/video/k053936.cpp (BSD-3-Clause, copyright-holders: David Haywood) with tilemap_t::draw_roz.
    Two 68000s at 10 MHz (the sub CPU with the link's ACIA 6850, nothing connected: its status "transmit empty", no IRQ),
    a shared RAM; a K053936 ROZ layer of 64x64 16x16 tiles (wrapped; F-1 GP: the tiles from the 68000's RAM, Part II:
    from ROM with a bank), an 8x8 8-bit layer (pen 255 transparent) and the sprites (F-1 GP: two VS8904/VS8905 chips,
    vsystem_spr2 pritype 2; Part II: a VS9108, vsystem_spr); a palette of 2048 xRGB 555. A Z80 at 5 MHz with a YM2610.
    The bootleg f1gpbl is left out.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k_multi.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decoband.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 10000000
#define Z80_CLOCK 5000000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_W 320
#define PAL_N 2049               // (2048 and black_pen)
#define BLACK 2048
#define BANDS 8
#define MAX_OPS 40000
#define ROZ_TILES 2048           // (F-1 GP: 0x40000 bytes of RAM, 128 a tile)
#define ACIA_TXC 1250000         // (the ACIA's clock: 20 MHz / 16)

static int s_p2;                 // F-1 Grand Prix Part II
static int s_vy0, s_vy1, s_vis_h, s_kxoff, s_kyoff;
static uint8_t *s_rom, *s_srom, *s_zrom, *s_user1, *s_user2, *s_chars;
static uint32_t s_rom_size, s_srom_size, s_zrom_size, s_user1_size, s_user2_size, s_chars_count;
static vsg_t s_roz, s_spr[2];
static int s_ports[5];   // INPUTS WHEEL DSW1 DSW2 DSW3
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;
static uint8_t s_roz_dirty[ROZ_TILES];
static int s_roz_ndirty;

// ---- the state (saved) ----
static struct f1gp_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x2000];          // 0xff8000-0xffbfff (the main CPU's)
	uint16_t sram[0x2000];         // 0xff8000-0xffbfff (the sub CPU's)
	uint16_t shared[0x800];        // 0xffc000-0xffcfff
	uint16_t rozgfx[0x20000];      // 0xc00000-0xc3ffff (F-1 GP)
	uint16_t rozvram[0x1000];      // 0xd00000-0xd01fff
	uint16_t cg[2][0x4000];        // sprite CG RAMs (F-1 GP: 0xe00000 / 0xe04000, 0x2000 words each; Part II: 0xa00000)
	uint16_t sprv[2][0x1000];      // sprite RAMs (F-1 GP: 0xf00000 / 0xf10000, 0x200 words; Part II: 0xe00000, 0x800)
	uint16_t fgram[0x800];         // 0xffd000-0xffdfff
	uint16_t pal[0x800];           // 0xffe000-0xffefff
	uint16_t kctrl[16];
	uint16_t scroll[2];
	uint8_t gfxctrl, roz_bank;
	uint8_t latch, pending, zbank;
	uint8_t zram[0x800];
	struct {                       // the ACIA 6850 (transmitter only: nothing connected to the link)
		uint8_t status, tdr, divide, bits, parity, stopbits, tie, rie, tx_state, tx_bits, irq;
		uint16_t tx_counter;
	} acia;
	uint64_t cpu_frac[2], z80_frac, z80_target, ym_frac, acia_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t rozvram[0x1000], fgram[0x800], kctrl[16];
	uint16_t scroll[2];
	uint8_t gfxctrl, roz_bank;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[2048];
static int s_pal_valid;
static uint8_t *s_pri;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- the sound latch (separate acknowledge; its flag on the Z80's NMI) ----
static void z80_catchup(void)
{
	const uint64_t now = b.z80_target + (uint64_t)rbx_muldiv((uint32_t)m68k_cycles_run(), Z80_CLOCK / 1000, CPU_CLOCK / 1000);
	if ((long)(s_z80.cyc - (unsigned long)now) < 0)
		z80_run(&s_z80, (unsigned long)now, &s_zirq, 0);
}
static void latch_w(uint8_t v)
{
	z80_catchup();
	b.latch = v;
	if (!b.pending)
		z80_gen_nmi(&s_z80);
	b.pending = 1;
}

// ---- the 68000s ----
static uint16_t port(int i) { return s_ports[i] >= 0 ? (uint16_t)rbx_port_read(s_ports[i]) : 0xffff; }
static inline void combine(uint16_t *p, uint16_t d, uint16_t m) { *p = (uint16_t)((*p & ~m) | (d & m)); }

// ---- the ACIA 6850 (src/devices/machine/6850acia.cpp, BSD-3-Clause, copyright-holders: smf): CTS and DCD low, the
// receiver's line idle (no data ever), the transmitter clocked at ACIA_TXC; its IRQ on the sub CPU's level 3 ----
#define SR_RDRF 0x01
#define SR_TDRE 0x02
#define SR_IRQ 0x80
static void acia_update_irq(void)
{
	const int irq = b.acia.tie && b.acia.divide && (b.acia.status & SR_TDRE);   // (the receiver: no RDRF)
	if (irq != b.acia.irq) {
		b.acia.irq = (uint8_t)irq;
		if (irq)
			b.acia.status |= SR_IRQ;
		else
			b.acia.status &= (uint8_t)~SR_IRQ;
		m68k_multi_set_line(1, 3, irq);
	}
}
static void acia_control_w(uint8_t d)
{
	static const uint8_t divide[4] = { 1, 16, 64, 0 };
	static const uint8_t word[8][3] = { { 7, 1, 2 }, { 7, 2, 2 }, { 7, 1, 1 }, { 7, 2, 1 },
	                                    { 8, 0, 2 }, { 8, 0, 1 }, { 8, 1, 1 }, { 8, 2, 1 } };   // (bits, parity, stop)
	b.acia.divide = divide[d & 3];
	b.acia.bits = word[(d >> 2) & 7][0];
	b.acia.parity = word[(d >> 2) & 7][1];
	b.acia.stopbits = word[(d >> 2) & 7][2];
	b.acia.tie = ((d >> 5) & 3) == 1;
	b.acia.rie = (d >> 7) & 1;
	if (!b.acia.divide) {   // (master reset)
		b.acia.tx_state = 0;
		b.acia.status |= SR_TDRE;
		b.acia.status &= SR_TDRE;   // (CTS low: kept clear)
	}
	acia_update_irq();
}
static void acia_data_w(uint8_t d)
{
	if (b.acia.divide) {
		b.acia.tdr = d;
		b.acia.status &= (uint8_t)~SR_TDRE;
	}
	acia_update_irq();
}
static uint8_t acia_status_r(void)
{
	uint8_t st = b.acia.status;
	if (!b.acia.divide)
		st &= (uint8_t)~SR_TDRE;
	return st;
}
static void acia_clock(int n)   // (write_txc's falling edges)
{
	if (!b.acia.divide)
		return;
	for (; n > 0; n--) {
		if (b.acia.tx_state == 0 && (b.acia.status & SR_TDRE)) {   // (idle: nothing changes)
			b.acia.tx_counter = 0;
			break;
		}
		b.acia.tx_counter++;
		switch (b.acia.tx_state) {
		case 0:   // START
			b.acia.tx_counter = 0;
			b.acia.tx_state = 1;
			b.acia.tx_bits = 0;
			b.acia.status |= SR_TDRE;
			acia_update_irq();
			break;
		case 1:   // DATA
			if (b.acia.tx_counter == b.acia.divide) {
				b.acia.tx_counter = 0;
				if (b.acia.tx_bits < b.acia.bits || (b.acia.tx_bits == b.acia.bits && b.acia.parity))
					b.acia.tx_bits++;
				else {
					b.acia.tx_state = 2;
					b.acia.tx_bits = 0;
				}
			}
			break;
		case 2:   // STOP
			if (b.acia.tx_counter == b.acia.divide) {
				b.acia.tx_counter = 0;
				if (++b.acia.tx_bits == b.acia.stopbits)
					b.acia.tx_state = 0;
			}
			break;
		}
	}
}

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (m68k_multi_current() == 1) {
		if (a == 0xfff030)
			return acia_status_r();
		if (a == 0xfff032) {   // (data_r: nothing received)
			b.acia.status &= (uint8_t)~(SR_RDRF | 0x20);
			return 0;
		}
		return 0;
	}
	switch (a) {
	case 0xfff000: return port(0);
	case 0xfff002: return port(1) & 0x00ff;   // (the bits no field defines read 0, as MAME's)
	case 0xfff004: return port(2);
	case 0xfff006: return port(3);
	case 0xfff008:   // soundlatch_pending_r (retry_access: the Z80 brought up to date)
		z80_catchup();
		return b.pending ? 0xff : 0;
	}
	if (!s_p2 && a == 0xfff050)
		return port(4) & 0x001f;
	if (s_p2 && a == 0xfff00a)
		return port(4) & 0x001f;
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static void main_w(uint32_t a, uint16_t d, uint16_t m)
{
	a &= 0xfffffe;
	if (m68k_multi_current() == 1) {
		if (a == 0xfff030 && (m & 0x00ff))
			acia_control_w((uint8_t)d);
		else if (a == 0xfff032 && (m & 0x00ff))
			acia_data_w((uint8_t)d);
		return;
	}
	if (!s_p2 && a >= 0xc00000 && a < 0xc40000) {   // rozgfxram_w
		const uint32_t o = (a - 0xc00000) >> 1;
		combine(&b.rozgfx[o], d, m);
		const uint32_t t = o / 64;
		if (!s_roz_dirty[t]) {
			s_roz_dirty[t] = 1;
			s_roz_ndirty++;
		}
		return;
	}
	if (a == 0xfff000) {
		if (m & 0x00ff)
			b.gfxctrl = (uint8_t)(d & 0xdf);   // gfxctrl_w (bit 5: the flip, unused)
		if (s_p2 && (m & 0xff00))
			b.roz_bank = (uint8_t)(d >> 8);   // rozbank_w
	} else if (a == 0xfff008) {
		if (m & 0x00ff)
			latch_w((uint8_t)d);
	} else if (!s_p2 && (a == 0xfff002 || a == 0xfff004))
		combine(&b.scroll[(a - 0xfff002) >> 1], d, m);
	else if (s_p2 && (a == 0xfff044 || a == 0xfff046))
		combine(&b.scroll[(a - 0xfff044) >> 1], d, m);
	else if (!s_p2 && a >= 0xfff040 && a < 0xfff060)
		combine(&b.kctrl[(a & 0x1f) >> 1], d, m);
	else if (s_p2 && a >= 0xfff020 && a < 0xfff040)
		combine(&b.kctrl[(a & 0x1f) >> 1], d, m);
}
static void main_w16(uint32_t a, uint16_t v) { main_w(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		main_w(a, v, 0x00ff);
	else
		main_w(a, (uint16_t)(v << 8), 0xff00);
}

static void map_cpus(void)
{
	for (int c = 0; c < 2; c++) {
		m68k_bus_reset_map();
		if (!c) {
			const uint32_t n = s_rom_size < 0x40000 ? s_rom_size : 0x40000;
			m68k_bus_map(0x000000, n - 1, s_rom, n, 1, 0);
			if (s_user1 && s_user1_size >= 0x200000)
				m68k_bus_map(0x100000, 0x2fffff, s_user1, 0x200000, 1, 0);
			if (!s_p2) {
				if (s_user2 && s_user2_size >= 0x200000)
					m68k_bus_map(0xa00000, 0xbfffff, s_user2, 0x200000, 1, 0);
				m68k_bus_map(0xc00000, 0xc3ffff, b.rozgfx, 0x40000, 1, 0);
				m68k_bus_map(0xd00000, 0xd07fff, b.rozvram, 0x2000, 1, 1);   // (mirror 0x6000)
				m68k_bus_map(0xe00000, 0xe03fff, b.cg[0], 0x4000, 1, 1);
				m68k_bus_map(0xe04000, 0xe07fff, b.cg[1], 0x4000, 1, 1);
				m68k_bus_map(0xf00000, 0xf003ff, b.sprv[0], 0x400, 1, 1);
				m68k_bus_map(0xf10000, 0xf103ff, b.sprv[1], 0x400, 1, 1);
			} else {
				m68k_bus_map(0xa00000, 0xa07fff, b.cg[0], 0x8000, 1, 1);
				m68k_bus_map(0xd00000, 0xd01fff, b.rozvram, 0x2000, 1, 1);
				m68k_bus_map(0xe00000, 0xe00fff, b.sprv[0], 0x1000, 1, 1);
			}
			m68k_bus_map(0xff8000, 0xffbfff, b.ram, 0x4000, 1, 1);
			m68k_bus_map(0xffd000, 0xffdfff, b.fgram, 0x1000, 1, 1);
			m68k_bus_map(0xffe000, 0xffefff, b.pal, 0x1000, 1, 1);
		} else {
			const uint32_t n = s_srom_size < 0x20000 ? s_srom_size : 0x20000;
			m68k_bus_map(0x000000, n - 1, s_srom, n, 1, 0);
			m68k_bus_map(0xff8000, 0xffbfff, b.sram, 0x4000, 1, 1);
		}
		m68k_bus_map(0xffc000, 0xffcfff, b.shared, 0x1000, 1, 1);
		m68k_bus.read8 = main_r8;
		m68k_bus.read16 = main_r16;
		m68k_bus.write8 = main_w8;
		m68k_bus.write16 = main_w16;
		m68k_multi_capture(c);
	}
	m68k_multi_finish();
}

// ---- the Z80 ----
static void z_bank(void)
{
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = 0x8000 + (uint32_t)b.zbank * 0x8000 + (uint32_t)(p - 0x80) * 256;
		s_zmap[p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a >= 0x7800 && a < 0x8000)
		return b.zram[a - 0x7800];
	return 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x7800 && a < 0x8000)
		b.zram[a - 0x7800] = v;
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p == 0x14) return b.latch;
	if (p >= 0x18 && p <= 0x1b) return rbx_ym_read(0, p & 3);
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00 || p == 0x0c) { b.zbank = v & 1; z_bank(); }
	else if (p == 0x14) b.pending = 0;
	else if (p >= 0x18 && p <= 0x1b) rbx_ym_write(0, p & 3, v);
}
static void ym_irq(int state) { s_zirq = state; }
static void z_start(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x78 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	z_bank();
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_zmap;
}

// ---- the video ----
static uint32_t tile_cb0(uint32_t code) { return b.cg[0][code & (s_p2 ? 0x3fff : 0x1fff)]; }
static uint32_t tile_cb1(uint32_t code) { return b.cg[1][code & 0x1fff]; }

static void roz_decode(uint32_t t)   // (gfx_16x16x4_packed_msb from the RAM's words)
{
	uint8_t *d = s_roz.pix + t * 256;
	const uint16_t *s = b.rozgfx + t * 64;
	for (int i = 0; i < 64; i++) {
		const uint16_t w = s[i];
		d[i * 4 + 0] = (uint8_t)(w >> 12);
		d[i * 4 + 1] = (uint8_t)((w >> 8) & 15);
		d[i * 4 + 2] = (uint8_t)((w >> 4) & 15);
		d[i * 4 + 3] = (uint8_t)(w & 15);
	}
}
static void roz_decode_all(void)
{
	for (uint32_t t = 0; t < ROZ_TILES; t++)
		roz_decode(t);
	memset(s_roz_dirty, 0, sizeof(s_roz_dirty));
	s_roz_ndirty = 0;
}

static void vblank(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 2048; i++) {
		const uint16_t v = b.pal[i];
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;
		s_snap->pens[i] = (uint32_t)(pal5((v >> 10) & 31) << 16 | pal5((v >> 5) & 31) << 8 | pal5(v & 31));
	}
	s_pal_valid = 1;
	if (!s_p2 && s_roz_ndirty) {
		for (uint32_t t = 0; t < ROZ_TILES; t++)
			if (s_roz_dirty[t]) {
				roz_decode(t);
				s_roz_dirty[t] = 0;
			}
		s_roz_ndirty = 0;
	}
	memcpy(s_snap->rozvram, b.rozvram, sizeof(b.rozvram));
	memcpy(s_snap->fgram, b.fgram, sizeof(b.fgram));
	memcpy(s_snap->kctrl, b.kctrl, sizeof(b.kctrl));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	s_snap->gfxctrl = b.gfxctrl;
	s_snap->roz_bank = b.roz_bank;
	vsg_oplist *o = &s_snap->ol;
	o->n = 0;
	if (!s_p2) {
		const int p0 = b.gfxctrl == 0x00 ? 0x02 : 0x00;
		vsg_spr2(o, 0, b.sprv[0], 0, p0, 0, 2, 0, 0, tile_cb0);
		vsg_spr2(o, 1, b.sprv[1], 0, 0x02, 0, 2, 0, 0, tile_cb1);
	} else
		vsg_spr1(o, 0, b.sprv[0], 0x1000, 0, 0, 0x3f, 0, tile_cb0);
	rbx_video_frame_done();
}

// the K053936 (zoom_draw: glfgreat_hack 1, wrap; its line RAM not mapped: zero) over the 1024x1024 ROZ tilemap
static inline void roz_put(uint16_t *d, uint8_t *p, uint32_t px, uint32_t py, int opaque)
{
	const uint16_t e = s_snap->rozvram[((py >> 4) & 63) * 64 + ((px >> 4) & 63)];
	uint32_t code = (uint32_t)(e & 0x7ff);
	if (s_p2)
		code += (uint32_t)s_snap->roz_bank << 11;
	code %= s_roz.count;
	const uint8_t v = s_roz.pix[code * 256 + (py & 15) * 16 + (px & 15)];
	if (!opaque && v == 15)
		return;
	*d = (uint16_t)(s_roz.colorbase + ((e >> 12) & 15) * 16 + v);
	(void)p;   // (priority 0: nothing ORed in)
}
static void roz_span(uint16_t *d, uint8_t *p, int x0, int x1, int y, uint32_t sx, uint32_t sy, uint32_t ixx, uint32_t ixy,
                     uint32_t iyx, uint32_t iyy, int opaque)
{
	uint32_t cx = sx + (uint32_t)x0 * ixx + (uint32_t)y * iyx;
	uint32_t cy = sy + (uint32_t)x0 * ixy + (uint32_t)y * iyy;
	for (int x = x0; x <= x1; x++, cx += ixx, cy += ixy)
		roz_put(d + x, p + x, (cx >> 16) & 1023, (cy >> 16) & 1023, opaque);
}
static void roz_line(int y, uint16_t *d, uint8_t *p, int opaque)
{
	const uint16_t *c = s_snap->kctrl;
	if (c[0x07] & 0x0040) {
		int x0 = 0, x1 = VIS_W - 1, ymin = s_vy0, ymax = s_vy1;
		if ((c[0x07] & 0x0002) && c[0x09]) {   // (glfgreat_hack)
			x0 = c[0x08] + s_kxoff + 2;
			x1 = c[0x09] + s_kxoff + 2 - 1;
			if (x0 < 0) x0 = 0;
			if (x1 > VIS_W - 1) x1 = VIS_W - 1;
			ymin = c[0x0a] + s_kyoff - 2;
			ymax = c[0x0b] + s_kyoff - 2 - 1;
		}
		if (x0 > x1 || y < ymin || y > ymax)
			return;
		const uint32_t startx = (uint32_t)(256 * (int16_t)c[0x00]);
		const uint32_t starty = (uint32_t)(256 * (int16_t)c[0x01]);
		roz_span(d, p, x0, x1, 0, startx << 5, starty << 5, 0, 0, 0, 0, opaque);
	} else {   // the "simple" mode
		uint32_t startx = (uint32_t)(256 * (int16_t)c[0x00]);
		uint32_t starty = (uint32_t)(256 * (int16_t)c[0x01]);
		int incyx = (int16_t)c[0x02], incyy = (int16_t)c[0x03];
		int incxx = (int16_t)c[0x04], incxy = (int16_t)c[0x05];
		if (c[0x06] & 0x4000) {
			incyx *= 256;
			incyy *= 256;
		}
		if (c[0x06] & 0x0040) {
			incxx *= 256;
			incxy *= 256;
		}
		startx -= (uint32_t)(s_kyoff * incyx);
		starty -= (uint32_t)(s_kyoff * incyy);
		startx -= (uint32_t)(s_kxoff * incxx);
		starty -= (uint32_t)(s_kxoff * incxy);
		roz_span(d, p, 0, VIS_W - 1, y, startx << 5, starty << 5, (uint32_t)incxx << 5, (uint32_t)incxy << 5,
		         (uint32_t)incyx << 5, (uint32_t)incyy << 5, opaque);
	}
}
// the 8x8x8 layer (64x32, code & 0x7fff, bit 15 flip y, pen 255 transparent)
static void fg_line(int y, uint16_t *d, uint8_t *p, int opaque, uint8_t prio)
{
	const int dx = s_p2 ? -80 : 0, dy = s_p2 ? -26 : 0;
	const int my = (y - dy + s_snap->scroll[1]) & 255;
	const uint16_t *row = s_snap->fgram + (my >> 3) * 64;
	int mx = (0 - dx + s_snap->scroll[0]) & 511;
	for (int x = 0; x < VIS_W; x++, mx = (mx + 1) & 511) {
		const uint16_t e = row[mx >> 3];
		const uint32_t code = (uint32_t)(e & 0x7fff) % s_chars_count;
		const int py = (e & 0x8000) ? 7 - (my & 7) : (my & 7);
		const uint8_t v = s_chars[code * 64 + py * 8 + (mx & 7)];
		if (v == 0xff && !opaque)
			continue;
		d[x] = v;
		p[x] |= prio;
	}
}

static void band(int j)
{
	const int y0 = s_vy0 + s_vis_h * j / BANDS, y1 = s_vy0 + s_vis_h * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	const vsg_target t = { rbx_video.bitmap, s_pri, pitch, 0, s_vy0, 0, VIS_W - 1, y0, y1 };
	if (!s_p2) {
		for (int y = y0; y <= y1; y++) {
			uint16_t *d = rbx_video.bitmap + (y - s_vy0) * pitch;
			uint8_t *p = s_pri + (y - s_vy0) * pitch;
			memset(p, 0, VIS_W);
			roz_line(y, d, p, 1);
			fg_line(y, d, p, 0, 1);
		}
		vsg_op_draw(&s_snap->ol, s_spr, &t, 32);
		return;
	}
	const int ctrl = s_snap->gfxctrl;
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = rbx_video.bitmap + (y - s_vy0) * pitch;
		uint8_t *p = s_pri + (y - s_vy0) * pitch;
		memset(p, 0, VIS_W);
		if (ctrl & 4) {   // (blank screen)
			for (int x = 0; x < VIS_W; x++)
				d[x] = BLACK;
			continue;
		}
		if ((ctrl & 3) == 0 || (ctrl & 3) == 1)
			roz_line(y, d, p, 1);
		else if ((ctrl & 3) == 2) {
			fg_line(y, d, p, 1, 0);
			roz_line(y, d, p, 0);
		}
	}
	if (ctrl & 4)
		return;
	switch (ctrl & 3) {
	case 0:
		vsg_op_draw(&s_snap->ol, s_spr, &t, 32);
		for (int y = y0; y <= y1; y++)
			fg_line(y, rbx_video.bitmap + (y - s_vy0) * pitch, s_pri + (y - s_vy0) * pitch, 0, 0);
		break;
	case 1:
		for (int y = y0; y <= y1; y++)
			fg_line(y, rbx_video.bitmap + (y - s_vy0) * pitch, s_pri + (y - s_vy0) * pitch, 0, 0);
		vsg_op_draw(&s_snap->ol, s_spr, &t, 32);
		break;
	case 2:
		vsg_op_draw(&s_snap->ol, s_spr, &t, 32);
		break;
	}
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int fg_help(int helper) { return decoband_help(&s_bands, helper); }

static void fg_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

static void fg_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == s_vy1 + 1) {
			vblank();
			m68k_multi_hold_irq(0, 1);
			m68k_multi_hold_irq(1, 1);
		}
		for (int c = 0; c < 2; c++) {
			m68k_multi_switch(c);
			m68k_execute(rbx_line_cycles(&b.cpu_frac[c], CPU_CLOCK, FPS_MHZ, LINES));
		}
		m68k_multi_switch(0);
		acia_clock(rbx_line_cycles(&b.acia_frac, ACIA_TXC, FPS_MHZ, LINES));
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zirq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 8000000, FPS_MHZ, LINES);
		s_mix_n += rbx_ym_advance_lr(0, clocks, s_mix_l + s_mix_n, s_mix_r + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put_stereo(s_mix_l[i], s_mix_r[i]);
	memset(s_mix_l, 0, sizeof(int32_t) * (size_t)s_mix_n);
	memset(s_mix_r, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void fg_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	b.acia.status = SR_TDRE;
	if (!s_p2)
		roz_decode_all();
	z_start();
	s_zirq = 0;
	rbx_ym_reset(0);
	s_pal_valid = 0;
	s_mix_n = 0;
	m68k_multi_reset();
	for (int c = 0; c < 2; c++)
		m68k_multi_set_asserted(c, 0);
}

static void fg_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	m68k_multi_exit();
	rbx_ym_exit(0);
	vsg_free(&s_roz);
	vsg_free(&s_spr[0]);
	vsg_free(&s_spr[1]);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix_l);
	free(s_mix_r);
	s_mix_l = s_mix_r = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int fg_supported(const char *machine) { return !strcmp(machine, "f1gp") || !strcmp(machine, "f1gp2"); }

static int fg_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct f1gp_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_p2 = !strcmp(g->machine, "f1gp2");
	s_vy0 = s_p2 ? 0 : 8;
	s_vy1 = s_p2 ? 223 : 247;
	s_vis_h = s_vy1 - s_vy0 + 1;
	s_kxoff = s_p2 ? -48 : -58;
	s_kyoff = s_p2 ? -21 : -2;
	uint32_t csz = 0, s1 = 0, s2 = 0, rsz = 0, asz = 0, bsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	s_user1 = rbx_region("user1", &s_user1_size);
	s_user2 = rbx_region("user2", &s_user2_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_chars = rbx_region("fgtiles", &csz);
	uint8_t *spr1 = rbx_region("sprites1", &s1), *spr2 = rbx_region("sprites2", &s2), *rozt = rbx_region("roztiles", &rsz);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bsz);
	if (!s_rom || !s_srom || !s_zrom || !s_chars || csz < 64 || !spr1 || (!s_p2 && !spr2) || (s_p2 && !rozt)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_chars_count = csz / 64;
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_bus_swap16(s_srom, s_srom_size);
	if (s_user1)
		m68k_bus_swap16(s_user1, s_user1_size);
	if (s_user2)
		m68k_bus_swap16(s_user2, s_user2_size);
	memset(&s_roz, 0, sizeof(s_roz));
	memset(s_spr, 0, sizeof(s_spr));
	int err;
	if (!s_p2) {
		s_roz.pix = (uint8_t *)calloc((size_t)ROZ_TILES * 257, 1);
		err = !s_roz.pix;
		if (!err) {
			s_roz.use = s_roz.pix + (size_t)ROZ_TILES * 256;
			s_roz.count = ROZ_TILES;
			s_roz.w = s_roz.h = 16;
			s_roz.colorbase = 0x300;
			s_roz.colors = 16;
		}
		err = err || vsg_packed(&s_spr[0], spr1, s1, 16, 0, 0x100, 16) || vsg_packed(&s_spr[1], spr2, s2, 16, 0, 0x200, 16);
	} else
		err = vsg_packed(&s_roz, rozt, rsz, 16, 1, 0x100, 16) || vsg_packed(&s_spr[0], spr1, s1, 16, 0, 0x200, 32);
	if (err) {
		rbx_fail("%s: out of memory", g->set);
		fg_exit();
		return -1;
	}
	static const char *const tags[5] = { "INPUTS", "WHEEL", "DSW1", "DSW2", "DSW3" };
	for (int i = 0; i < 5; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2610;
	yc.clock = 8000000;
	yc.adpcma = pa;
	yc.adpcma_size = asz;
	yc.adpcmb = pb ? pb : pa;
	yc.adpcmb_size = pb ? bsz : asz;
	yc.gain[0] = 192;
	yc.gain[1] = yc.gain[2] = 256;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || m68k_multi_init(2)) {
		rbx_fail("%s: out of memory", g->set);
		fg_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix_l || !s_mix_r || !s_snap || rbx_audio_setup_stereo(rbx_ym_rate(0)) ||
	    rbx_video_setup(VIS_W, s_vis_h, PAL_N) || !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * s_vis_h, 1))) {
		rbx_fail("%s: out of memory", g->set);
		fg_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	s_snap->ol.vx0 = 0;
	s_snap->ol.vx1 = VIS_W - 1;
	s_snap->ol.vy0 = s_vy0;
	s_snap->ol.vy1 = s_vy1;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	map_cpus();
	fg_reset();
	return 0;
}

static int fg_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 z = s_z80;
	int rc = 0;
	uint32_t asserted = m68k_multi_asserted(1);
	rc |= m68k_multi_state(ctx, load);
	rc |= rbx_state_io(ctx, "asserted", &asserted, sizeof(asserted));
	rc |= rbx_state_io(ctx, "f1gp", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", &s_zirq, sizeof(s_zirq));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_multi_set_asserted(1, asserted);
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		z_bank();
		if (!s_p2)
			roz_decode_all();
		s_pal_valid = 0;
	}
	return rc ? -1 : 0;
}

static int fg_save(void *ctx) { return fg_state(ctx, 0); }
static int fg_load(void *ctx) { return fg_state(ctx, 1); }

const rbx_driver rbx_drv_f1gp = { "Video System F-1 Grand Prix", fg_init, fg_exit, fg_reset, fg_frame, fg_save, fg_load,
                                  fg_supported, fg_render, fg_help };
