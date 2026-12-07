/*  Kaneko Super Nova System. Ported from MAME 0.289 src/mame/kaneko/suprnova.cpp, suprnova.h, suprnova_v.cpp
    (BSD-3-Clause, copyright-holders: David Haywood, Sylvain Glaize, Paul Priest, Olivier Galibert) and
    kaneko_rlespr.cpp (the RLE sprite chips SPCII-A / SPCII-B, BSD-3-Clause, copyright-holders: David Haywood).
    An SH-2 (SH7604) at 28.636 MHz running a region BIOS (the BIOS set "skns", chosen by the cart as MAME's default
    BIOS of each set), a YMZ280B at 16.67 MHz (stereo), an MSM6242 RTC, 8 KB of backup RAM and the "hit" protection
    chip (box collisions, the region lock of the BIOS). Video: the VIEW3 chip (two 1024x1024 ROZ tilemaps of 16x16
    tiles at 8 or 4 bpp, line or column scroll, the second one's first 0x400 tiles in RAM) and the RLE sprites drawn
    at vblank into one of two frame buffers (shown the frame after, not cleared when the game asks); MAME's per-pixel
    mixing with the sprites' additive blend. Interrupts: line 0 (IRQ 1), line 240 (IRQ 5), 2 ms (15), 8 ms (11),
    28.636 MHz / 1824 (9), all held until taken.
    MAME's idle-loop speedups (spin_until_interrupt at each game's wait) end the CPU's slice here.
    The bootleg puzzloopkbl (MAME: not working) is not emulated.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/sh2/sh2.h"
#include "../../cpu/sh2/sh2idle.h"
#include "../../sound/ymz280b.h"
#include "../../video/decoband.h"
#include "../../rbx_prof.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 28636000u
#define YMZ_HZ (33333333u / 2)
#define FRAME_MHZ 59597u
#define LINES 262
#define VIS_W 320
#define VIS_H 240
// a line in CPU cycles (16.16): 28.636 MHz / 59.5971 Hz / 262
#define LINE_Q ((int64_t)(((uint64_t)CPU_HZ * 65536u * 10000u + 595971u * 131u) / (595971u * 262u)))

// ---- ROMs, configuration ----
static uint8_t *s_bios, *s_game, *s_spr, *s_t0, *s_t1, *s_ymzrom;
static uint32_t s_bios_size, s_game_size, s_spr_size, s_t0_size, s_t1_size, s_ymz_size;
static uint32_t s_spr_mask;
static char s_region;
static int s_kludge_x, s_kludge_y;
static uint32_t s_speed_addr, s_speed_pc;   // (MAME's speedup read: the long at addr read by the instruction at pc)
static int s_speed_gutsn, s_speed_io;
static int s_port_in0, s_port_in4, s_port_inc, s_port_pad[4];
static char s_nv_path[512];
static sh2_t s_cpu;
static sh2_idle_t s_idle;   // (the waits MAME has no speedup for: cpu/sh2/sh2idle.c, exact)
static int s_noidle;
static ymz280b_t s_ymz;
static int32_t *s_l, *s_r;
static int s_n, s_cap;

typedef struct {
	uint16_t x1p, y1p, z1p, x1s, y1s, z1s;
	uint16_t x2p, y2p, z2p, x2s, y2s, z2s;
	uint16_t org;
	uint16_t x1_p1, x1_p2, y1_p1, y1_p2, z1_p1, z1_p2;
	uint16_t x2_p1, x2_p2, y2_p1, y2_p2, z2_p1, z2_p2;
	uint16_t x1tox2, y1toy2, z1toz2;
	int16_t x_in, y_in, z_in;
	uint16_t flag;
	uint8_t disconnect;
} hit_t;

static struct skns_state {   // (on the heap, ADR-040; host-order 32-bit words as all the SH-2's memory)
	uint32_t ram[0x100000 / 4];
	uint32_t nvram[0x2000 / 4];
	uint32_t spr[0x4000 / 4];
	uint32_t spc[0x1000 / 4];      // (0x40 bytes used)
	uint32_t v3[0x1000 / 4];       // (0x80 bytes used)
	uint32_t tmap[0x8000 / 4];     // A then B
	uint32_t slc[0x8000 / 4];
	uint32_t palregs[0x1000 / 4];  // (0x20 bytes used)
	uint32_t pal[0x20000 / 4];
	uint32_t v3t[0x40000 / 4];
	uint32_t cache[0x1000 / 4];
	uint16_t sprbmp[2][VIS_W * VIS_H];   // the sprite frame buffers (pen | priority << 14)
	uint8_t decode[0x2000];
	hit_t hit;
	uint8_t use_spc_bright, use_v3_bright;
	uint8_t bright_spc_b, bright_spc_g, bright_spc_r, bright_spc_b_trans, bright_spc_g_trans, bright_spc_r_trans;
	uint8_t bright_v3_b, bright_v3_g, bright_v3_r, bright_v3_b_trans, bright_v3_g_trans, bright_v3_r_trans;
	uint8_t spc_changed, v3_changed, palette_updated, alt_enable_background, alt_enable_sprites;
	uint8_t sprbuf;
	uint8_t rtc_reg[3];             // (MSM6242 CD, CE, CF)
	uint8_t v3t_dirty[64];          // (4 KB pages of tile RAM written since the last vblank)
	uint32_t rng;
	int64_t now;                    // (16.16 CPU cycles since the reset)
	int64_t cpu_req;                // (CPU cycles asked of sh2_execute)
	int64_t tnext[3];               // (16.16: the 2 ms, 8 ms and 1824-cycle timers)
	uint64_t ymz_done;
	uint8_t state_end;
	uint32_t pens[0x8000];          // (from pal and the brightness registers: rebuilt after a load)
} *s_bp;
#define b (*s_bp)

// ---- the drawing snapshot ----
static struct {
	uint32_t tmap[0x8000 / 4];
	uint32_t slc[0x8000 / 4];
	uint32_t v3[0x20];
	uint32_t pens[0x8000];
	uint16_t p565[0x8000];   // (pens as RGB565: made once when the pens change, not a pixel at a time)
	uint8_t tr_r, tr_g, tr_b, alt_bg, alt_spr;
	int sprbuf;
} *s_snap;
static int s_565;
static int s_pens_dirty;   // (pens changed since the last snapshot)

static const int64_t k_period[3] = { (int64_t)(CPU_HZ / 500) << 16, (int64_t)(CPU_HZ / 125) << 16, (int64_t)1824 << 16 };
static const int k_tirq[3] = { 15, 11, 9 };

static inline uint32_t mame_rand(void)
{
	b.rng = 1664525u * b.rng + 1013904223u;
	return (b.rng >> 16) | (b.rng << 16);
}

// ---- sound ----
static void ymz_sync(void)
{
	const uint64_t due = (uint64_t)sh2_total_cycles(&s_cpu) * ymz280b_rate(&s_ymz) / CPU_HZ;
	if (due > b.ymz_done) {
		int n = (int)(due - b.ymz_done);
		if (n > s_cap - s_n)
			n = s_cap - s_n;
		if (n > 0) {
			memset(s_l + s_n, 0, sizeof(int32_t) * (size_t)n);
			memset(s_r + s_n, 0, sizeof(int32_t) * (size_t)n);
			ymz280b_render(&s_ymz, s_l + s_n, s_r + s_n, n);
			s_n += n;
		}
		b.ymz_done = due;
	}
}

// ---- the hit chip ----
static void hit_calc_orig(uint16_t p, uint16_t s, uint16_t org, uint16_t *l, uint16_t *r)
{
	switch (org & 3) {
	case 0: *l = p; *r = (uint16_t)(p + s); break;
	case 1: *l = (uint16_t)(p - s / 2); *r = (uint16_t)(*l + s); break;
	case 2: *l = (uint16_t)(p - s); *r = p; break;
	default: *l = (uint16_t)(p - s); *r = (uint16_t)(p + s); break;
	}
}

static void hit_calc_axis(uint16_t x1p, uint16_t x1s, uint16_t x2p, uint16_t x2s, uint16_t org, uint16_t *x1_p1,
                          uint16_t *x1_p2, uint16_t *x2_p1, uint16_t *x2_p2, int16_t *x_in, uint16_t *x1tox2)
{
	uint16_t x1l = 0, x1r = 0, x2l = 0, x2r = 0;
	hit_calc_orig(x1p, x1s, org, &x1l, &x1r);
	hit_calc_orig(x2p, x2s, (uint16_t)(org >> 8), &x2l, &x2r);
	*x1tox2 = (uint16_t)(x2p - x1p);
	*x1_p1 = x1p;
	*x2_p1 = x2p;
	*x1_p2 = x1r;
	*x2_p2 = x2l;
	*x_in = (int16_t)(x1r - x2l);
}

static void hit_recalc(void)
{
	hit_t *h = &b.hit;
	hit_calc_axis(h->x1p, h->x1s, h->x2p, h->x2s, h->org, &h->x1_p1, &h->x1_p2, &h->x2_p1, &h->x2_p2, &h->x_in, &h->x1tox2);
	hit_calc_axis(h->y1p, h->y1s, h->y2p, h->y2s, h->org, &h->y1_p1, &h->y1_p2, &h->y2_p1, &h->y2_p2, &h->y_in, &h->y1toy2);
	hit_calc_axis(h->z1p, h->z1s, h->z2p, h->z2s, h->org, &h->z1_p1, &h->z1_p2, &h->z2_p1, &h->z2_p2, &h->z_in, &h->z1toz2);
	const int xh = h->x_in >= 0, yh = h->y_in >= 0, zh = h->z_in >= 0;
	uint16_t f = 0;
	f |= h->y2p > h->y1p ? 0x8000 : h->y2p == h->y1p ? 0x4000 : 0x2000;
	f |= yh ? 0 : 0x1000;
	f |= h->x2p > h->x1p ? 0x0800 : h->x2p == h->x1p ? 0x0400 : 0x0200;
	f |= xh ? 0 : 0x0100;
	f |= h->z2p > h->z1p ? 0x0080 : h->z2p == h->z1p ? 0x0040 : 0x0020;
	f |= zh ? 0 : 0x0010;
	f |= xh && yh && zh ? 8 : 0;
	f |= zh && xh ? 4 : 0;
	f |= yh && zh ? 2 : 0;
	f |= xh && yh ? 1 : 0;
	h->flag = f;
}

static void hit_w(uint32_t adr, uint32_t data)
{
	hit_t *h = &b.hit;
	const uint16_t d = (uint16_t)data;
	switch (adr) {
	case 0x00: case 0x28: h->x1p = d; break;
	case 0x08: case 0x30: h->y1p = d; break;
	case 0x38: case 0x50: h->z1p = d; break;
	case 0x04: case 0x2c: h->x1s = d; break;
	case 0x0c: case 0x34: h->y1s = d; break;
	case 0x3c: case 0x54: h->z1s = d; break;
	case 0x10: case 0x58: h->x2p = d; break;
	case 0x18: case 0x60: h->y2p = d; break;
	case 0x20: case 0x68: h->z2p = d; break;
	case 0x14: case 0x5c: h->x2s = d; break;
	case 0x1c: case 0x64: h->y2s = d; break;
	case 0x24: case 0x6c: h->z2s = d; break;
	case 0x70: h->org = d; break;
	default: break;
	}
	hit_recalc();
}

static void hit2_w(uint32_t data)
{
	data >>= 24;
	hit_t *h = &b.hit;
	h->disconnect = 1;
	switch (s_region) {
	case 'J': if (data == 0) h->disconnect = 0; break;
	case 'U': if (data == 1) h->disconnect = 0; break;
	case 'K': if (data == 2) h->disconnect = 0; break;
	case 'E': if (data == 3) h->disconnect = 0; break;
	case 'A': if (data < 2) h->disconnect = 0; break;
	default: h->disconnect = 0; break;
	}
}

static uint32_t hit_r(uint32_t adr)
{
	const hit_t *h = &b.hit;
	if (h->disconnect)
		return 0;
	switch (adr) {
	case 0x28: case 0x2a: return (uint16_t)mame_rand();
	case 0x00: case 0x10: return (uint16_t)h->x_in;
	case 0x04: case 0x14: return (uint16_t)h->y_in;
	case 0x18: return (uint16_t)h->z_in;
	case 0x08: case 0x1c: return h->flag;
	case 0x40: return h->x1p;
	case 0x48: return h->y1p;
	case 0x50: return h->z1p;
	case 0x44: return h->x1s;
	case 0x4c: return h->y1s;
	case 0x54: return h->z1s;
	case 0x58: return h->x2p;
	case 0x60: return h->y2p;
	case 0x68: return h->z2p;
	case 0x5c: return h->x2s;
	case 0x64: return h->y2s;
	case 0x6c: return h->z2s;
	case 0x70: return h->org;
	case 0x80: return h->x1tox2;
	case 0x84: return h->y1toy2;
	case 0x88: return h->z1toz2;
	case 0x90: return h->x1_p1;
	case 0xa0: return h->y1_p1;
	case 0xb0: return h->z1_p1;
	case 0x98: return h->x1_p2;
	case 0xa8: return h->y1_p2;
	case 0xb8: return h->z1_p2;
	case 0x94: return h->x2_p1;
	case 0xa4: return h->y2_p1;
	case 0xb4: return h->z2_p1;
	case 0x9c: return h->x2_p2;
	case 0xac: return h->y2_p2;
	case 0xbc: return h->z2_p2;
	default: return 0;
	}
}

// ---- MSM6242 (MAME msm6242.cpp; the clock a fixed one from 2000-01-01 00:00:00, a Saturday, counting the emulated
// seconds) ----
static uint8_t rtc_r(int reg)
{
	const uint64_t secs = (uint64_t)sh2_total_cycles(&s_cpu) / CPU_HZ;
	const int s = (int)(secs % 60), mi = (int)(secs / 60 % 60);
	int h = (int)(secs / 3600 % 24), pm = 0;
	const int days = (int)(secs / 86400);
	const int d = 1 + days % 31, w = (6 + days) % 7;
	if (reg == 4 || reg == 5) {
		if (!(b.rtc_reg[2] & 0x04)) {   // (12-hour mode)
			pm = h >= 12;
			h %= 12;
			if (!h)
				h = 12;
		}
	}
	switch (reg) {
	case 0: return (uint8_t)(s % 10);
	case 1: return (uint8_t)(s / 10);
	case 2: return (uint8_t)(mi % 10);
	case 3: return (uint8_t)(mi / 10);
	case 4: return (uint8_t)(h % 10);
	case 5: return (uint8_t)(h / 10 | pm << 2);
	case 6: return (uint8_t)(d % 10);
	case 7: return (uint8_t)(d / 10);
	case 8: return 1;
	case 9: return 0;
	case 10: return 0;
	case 11: return 0;
	case 12: return (uint8_t)w;
	case 13: case 14: case 15: return b.rtc_reg[reg - 13];
	default: return 0;
	}
}

static void rtc_w(int reg, uint8_t data)
{
	switch (reg) {
	case 13: b.rtc_reg[0] = (uint8_t)((data & 0x09) | (b.rtc_reg[0] & 0x06)); break;
	case 14: b.rtc_reg[1] = data & 0x0f; break;
	case 15:   // (the 12/24 bit changes only on a RESET 1 -> 0)
		if (!(data & 1) && (b.rtc_reg[2] & 1))
			b.rtc_reg[2] = (uint8_t)((b.rtc_reg[2] & ~0x04) | (data & 0x04));
		else
			b.rtc_reg[2] = (uint8_t)((data & 0x0b) | (b.rtc_reg[2] & 4));
		break;
	}
}

// ---- palette ----
static inline int pal5bit(int x) { x &= 0x1f; return (x << 3) | (x >> 2); }

static void pen_set(uint32_t offset)
{
	const uint32_t v = b.pal[offset];
	int bb = pal5bit((int)v), g = pal5bit((int)(v >> 5)), r = pal5bit((int)(v >> 10));
	const uint32_t a = (v & 0x8000) ? 0x80000000u : 0;
	int use, br_b, br_g, br_r;
	if (offset < 0x40 * 256) {
		use = b.use_spc_bright; br_b = b.bright_spc_b; br_g = b.bright_spc_g; br_r = b.bright_spc_r;
	} else {
		use = b.use_v3_bright; br_b = b.bright_v3_b; br_g = b.bright_v3_g; br_r = b.bright_v3_r;
	}
	if (use) {
		bb = br_b ? (bb * (br_b + 1)) >> 8 : 0;
		g = br_g ? (g * (br_g + 1)) >> 8 : 0;
		r = br_r ? (r * (br_r + 1)) >> 8 : 0;
	}
	b.pens[offset] = a | (uint32_t)r << 16 | (uint32_t)g << 8 | (uint32_t)bb;
	s_pens_dirty = 1;
}

static void pal_regs_w(int offset, uint32_t data)
{
	b.palette_updated = 1;
	switch (offset) {
	case 0:
		if (b.use_spc_bright != (data & 1)) { b.use_spc_bright = data & 1; b.spc_changed = 1; }
		b.alt_enable_sprites = (data >> 8) & 1;
		break;
	case 1:
		if (b.bright_spc_g != (data & 0xff)) { b.bright_spc_g = (uint8_t)data; b.spc_changed = 1; }
		b.bright_spc_g_trans = (uint8_t)(data >> 8);
		break;
	case 2:
		if (b.bright_spc_r != (data & 0xff)) { b.bright_spc_r = (uint8_t)data; b.spc_changed = 1; }
		b.bright_spc_r_trans = (uint8_t)(data >> 8);
		break;
	case 3:
		if (b.bright_spc_b != (data & 0xff)) { b.bright_spc_b = (uint8_t)data; b.spc_changed = 1; }
		b.bright_spc_b_trans = (uint8_t)(data >> 8);
		break;
	case 4:
		if (b.use_v3_bright != (data & 1)) { b.use_v3_bright = data & 1; b.v3_changed = 1; }
		b.alt_enable_background = (data >> 8) & 1;
		break;
	case 5:
		if (b.bright_v3_g != (data & 0xff)) { b.bright_v3_g = (uint8_t)data; b.v3_changed = 1; }
		b.bright_v3_g_trans = (uint8_t)(data >> 8);
		break;
	case 6:
		if (b.bright_v3_r != (data & 0xff)) { b.bright_v3_r = (uint8_t)data; b.v3_changed = 1; }
		b.bright_v3_r_trans = (uint8_t)(data >> 8);
		break;
	case 7:
		if (b.bright_v3_b != (data & 0xff)) { b.bright_v3_b = (uint8_t)data; b.v3_changed = 1; }
		b.bright_v3_b_trans = (uint8_t)(data >> 8);
		break;
	default:
		break;
	}
}

static void palette_update(void)
{
	if (!b.palette_updated)
		return;
	if (b.spc_changed) {
		for (uint32_t i = 0; i < 0x40 * 256; i++)
			pen_set(i);
		b.spc_changed = 0;
	}
	if (b.v3_changed) {
		for (uint32_t i = 0x40 * 256; i < 0x80 * 256; i++)
			pen_set(i);
		b.v3_changed = 0;
	}
	b.palette_updated = 0;
}

// ---- memory ----
static uint32_t inputs_r(int which)
{
	if (which == 0)
		return rbx_port_read(s_port_in0);
	if (which == 1) {
		if (s_port_in4 < 0)
			return 0xffffffff;
		const uint32_t pa = s_port_pad[0] >= 0 ? rbx_port_read(s_port_pad[0]) & 0xff : 0xff;
		const uint32_t pb = s_port_pad[1] >= 0 ? rbx_port_read(s_port_pad[1]) & 0xff : 0xff;
		const uint32_t pc = s_port_pad[2] >= 0 ? rbx_port_read(s_port_pad[2]) & 0xff : 0xff;
		rbx_port_custom(s_port_in4, 0xffffff00, pa << 24 | pb << 16 | pc << 8);
		return rbx_port_read(s_port_in4);
	}
	if (s_port_inc < 0)
		return 0xffffffff;
	const uint32_t pd = s_port_pad[3] >= 0 ? rbx_port_read(s_port_pad[3]) & 0xff : 0xff;
	rbx_port_custom(s_port_inc, 0xff, pd);
	return rbx_port_read(s_port_inc);
}

// the byte devices (YMZ280B at 0xc00000-1, the RTC at 0x1000000-f): a byte read
static int dev8_r(uint32_t a, uint8_t *v)
{
	if ((a & ~1u) == 0x00c00000) {
		ymz_sync();
		*v = ymz280b_read(&s_ymz, (int)(a & 1));
		return 1;
	}
	if ((a & ~0xfu) == 0x01000000) {
		*v = (uint8_t)(rtc_r((int)(a & 0xf)) & 0x0f);
		return 1;
	}
	return 0;
}

static void speed_check(sh2_t *c)
{
	if (c->pc - 2 != s_speed_pc)
		return;
	if (s_speed_gutsn && b.ram[0x00078 / 4] != b.ram[0x0c780 / 4])
		return;
	if (c->icount > 0)
		sh2_eat_cycles(c, c->icount);   // (MAME spin_until_interrupt: the rest of the slice)
}

// the long at a (aligned) for reads of the other areas
static uint32_t rd32(uint32_t a)
{
	if (a - 0x00400000 < 0x10) {
		switch ((a >> 2) & 3) {
		case 0: return inputs_r(0);
		case 1: return inputs_r(1);
		case 3: return inputs_r(2);
		default: return 0;
		}
	}
	if (a - 0x02f00000 < 0x100)
		return hit_r(a & 0xff);
	if (a - 0x06000000 < 0x100000) {   // (the page of the speedup address)
		if (a == s_speed_addr)
			speed_check(&s_cpu);
		return b.ram[(a & 0xfffff) >> 2];
	}
	if (a - 0xc0000000u < 0x1000)
		return b.cache[(a & 0xfff) >> 2];
	return 0;
}

static uint8_t r8(void *u, uint32_t a)
{
	(void)u;
	uint8_t v;
	if (dev8_r(a, &v))
		return v;
	return (uint8_t)(rd32(a & ~3u) >> (24 - 8 * (a & 3)));
}
static uint16_t r16(void *u, uint32_t a)
{
	uint8_t v;
	if (dev8_r(a, &v))
		return (uint16_t)(v << 8 | r8(u, a + 1));
	return (uint16_t)(rd32(a & ~3u) >> (16 - 8 * (a & 2)));
}
static uint32_t r32(void *u, uint32_t a)
{
	if ((a & ~3u) == 0x00c00000 || (a & ~0xfu) == 0x01000000)
		return (uint32_t)r16(u, a) << 16 | r16(u, a + 2);
	return rd32(a);
}

static inline void combine(uint32_t *p, uint32_t data, uint32_t mask) { *p = (*p & ~mask) | (data & mask); }

// a write of the bytes of mask (bits of the long at a & ~3)
static void wr32(uint32_t a, uint32_t data, uint32_t mask)
{
	a &= ~3u;
	if (a == 0x00c00000) {
		ymz_sync();
		if (mask & 0xff000000)
			ymz280b_write(&s_ymz, 0, (uint8_t)(data >> 24));
		if (mask & 0x00ff0000)
			ymz280b_write(&s_ymz, 1, (uint8_t)(data >> 16));
		return;
	}
	if (a - 0x01000000 < 0x10) {   // (the RTC: bytes, big endian)
		for (int k = 0; k < 4; k++)
			if (mask & (0xff000000u >> (8 * k)))
				rtc_w((int)(a & 0xf) + k, (uint8_t)(data >> (24 - 8 * k)));
		return;
	}
	if (a - 0x00400000 < 0x10) {   // io_w
		if (((a >> 2) & 3) == 3 && (mask & 0x0000ff00) && s_speed_io && s_cpu.pc - 2 == 0x04013b42 && s_cpu.icount > 0)
			sh2_eat_cycles(&s_cpu, s_cpu.icount);
		return;
	}
	if (a == 0x01800000) {
		hit2_w(data & mask);
		return;
	}
	if (a - 0x02f00000 < 0x100) {
		hit_w(a & 0xff, data & mask);
		return;
	}
	if (a - 0x02a00000 < 0x20) {
		const int off = (int)((a >> 2) & 7);
		combine(&b.palregs[off], data, mask);
		pal_regs_w(off, b.palregs[off]);
		return;
	}
	if (a - 0x02a40000 < 0x20000) {
		const uint32_t off = (a - 0x02a40000) >> 2;
		combine(&b.pal[off], data, mask);
		pen_set(off);
		return;
	}
	if (a - 0x04800000 < 0x40000) {
		const uint32_t off = (a - 0x04800000) >> 2;
		combine(&b.v3t[off], data, mask);
		b.v3t_dirty[off >> 10] = 1;
		return;
	}
	if (a - 0x06000000 < 0x100000) {
		combine(&b.ram[(a & 0xfffff) >> 2], data, mask);
		return;
	}
	if (a - 0xc0000000u < 0x1000)
		combine(&b.cache[(a & 0xfff) >> 2], data, mask);
}
static void w8(void *u, uint32_t a, uint8_t d)
{
	(void)u;
	const int sh = 24 - 8 * (int)(a & 3);
	wr32(a, (uint32_t)d << sh, 0xffu << sh);
}
static void w16(void *u, uint32_t a, uint16_t d)
{
	(void)u;
	const int sh = 16 - 8 * (int)(a & 2);
	wr32(a, (uint32_t)d << sh, 0xffffu << sh);
}
static void w32(void *u, uint32_t a, uint32_t d)
{
	(void)u;
	wr32(a, d, 0xffffffffu);
}

static void map_mem(void)
{
	sh2_map(&s_cpu, 0x00000000, 0x0007ffff, s_bios, s_bios_size < 0x80000 ? s_bios_size : 0x80000, 1, 0);
	sh2_map(&s_cpu, 0x00800000, 0x00801fff, b.nvram, sizeof(b.nvram), 1, 1);
	sh2_map(&s_cpu, 0x02000000, 0x02003fff, b.spr, sizeof(b.spr), 1, 1);
	sh2_map(&s_cpu, 0x02100000, 0x02100fff, b.spc, sizeof(b.spc), 1, 1);
	sh2_map(&s_cpu, 0x02400000, 0x02400fff, b.v3, sizeof(b.v3), 1, 1);
	sh2_map(&s_cpu, 0x02500000, 0x02507fff, b.tmap, sizeof(b.tmap), 1, 1);
	sh2_map(&s_cpu, 0x02600000, 0x02607fff, b.slc, sizeof(b.slc), 1, 1);
	sh2_map(&s_cpu, 0x02a00000, 0x02a00fff, b.palregs, sizeof(b.palregs), 1, 0);
	sh2_map(&s_cpu, 0x02a40000, 0x02a5ffff, b.pal, sizeof(b.pal), 1, 0);
	sh2_map(&s_cpu, 0x04000000, 0x041fffff, s_game, s_game_size < 0x200000 ? s_game_size : 0x200000, 1, 0);
	sh2_map(&s_cpu, 0x04800000, 0x0483ffff, b.v3t, sizeof(b.v3t), 1, 0);
	sh2_map(&s_cpu, 0x06000000, 0x060fffff, b.ram, sizeof(b.ram), 1, 1);
	if (s_speed_addr) {   // (the speedup address's page read through the callbacks)
		const uint32_t pg = s_speed_addr & ~0xfffu;
		sh2_map(&s_cpu, pg, pg + 0xfff, NULL, 0, 1, 1);
		sh2_map(&s_cpu, pg, pg + 0xfff, (uint8_t *)b.ram + (pg - 0x06000000), 0x1000, 0, 1);
	}
}

// ---- sprites (kaneko_rle_sprites_device::draw_sprites, at vblank) ----
static inline uint8_t spr_rom(uint32_t a) { return s_spr[a & s_spr_mask]; }

static uint32_t rle_decode(uint32_t romoffset, int size)
{
	uint32_t dec = 0;
	// (runs as memset / memcpy while the data stays inside the ROM: the same bytes; a run is at most 128 bytes and
	// the decoded size at most 64 * 64 + 127, inside decode)
	while (size > 0 && romoffset + 129 <= s_spr_size) {
		const uint8_t code = s_spr[romoffset++];
		const int n = (code & 0x7f) + 1;
		size -= n;
		if (code & 0x80) {
			memcpy(b.decode + dec, s_spr + romoffset, (size_t)n);
			romoffset += (uint32_t)n;
		} else
			memset(b.decode + dec, s_spr[romoffset++], (size_t)n);
		dec += (uint32_t)n;
	}
	while (size > 0) {
		uint8_t code = spr_rom(romoffset++);
		size -= (code & 0x7f) + 1;
		if (code & 0x80) {
			code &= 0x7f;
			do {
				b.decode[(dec++) & 0x1fff] = spr_rom(romoffset++);
				code--;
			} while (code != 0xff);
		} else {
			const uint8_t val = spr_rom(romoffset++);
			do {
				b.decode[(dec++) & 0x1fff] = val;
				code--;
			} while (code != 0xff);
		}
	}
	return romoffset & ((1u << 27) - 1);
}

// rle_decode's end without the pixels (a sprite not drawn)
static uint32_t rle_skip(uint32_t romoffset, int size)
{
	while (size > 0) {
		const uint8_t code = spr_rom(romoffset++);
		size -= (code & 0x7f) + 1;
		romoffset += (code & 0x80) ? (uint32_t)(code & 0x7f) + 1 : 1;
	}
	return romoffset & ((1u << 27) - 1);
}

typedef struct { int min_x, max_x, min_y, max_y; } rect_t;

#define Z_DECLS(step) \
	uint32_t zxs = 0x10000 - (zx_m); \
	uint32_t zxd = 0x10000 - (zx_s); \
	uint32_t zys = 0x10000 - (zy_m); \
	uint32_t zyd = 0x10000 - (zy_s); \
	uint32_t bxs = 0, bys = 0, xs, ys; \
	int xd, yd, old, old2; \
	int step_spr = step; \
	rect_t clip; \
	clip.min_x = cr->min_x << 16; \
	clip.max_x = (cr->max_x + 1) << 16; \
	clip.min_y = cr->min_y << 16; \
	clip.max_y = (cr->max_y + 1) << 16; \
	sx = (int)((uint32_t)sx << 16); \
	sy = (int)((uint32_t)sy << 16); \
	x = (int)((uint32_t)x << 10); \
	y = (int)((uint32_t)y << 10); \
	(void)old2;

#define Z_CLAMP_X_MIN() if (x < clip.min_x) { do { bxs += zxs; x = (int)((uint32_t)x + zxd); } while (x < clip.min_x); }
#define Z_CLAMP_X_MAX() if (x >= clip.max_x) { do { bxs += zxs; x = (int)((uint32_t)x - zxd); } while (x >= clip.max_x); }
#define Z_CLAMP_Y_MIN() if (y < clip.min_y) { do { bys += zys; y = (int)((uint32_t)y + zyd); } while (y < clip.min_y); \
	src += (bys >> 16) * (uint32_t)step_spr; }
#define Z_CLAMP_Y_MAX() if (y >= clip.max_y) { do { bys += zys; y = (int)((uint32_t)y - zyd); } while (y >= clip.max_y); \
	src += (bys >> 16) * (uint32_t)step_spr; }
#define Z_LOOP_X()      xs = bxs; xd = x; while (xs < (uint32_t)sx && xd < clip.max_x)
#define Z_LOOP_X_FLIP() xs = bxs; xd = x; while (xs < (uint32_t)sx && xd >= clip.min_x)
#define Z_LOOP_Y()      ys = bys; yd = y; while (ys < (uint32_t)sy && yd < clip.max_y)
#define Z_LOOP_Y_FLIP() ys = bys; yd = y; while (ys < (uint32_t)sy && yd >= clip.min_y)
#define Z_DRAW_PIXEL() { const uint8_t val = src[(xs >> 16) & 0x3f]; \
	if (val) bmp[(yd >> 16) * VIS_W + (xd >> 16)] = (uint16_t)(val + colour); }
#define Z_X_DST(op) old = xd; do { xs += zxs; xd = (int)((uint32_t)xd op zxd); } while (!((xd ^ old) & ~0xffff));
#define Z_Y_DST(op) old = yd; old2 = (int)ys; do { ys += zys; yd = (int)((uint32_t)yd op zyd); } while (!((yd ^ old) & ~0xffff)); \
	while ((ys ^ (uint32_t)old2) & ~0xffffu) { src += step_spr; old2 += 0x10000; }

typedef void (*blit_fn)(uint16_t *bmp, const rect_t *cr, const uint8_t *src, int x, int y, int sx, int sy, uint16_t zx_m,
                        uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour);

static void blit_nf_z(uint16_t *bmp, const rect_t *cr, const uint8_t *src, int x, int y, int sx, int sy, uint16_t zx_m,
                      uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour)
{
	Z_DECLS(sx >> 0)
	Z_CLAMP_X_MIN()
	Z_CLAMP_Y_MIN()
	Z_LOOP_Y() {
		Z_LOOP_X() {
			Z_DRAW_PIXEL()
			Z_X_DST(+)
		}
		Z_Y_DST(+)
	}
}
static void blit_fy_z(uint16_t *bmp, const rect_t *cr, const uint8_t *src, int x, int y, int sx, int sy, uint16_t zx_m,
                      uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour)
{
	Z_DECLS(sx >> 0)
	Z_CLAMP_X_MIN()
	Z_CLAMP_Y_MAX()
	Z_LOOP_Y_FLIP() {
		Z_LOOP_X() {
			Z_DRAW_PIXEL()
			Z_X_DST(+)
		}
		Z_Y_DST(-)
	}
}
static void blit_fx_z(uint16_t *bmp, const rect_t *cr, const uint8_t *src, int x, int y, int sx, int sy, uint16_t zx_m,
                      uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour)
{
	Z_DECLS(sx >> 0)
	Z_CLAMP_X_MAX()
	Z_CLAMP_Y_MIN()
	Z_LOOP_Y() {
		Z_LOOP_X_FLIP() {
			Z_DRAW_PIXEL()
			Z_X_DST(-)
		}
		Z_Y_DST(+)
	}
}
static void blit_fxy_z(uint16_t *bmp, const rect_t *cr, const uint8_t *src, int x, int y, int sx, int sy, uint16_t zx_m,
                       uint16_t zx_s, uint16_t zy_m, uint16_t zy_s, int colour)
{
	Z_DECLS(sx >> 0)
	Z_CLAMP_X_MAX()
	Z_CLAMP_Y_MAX()
	Z_LOOP_Y_FLIP() {
		Z_LOOP_X_FLIP() {
			Z_DRAW_PIXEL()
			Z_X_DST(-)
		}
		Z_Y_DST(-)
	}
}
static const blit_fn k_blit_z[4] = { blit_nf_z, blit_fy_z, blit_fx_z, blit_fxy_z };

static void draw_sprites(void)
{
	b.sprbuf ^= 1;
	uint16_t *bmp = b.sprbmp[b.sprbuf];
	const rect_t clip = { 0, VIS_W - 1, 0, VIS_H - 1 };
	const uint32_t *source = b.spr, *finish = source + 0x4000 / 4;
	const uint32_t *regs = b.spc;
	const int clear_bitmap = !((regs[1] >> 2) & 1);
	const int disabled = (regs[1] >> 3) & 1;
	if (clear_bitmap)
		memset(bmp, 0, sizeof(b.sprbmp[0]));
	if (disabled)
		return;
	const int group_enable = (regs[0] >> 6) & 1;
	const uint8_t sprite_flip = (uint8_t)(regs[1] & 3);
	int16_t sprite_y_scroll = (int16_t)((int16_t)((regs[2] & 0x7fff) << 1) >> 1);
	int16_t sprite_x_scroll = (int16_t)((int16_t)((regs[4] & 0x7fff) << 1) >> 1);
	int16_t group_x_offset[4];
	int group_y_offset[4];
	for (int i = 0; i < 4; i++) {
		group_x_offset[i] = (int16_t)(regs[6 + 2 * i] & 0xffff);
		group_y_offset[i] = (int)(regs[7 + 2 * i] & 0xffff);
	}
	sprite_x_scroll = (int16_t)(sprite_x_scroll + s_kludge_x);
	sprite_y_scroll = (int16_t)(sprite_y_scroll + s_kludge_y);
	int pri = 0, colour = 0;
	uint32_t endromoffs = 0;
	// (a sprite not drawn: the end of its data found only when the next one continues from it)
	uint32_t skip_off = 0;
	int skip_size = 0;
	int16_t xpos = 0, ypos = 0;
	for (; source < finish; source += 4) {
		uint8_t xflip = (source[0] >> 9) & 1;
		uint8_t yflip = (source[0] >> 8) & 1;
		const int ysize = ((int)((source[0] & 0x30000000) >> 28) + 1) * 16;
		const int xsize = ((int)((source[0] & 0x03000000) >> 24) + 1) * 16;
		const int size = xsize * ysize;
		const uint8_t joint = (uint8_t)((source[0] & 0x0000e000) >> 13);
		if (!(joint & 1)) {
			xpos = (int16_t)(source[2] & 0xffff);
			ypos = (int16_t)(source[3] & 0xffff);
			xpos = (int16_t)(xpos + sprite_x_scroll);
			ypos = (int16_t)(ypos + sprite_y_scroll);
			if (group_enable) {
				const int gn = (int)((source[0] & 0x00001800) >> 11);
				xpos = (int16_t)(xpos + group_x_offset[gn]);
				ypos = (int16_t)(ypos + group_y_offset[gn]);
			}
		} else {
			xpos = (int16_t)(xpos + (int)(source[2] & 0xffff));
			ypos = (int16_t)(ypos + (int)(source[3] & 0xffff));
		}
		int sx = xpos, sy = ypos;
		if (sprite_flip & 2) {
			xflip ^= 1;
			sx = (VIS_W << 6) - sx;
		}
		if (sprite_flip & 1) {
			yflip ^= 1;
			sy = (VIS_H << 6) - sy;
		}
		if (!(joint & 2))
			colour = (int)(source[0] & 0x3f);
		uint32_t romoffset;
		if (!(joint & 4)) {
			romoffset = source[1] & 0x07ffffff;
			pri = (int)((source[0] & 0xc0) >> 6);
		} else {
			if (skip_size) {
				endromoffs = rle_skip(skip_off, skip_size);
				skip_size = 0;
			}
			romoffset = endromoffs;
		}
		const int grow = (source[0] >> 23) & 1;
		uint16_t zoomx_m, zoomx_s, zoomy_m, zoomy_s;
		if (!grow) {
			zoomx_m = (uint16_t)((source[2] & 0xff000000) >> 16);
			zoomx_s = (uint16_t)((source[2] & 0x00ff0000) >> 8);
			zoomy_m = (uint16_t)((source[3] & 0xff000000) >> 16);
			zoomy_s = (uint16_t)((source[3] & 0x00ff0000) >> 8);
		} else {
			zoomx_m = 0;
			zoomx_s = (uint16_t)((source[2] & 0xffff0000) >> 16);
			zoomy_m = 0;
			zoomy_s = (uint16_t)((source[3] & 0xffff0000) >> 16);
		}
		const int out_colour = (colour << 8) | (pri << 14);
		const int zoomed = zoomx_m || zoomx_s || zoomy_m || zoomy_s;
		if (!zoomed) {
			int x0 = sx >> 6, y0 = sy >> 6;
			if (xflip) x0 -= xsize;
			if (yflip) y0 -= ysize;
			if (x0 > clip.max_x || x0 + xsize <= clip.min_x || y0 > clip.max_y || y0 + ysize <= clip.min_y) {
				skip_off = romoffset;   // (nothing drawn: the end of its data only, when needed)
				skip_size = size;
				continue;
			}
		}
		skip_size = 0;
		endromoffs = rle_decode(romoffset, size);
		if (zoomed) {
			k_blit_z[(xflip << 1) | yflip](bmp, &clip, b.decode, sx, sy, xsize, ysize, zoomx_m, zoomx_s, zoomy_m, zoomy_s,
			                               out_colour);
			continue;
		}
		sx >>= 6;
		sy >>= 6;
		int startx, incx, starty, incy;
		if (xflip) {
			sx -= xsize;
			startx = xsize - 1;
			incx = -1;
		} else {
			startx = 0;
			incx = 1;
		}
		if (yflip) {
			sy -= ysize;
			starty = ysize - 1;
			incy = -1;
		} else {
			starty = 0;
			incy = 1;
		}
		// (the columns inside the clip: x = sx + startx + xx * incx)
		int xx0 = 0, xx1 = xsize;
		if (incx > 0) {
			if (sx < clip.min_x) xx0 = clip.min_x - sx;
			if (sx + xsize - 1 > clip.max_x) xx1 = clip.max_x - sx + 1;
		} else {
			if (sx + xsize - 1 > clip.max_x) xx0 = sx + xsize - 1 - clip.max_x;
			if (sx < clip.min_x) xx1 = xsize - (clip.min_x - sx);
		}
		for (int yy = 0, drawy = starty; yy < ysize; yy++, drawy += incy) {
			const int py = sy + drawy;
			if (py > clip.max_y || py < clip.min_y)
				continue;
			uint16_t *dst = bmp + py * VIS_W + sx + startx;
			const uint8_t *s = b.decode + xsize * yy;
			for (int xx = xx0; xx < xx1; xx++) {
				const uint8_t pix = s[xx];
				if (pix)
					dst[xx * incx] = (uint16_t)(pix + out_colour);
			}
		}
	}
}

// ---- tilemaps (draw_roz into a line: pens with the tile's palette base 0x4000, flags = the tile's category) ----
static inline int v3_depth(int which) { return (int)((s_snap->v3[0x0c / 4] >> (which << 3)) & 1); }

// a tile row: pens (the tile's 16 pixels, flipped) of tile entry e at row fy of its layer
static inline void tile_row(int which, uint32_t e, int fy, uint8_t *px)
{
	const uint8_t *gfx = which ? s_t1 : s_t0;
	const uint32_t gsize = which ? s_t1_size : s_t0_size;
	uint32_t code = e & 0x001fffff;
	const int flipx = (e >> 30) & 1, flipy = (e >> 31) & 1;
	const int row = flipy ? 15 - fy : fy;
	if (!v3_depth(which)) {
		code = rbx_wrap(code, gsize / 256);
		const uint8_t *p = gfx + code * 256 + (uint32_t)row * 16;
		if (!flipx)
			memcpy(px, p, 16);
		else
			for (int i = 0; i < 16; i++)
				px[i] = p[15 - i];
	} else {
		code = rbx_wrap(code, gsize / 128);
		const uint8_t *p = gfx + code * 128 + (uint32_t)row * 8;
		if (!flipx)
			for (int i = 0; i < 8; i++) {
				px[2 * i] = p[i] & 15;
				px[2 * i + 1] = p[i] >> 4;
			}
		else
			for (int i = 0; i < 8; i++) {
				px[15 - 2 * i] = p[i] & 15;
				px[14 - 2 * i] = p[i] >> 4;
			}
	}
}

// a pixel of tile_row
static inline uint8_t tile_pix(int which, uint32_t e, int fy, int fx)
{
	const uint8_t *gfx = which ? s_t1 : s_t0;
	const uint32_t gsize = which ? s_t1_size : s_t0_size;
	uint32_t code = e & 0x001fffff;
	const int row = (e >> 31) & 1 ? 15 - fy : fy, col = (e >> 30) & 1 ? 15 - fx : fx;
	if (!v3_depth(which))
		return gfx[rbx_wrap(code, gsize / 256) * 256 + (uint32_t)(row * 16 + col)];
	const uint8_t v = gfx[rbx_wrap(code, gsize / 128) * 128 + (uint32_t)(row * 8 + (col >> 1))];
	return (col & 1) ? v >> 4 : v & 15;
}

static void draw_layer_line(int which, int y, uint16_t *pen, uint8_t *flg)
{
	const uint32_t *regs = s_snap->v3 + (which ? 0x34 : 0x10) / 4;
	if (!s_snap->alt_bg || !(regs[0] & 1)) {
		memset(pen, 0, VIS_W * 2);
		memset(flg, 0, VIS_W);
		return;
	}
	const int wrap = !((regs[0] >> 2) & 1);
	const uint32_t startx = regs[0x0c / 4] << 8, starty = regs[0x10 / 4] << 8;
	uint32_t incxx = regs[0x14 / 4] & 0x7ffff;
	incxx = (incxx ^ 0x40000) - 0x40000;
	uint32_t incyy = regs[0x20 / 4] & 0x7ffff;
	incyy = (incyy ^ 0x40000) - 0x40000;
	incxx <<= 8;
	incyy <<= 8;
	const uint32_t incxy = regs[0x18 / 4] << 8, incyx = regs[0x1c / 4] << 8;
	const int colscroll = (int)((s_snap->v3[0x0c / 4] >> (which ? 9 : 1)) & 1);
	const uint32_t *scroll = s_snap->slc + (which << 10);
	const uint32_t *map = s_snap->tmap + (which << 12);
	uint32_t cx = startx + (uint32_t)y * incyx, cy = starty + (uint32_t)y * incyy;
	const uint32_t lim = 1024u << 16;
	// unzoomed lines (x step +-1 pixel, y fixed): whole tile spans (results as the general path below)
	const int dir = incxx == 0x10000 ? 1 : incxx == 0xffff0000u ? -1 : 0;
	if (dir && incxy == 0 &&
	    (wrap || (cx < lim && (dir > 0 ? cx <= lim - (VIS_W << 16) : cx >= (uint32_t)(VIS_W - 1) << 16)))) {
		if (!wrap && cy >= lim) {
			memset(pen, 0, VIS_W * 2);
			memset(flg, 0, VIS_W);
			return;
		}
		const uint32_t srcy = cy >> 16;
		uint8_t r[16];
		if (!colscroll) {   // (line scroll: one scroll value for the line)
			const int py = (int)(srcy & 1023);
			int px = (int)(((cx >> 16) - scroll[srcy & 0x3ff]) & 1023);
			for (int x = 0; x < VIS_W;) {
				const int fx = px & 15;
				int n = dir > 0 ? 16 - fx : fx + 1;
				if (n > VIS_W - x)
					n = VIS_W - x;
				const uint32_t e = map[(py >> 4) * 64 + (px >> 4)];
				tile_row(which, e, py & 15, r);
				const uint16_t base = (uint16_t)(0x4000 + ((e >> 24) & 0x3f) * 256);
				const uint8_t cat = (uint8_t)((e >> 21) & 7);
				if (dir > 0)
					for (int i = 0; i < n; i++)
						pen[x + i] = (uint16_t)(base + r[fx + i]);
				else
					for (int i = 0; i < n; i++)
						pen[x + i] = (uint16_t)(base + r[fx - i]);
				memset(flg + x, cat, (size_t)n);
				x += n;
				px = (px + dir * n) & 1023;
			}
			return;
		}
		// (column scroll: a span of one tile column whose scroll values are all the same is one tile row)
		int px = (int)((cx >> 16) & 1023);
		for (int x = 0; x < VIS_W;) {
			const int fx = px & 15;
			int n = dir > 0 ? 16 - fx : fx + 1;
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t s0 = scroll[px];
			int same = 1;
			for (int i = 1; i < n; i++)
				same &= scroll[px + dir * i] == s0;
			if (same) {
				const int py = (int)((srcy - s0) & 1023);
				const uint32_t e = map[(py >> 4) * 64 + (px >> 4)];
				tile_row(which, e, py & 15, r);
				const uint16_t base = (uint16_t)(0x4000 + ((e >> 24) & 0x3f) * 256);
				const uint8_t cat = (uint8_t)((e >> 21) & 7);
				if (dir > 0)
					for (int i = 0; i < n; i++)
						pen[x + i] = (uint16_t)(base + r[fx + i]);
				else
					for (int i = 0; i < n; i++)
						pen[x + i] = (uint16_t)(base + r[fx - i]);
				memset(flg + x, cat, (size_t)n);
			} else
				for (int i = 0; i < n; i++) {
					const int c = px + dir * i;
					const int py = (int)((srcy - scroll[c]) & 1023);
					const uint32_t e = map[(py >> 4) * 64 + (c >> 4)];
					pen[x + i] = (uint16_t)(0x4000 + ((e >> 24) & 0x3f) * 256 + tile_pix(which, e, py & 15, c & 15));
					flg[x + i] = (uint8_t)((e >> 21) & 7);
				}
			x += n;
			px = (px + dir * n) & 1023;
		}
		return;
	}
	const uint8_t *gfx = which ? s_t1 : s_t0;
	const uint32_t gsize = which ? s_t1_size : s_t0_size;
	const int depth = v3_depth(which);
	// turned a quarter (the vertical games, sengekis: x steps the source y by +-1 pixel, the source x fixed) with line
	// scroll: a span within one tile row whose scroll values are all the same is one column of one tile (the results as
	// the general path below)
	if (incxx == 0 && (incxy == 0x10000u || incxy == 0xffff0000u) && !colscroll) {
		if (!wrap && cx >= lim) {
			memset(pen, 0, VIS_W * 2);
			memset(flg, 0, VIS_W);
			return;
		}
		const int dy = incxy == 0x10000u ? 1 : -1;
		const uint32_t srcx = cx >> 16;
		for (int x = 0; x < VIS_W;) {
			const uint32_t srcy = cy >> 16;
			const int py = (int)(srcy & 1023);
			int n = dy > 0 ? 16 - (py & 15) : (py & 15) + 1;
			if (n > VIS_W - x)
				n = VIS_W - x;
			const uint32_t cyl = cy + (uint32_t)(n - 1) * incxy;
			int same = wrap || (cy < lim && cyl < lim);
			const uint32_t s0 = scroll[py];
			for (int i = 1; same && i < n; i++)
				same = scroll[py + dy * i] == s0;
			if (same) {
				const int px = (int)((srcx - s0) & 1023);
				const uint32_t e = map[(py >> 4) * 64 + (px >> 4)];
				const uint32_t code = e & 0x001fffff;
				const int fxm = (e >> 30) & 1 ? 15 : 0, fym = (e >> 31) & 1 ? 15 : 0, col = (px & 15) ^ fxm;
				const uint16_t base = (uint16_t)(0x4000 + ((e >> 24) & 0x3f) * 256);
				if (!depth) {
					const uint8_t *tp = gfx + rbx_wrap(code, gsize / 256) * 256 + col;
					for (int i = 0; i < n; i++)
						pen[x + i] = (uint16_t)(base + tp[(((py + dy * i) & 15) ^ fym) * 16]);
				} else {
					const uint8_t *tp = gfx + rbx_wrap(code, gsize / 128) * 128 + (col >> 1);
					const int sh = (col & 1) * 4;
					for (int i = 0; i < n; i++)
						pen[x + i] = (uint16_t)(base + ((tp[(((py + dy * i) & 15) ^ fym) * 8] >> sh) & 15));
				}
				memset(flg + x, (int)((e >> 21) & 7), (size_t)n);
			} else
				for (int i = 0; i < n; i++) {
					const uint32_t c = cy + (uint32_t)i * incxy;
					if (!wrap && c >= lim) {
						pen[x + i] = 0;
						flg[x + i] = 0;
						continue;
					}
					const uint32_t sy = c >> 16;
					const int qy = (int)(sy & 1023), qx = (int)((srcx - scroll[sy & 0x3ff]) & 1023);
					const uint32_t e = map[(qy >> 4) * 64 + (qx >> 4)];
					pen[x + i] = (uint16_t)(0x4000 + ((e >> 24) & 0x3f) * 256 + tile_pix(which, e, qy & 15, qx & 15));
					flg[x + i] = (uint8_t)((e >> 21) & 7);
				}
			x += n;
			cy += (uint32_t)n * incxy;
		}
		return;
	}
	// (zoomed or rotated: a pixel at a time, read straight from its tile's graphics; the tile entry looked at again only
	// when the tile changes. As tile_row / tile_pix give it)
	int lt = -1;
	const uint8_t *tp = gfx;
	int fxm = 0, fym = 0;   // (15 for a flipped tile)
	uint16_t base = 0;
	uint8_t cat = 0;
	for (int x = 0; x < VIS_W; x++, cx += incxx, cy += incxy) {
		if (!wrap && !(cx < lim && cy < lim)) {
			pen[x] = 0;
			flg[x] = 0;
			continue;
		}
		const uint32_t srcx = cx >> 16, srcy = cy >> 16;
		int px, py;
		if (colscroll) {
			py = (int)((srcy - scroll[srcx & 0x3ff]) & 1023);
			px = (int)(srcx & 1023);
		} else {
			py = (int)(srcy & 1023);
			px = (int)((srcx - scroll[srcy & 0x3ff]) & 1023);
		}
		const int t = (py >> 4) * 64 + (px >> 4);
		if (t != lt) {
			lt = t;
			const uint32_t e = map[t];
			const uint32_t code = e & 0x001fffff;
			fxm = (e >> 30) & 1 ? 15 : 0;
			fym = (e >> 31) & 1 ? 15 : 0;
			tp = depth ? gfx + rbx_wrap(code, gsize / 128) * 128 : gfx + rbx_wrap(code, gsize / 256) * 256;
			base = (uint16_t)(0x4000 + ((e >> 24) & 0x3f) * 256);
			cat = (uint8_t)((e >> 21) & 7);
		}
		const int row = (py & 15) ^ fym, col = (px & 15) ^ fxm;
		uint8_t v;
		if (!depth)
			v = tp[row * 16 + col];
		else {
			v = tp[row * 8 + (col >> 1)];
			v = (col & 1) ? v >> 4 : v & 15;
		}
		pen[x] = (uint16_t)(base + v);
		flg[x] = cat;
	}
}

// a line mixed: RGB565 into o565 (the Vita's output) or 0xRRGGBB into d
static inline __attribute__((always_inline)) void draw_line(int y, uint32_t *d, uint16_t *o565)
{
	uint16_t lo[VIS_W], hi[VIS_W];
	uint8_t flo[VIS_W], fhi[VIS_W];
	draw_layer_line(1, y, lo, flo);
	draw_layer_line(0, y, hi, fhi);
	const int pri_a = (int)((s_snap->v3[0x10 / 4] >> 1) & 1), pri_b = (int)((s_snap->v3[0x34 / 4] >> 1) & 1);
	const uint16_t *spr = s_bp->sprbmp[s_snap->sprbuf] + y * VIS_W;
	const uint32_t *clut = s_snap->pens;
	const uint16_t *p565 = s_snap->p565;
	const int alt_spr = s_snap->alt_spr;
	const uint32_t tr_r = s_snap->tr_r, tr_g = s_snap->tr_g, tr_b = s_snap->tr_b;
	// the layers (the pen and priority under the sprites kept in lo / flo), then the sprite pixels over them
	for (int x = 0; x < VIS_W; x++) {
		const uint16_t pendata = lo[x] & 0x7fff, pendata2 = hi[x] & 0x7fff;
		const int pri = ((flo[x] & 7) << 1) | pri_b;
		const int pri2 = ((fhi[x] & 7) << 1) | pri_a;
		uint16_t bgpen;
		int bgpri;
		if (pri <= pri2) {
			if (pendata2 & 0xff) { bgpen = pendata2; bgpri = pri2; }
			else if (pendata & 0xff) { bgpen = pendata; bgpri = pri; }
			else { bgpen = pendata2; bgpri = 0; }
		} else {
			if (pendata & 0xff) { bgpen = pendata; bgpri = pri; }
			else if (pendata2 & 0xff) { bgpen = pendata2; bgpri = pri2; }
			else { bgpen = 0; bgpri = 0; }
		}
		lo[x] = bgpen;
		flo[x] = (uint8_t)bgpri;
		if (o565)
			o565[x] = p565[bgpen];
		else
			d[x] = clut[bgpen] & 0xffffff;
	}
	if (!alt_spr)
		return;
	for (int x = 0; x < VIS_W; x++) {
		const uint16_t sp = spr[x];
		if (!(sp & 0xff) || (int)(((sp & 0xc000) >> 12) + 3) <= flo[x])
			continue;
		uint32_t c = clut[sp & 0x3fff];
		if (o565 && !(c & 0x80000000u)) {
			o565[x] = p565[sp & 0x3fff];
			continue;
		}
		if (c & 0x80000000u) {   // (additive: the channels scaled by the transparency registers, MAME's order)
			const uint32_t s = clut[lo[x]];
			uint32_t lo8 = (s & 0xff) + (((c & 0xff) * tr_r) >> 8);
			uint32_t mid = ((s >> 8) & 0xff) + ((((c >> 8) & 0xff) * tr_g) >> 8);
			uint32_t hi8 = ((s >> 16) & 0xff) + ((((c >> 16) & 0xff) * tr_b) >> 8);
			if (lo8 > 255) lo8 = 255;
			if (mid > 255) mid = 255;
			if (hi8 > 255) hi8 = 255;
			c = lo8 | mid << 8 | hi8 << 16;
		}
		if (o565)
			o565[x] = (uint16_t)((c >> 8 & 0xf800) | (c >> 5 & 0x07e0) | (c >> 3 & 0x001f));
		else
			d[x] = c & 0xffffff;
	}
}

#define BANDS 8
static void skns_band(int band)
{
	const int r0 = VIS_H * band / BANDS, r1 = VIS_H * (band + 1) / BANDS;
	for (int y = r0; y < r1; y++) {
		uint32_t d[VIS_W];
		uint8_t *o = (uint8_t *)rbx_video.out + (size_t)y * rbx_video.out_pitch;
		if (s_565) {
			draw_line(y, NULL, (uint16_t *)o);
			continue;
		}
		draw_line(y, d, NULL);
		if (rbx_video.out_bpp == 4)
			for (int x = 0; x < VIS_W; x++)
				((uint32_t *)o)[x] = rbx_video.out_color((int)(d[x] >> 16) & 0xff, (int)(d[x] >> 8) & 0xff, (int)d[x] & 0xff);
		else
			for (int x = 0; x < VIS_W; x++)
				((uint16_t *)o)[x] = (uint16_t)rbx_video.out_color((int)(d[x] >> 16) & 0xff, (int)(d[x] >> 8) & 0xff, (int)d[x] & 0xff);
	}
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, skns_band };
static int skns_help(int helper) { return decoband_help(&s_bands, helper); }

static void skns_render(void)
{
	if (!rbx_video.out)
		return;
	s_565 = rbx_video.out_bpp == 2 && rbx_video.out_color(0xff, 0, 0) == 0xf800 && rbx_video.out_color(0, 0xff, 0) == 0x07e0 &&
	        rbx_video.out_color(0, 0, 0xff) == 0x001f && rbx_video.out_color(0x84, 0x82, 0x21) == 0x8404;
	decoband_run(&s_bands);
	rbx_video.out_done = 1;
}

// the RAM tiles (v3t_w: the first 0x40000 bytes of tiles1, big-endian bytes of the words)
static void v3t_copy(void)
{
	if (s_t1_size < 0x40000)
		return;
	for (int pg = 0; pg < 64; pg++) {
		if (!b.v3t_dirty[pg])
			continue;
		b.v3t_dirty[pg] = 0;
		const uint32_t *s = b.v3t + pg * 1024;
		uint8_t *d = s_t1 + pg * 4096;
		for (int i = 0; i < 1024; i++) {
			const uint32_t v = s[i];
			d[4 * i + 0] = (uint8_t)(v >> 24);
			d[4 * i + 1] = (uint8_t)(v >> 16);
			d[4 * i + 2] = (uint8_t)(v >> 8);
			d[4 * i + 3] = (uint8_t)v;
		}
	}
}

// vblank: the screen (MAME's screen_update) from now, then the sprites drawn for the next frame (screen_vblank)
static void vblank(void)
{
	rbx_video_wait_idle();
	palette_update();
	v3t_copy();
	memcpy(s_snap->tmap, b.tmap, sizeof(b.tmap));
	memcpy(s_snap->slc, b.slc, sizeof(b.slc));
	memcpy(s_snap->v3, b.v3, sizeof(s_snap->v3));
	if (s_pens_dirty) {
		memcpy(s_snap->pens, b.pens, sizeof(b.pens));
		for (int i = 0; i < 0x8000; i++) {
			const uint32_t c = b.pens[i];
			s_snap->p565[i] = (uint16_t)((c >> 8 & 0xf800) | (c >> 5 & 0x07e0) | (c >> 3 & 0x001f));
		}
		s_pens_dirty = 0;
	}
	s_snap->tr_r = b.bright_spc_r_trans;
	s_snap->tr_g = b.bright_spc_g_trans;
	s_snap->tr_b = b.bright_spc_b_trans;
	s_snap->alt_bg = b.alt_enable_background;
	s_snap->alt_spr = b.alt_enable_sprites;
	s_snap->sprbuf = b.sprbuf;
	rbx_video_frame_done();
	const unsigned pp = rbx_prof_enter(RBX_PA_DRV + 1);
	draw_sprites();
	rbx_prof_leave(pp);
}

// ---- frame ----
static void run_to(int64_t t)
{
	while (b.now < t) {
		int64_t end = t;
		for (int i = 0; i < 3; i++) {
			if (b.tnext[i] <= b.now) {
				sh2_set_irq_line(&s_cpu, k_tirq[i], SH2_HOLD);
				b.tnext[i] += k_period[i];
			}
			if (b.tnext[i] < end)
				end = b.tnext[i];
		}
		const int64_t c = end >> 16;
		if (c > b.cpu_req) {
			rbx_prof_set(RBX_PA_DRV);
			sh2_execute(&s_cpu, (int)(c - b.cpu_req));
			b.cpu_req = c;
		}
		b.now = end;
	}
}

static void skns_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const int64_t start = b.now;
	for (int line = 0; line < LINES; line++) {
		run_to(start + line * LINE_Q);
		if (!(line & 3))
			sh2_idle_learn(&s_idle, &s_cpu);
		if (line == 0)
			sh2_set_irq_line(&s_cpu, 1, SH2_HOLD);
		else if (line == VIS_H) {
			vblank();
			sh2_set_irq_line(&s_cpu, 5, SH2_HOLD);
		}
	}
	run_to(start + LINES * LINE_Q);
	rbx_prof_set(RBX_PA_DRV + 2);
	ymz_sync();
	for (int i = 0; i < s_n; i++)
		rbx_audio_put_stereo(s_l[i], s_r[i]);
	s_n = 0;
}

static void skns_reset(void)
{
	rbx_video_wait_idle();
	uint32_t nv[0x2000 / 4];
	memcpy(nv, b.nvram, sizeof(nv));
	memset(s_bp, 0, offsetof(struct skns_state, state_end));
	memcpy(b.nvram, nv, sizeof(nv));
	memset(b.pens, 0, sizeof(b.pens));
	s_pens_dirty = 1;
	b.rng = 0x9d14abd7;
	b.hit.disconnect = s_region != 'A';
	b.use_spc_bright = b.use_v3_bright = 1;
	b.alt_enable_background = b.alt_enable_sprites = 1;
	b.rtc_reg[1] = 0x06;   // (msm6242 device_start)
	b.rtc_reg[2] = 0x04;
	if (s_t1_size >= 0x40000)
		memset(s_t1, 0, 0x40000);   // (the RAM tiles)
	map_mem();
	sh2_reset(&s_cpu);
	sh2_idle_reset(&s_idle, &s_cpu, s_noidle);
	s_idle.poll = 1;
	ymz280b_reset(&s_ymz);
	s_n = 0;
}

static int skns_supported(const char *machine)
{
	return !strncmp(machine, "skns", 4) && strcmp(machine, "sknsk:puzzloopu_bl") != 0;
}

static void nv_save(void)
{
	if (!s_nv_path[0] || !s_bp)
		return;
	uint8_t buf[0x2000];
	for (int i = 0; i < 0x2000 / 4; i++) {
		const uint32_t v = b.nvram[i];
		buf[4 * i] = (uint8_t)(v >> 24);
		buf[4 * i + 1] = (uint8_t)(v >> 16);
		buf[4 * i + 2] = (uint8_t)(v >> 8);
		buf[4 * i + 3] = (uint8_t)v;
	}
	rbx_file_put_now(s_nv_path, buf, sizeof(buf));
}

static void skns_exit(void)
{
	rbx_video_wait_idle();
	nv_save();
	sh2_release();
	free(s_snap);
	s_snap = NULL;
	free(s_l);
	s_l = NULL;
	free(s_r);
	s_r = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int skns_init(const rbx_game *g)
{
	if (!skns_supported(g->machine) || !g->regions || !strcmp(g->set, "puzzloopkbl")) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_bp = (struct skns_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_bp || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		skns_exit();
		return -1;
	}
	s_bios = rbx_region("maincpu", &s_bios_size);
	s_game = rbx_region("game", &s_game_size);
	s_spr = rbx_region("spritegen", &s_spr_size);
	s_t0 = rbx_region("tiles0", &s_t0_size);
	s_t1 = rbx_region("tiles1", &s_t1_size);
	s_ymzrom = rbx_region("ymz", &s_ymz_size);
	if (!s_bios || !s_game || !s_spr || !s_t0 || !s_t1 || !s_ymzrom || s_bios_size < 0x80000 || (s_spr_size & (s_spr_size - 1))) {
		rbx_fail("%s: ROM regions missing", g->set);
		skns_exit();
		return -1;
	}
	s_spr_mask = s_spr_size - 1;
	sh2_swap32(s_bios, s_bios_size & ~3u);
	sh2_swap32(s_game, s_game_size & ~3u);
	// the machine (sknsj ...: the region) and the init (game speedups, sprite offsets)
	s_region = 0;
	if (g->machine[4] && g->machine[4] != ':')
		s_region = (char)(g->machine[4] - 'a' + 'A');
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	static const struct { const char *name; int kx, ky; uint32_t addr, pc; } k_init[] = {
		{ "galpani4", -5, -1, 0, 0 }, { "galpanis", -5, -1, 0, 0 },
		{ "cyvern", 0, 2, 0x604d3c8, 0x402ebd2 }, { "galpans2", -1, -1, 0x60fb6bc, 0x4049ae2 },
		{ "gutsn", 0, 0, 0x600c780, 0x402206e }, { "panicstr", -1, -1, 0x60f19e4, 0x404e68a },
		{ "senknow", 1, 1, 0x60000dc, 0x4017dce }, { "puzzloope", -9, -1, 0x6081d38, 0x401da14 },
		{ "puzzloopj", -9, -1, 0x6086714, 0x401dca0 }, { "puzzloopa", -9, -1, 0x6085bcc, 0x401d9d4 },
		{ "puzzloopu", -9, -1, 0x6085cec, 0x401dab0 }, { "jjparads", 5, 1, 0x6000994, 0x4015e84 },
		{ "jjparad2", 5, 1, 0x6000984, 0x401620a }, { "ryouran", 5, 1, 0x6000a14, 0x40182ce },
		{ "teljan", 5, 1, 0x6002fb4, 0x401ba32 }, { "sengekis", -192, -272, 0x60b74bc, 0x60006ec },
		{ "sengekij", -192, -272, 0x60b7380, 0x60006ec }, { "sarukani", -1, -1, 0, 0 },
		{ "galpans3", -1, -1, 0, 0 },
	};
	s_kludge_x = s_kludge_y = 0;
	s_speed_addr = s_speed_pc = 0;
	s_speed_gutsn = 0;
	for (size_t i = 0; i < sizeof(k_init) / sizeof(k_init[0]); i++)
		if (!strcmp(init, k_init[i].name)) {
			s_kludge_x = k_init[i].kx * 64;
			s_kludge_y = k_init[i].ky * 64;
			s_speed_addr = k_init[i].addr;
			s_speed_pc = k_init[i].pc;
			s_speed_gutsn = !strcmp(init, "gutsn");
		}
	s_noidle = getenv("RBX_SKNS_NOIDLE") != NULL;
	if (s_noidle)
		s_speed_addr = s_speed_pc = 0;
	s_speed_io = !getenv("RBX_SKNS_NOIDLE") && (!strcmp(g->set, "vblokbrk") || !strcmp(g->set, "sarukani"));
	s_port_in0 = rbx_port_find("400000");
	s_port_in4 = rbx_port_find("400004");
	s_port_inc = rbx_port_find("40000c");
	static const char *const pads[4] = { "PADDLE.A", "PADDLE.B", "PADDLE.C", "PADDLE.D" };
	for (int i = 0; i < 4; i++)
		s_port_pad[i] = rbx_port_find(pads[i]);
	// backup RAM (MAME nvram DEFAULT_ALL_1), kept as big-endian bytes
	memset(b.nvram, 0xff, sizeof(b.nvram));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				uint8_t buf[0x2000];
				if (fread(buf, 1, sizeof(buf), f) == sizeof(buf))
					for (int i = 0; i < 0x2000 / 4; i++)
						b.nvram[i] = (uint32_t)buf[4 * i] << 24 | (uint32_t)buf[4 * i + 1] << 16 |
						             (uint32_t)buf[4 * i + 2] << 8 | buf[4 * i + 3];
				fclose(f);
			}
		}
	}
	sh2_init(&s_cpu);
	s_cpu.read8 = r8;
	s_cpu.read16 = r16;
	s_cpu.read32 = r32;
	s_cpu.write8 = w8;
	s_cpu.write16 = w16;
	s_cpu.write32 = w32;
	ymz280b_init(&s_ymz, YMZ_HZ, s_ymzrom, s_ymz_size, NULL, NULL);
	s_cap = (int)(ymz280b_rate(&s_ymz) / 40) + 64;
	s_l = (int32_t *)calloc((size_t)s_cap, sizeof(int32_t));
	s_r = (int32_t *)calloc((size_t)s_cap, sizeof(int32_t));
	s_n = 0;
	if (!s_l || !s_r || rbx_audio_setup_stereo(ymz280b_rate(&s_ymz)) || rbx_video_setup(VIS_W, VIS_H, 1)) {
		rbx_fail("%s: out of memory", g->set);
		skns_exit();
		return -1;
	}
	static const char *const prof_names[3] = { "skns cpu", "skns sprites", "skns ymz" };
	rbx_prof_name(RBX_PA_DRV, prof_names, 3);
	skns_reset();
	return 0;
}

static int skns_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "sh2", &s_cpu, SH2_STATE_SIZE);
	rc |= rbx_state_io(ctx, "skns", s_bp, (uint32_t)offsetof(struct skns_state, state_end));
	rc |= rbx_state_io(ctx, "ymz", &s_ymz, YMZ280B_STATE_SIZE);
	if (!rc && load) {
		sh2_post_load(&s_cpu);
		for (uint32_t i = 0; i < 0x8000; i++)
			pen_set(i);
		if (s_t1_size >= 0x40000) {
			memset(b.v3t_dirty, 1, sizeof(b.v3t_dirty));
			v3t_copy();
		}
	}
	return rc ? -1 : 0;
}

static int skns_save(void *ctx) { return skns_state(ctx, 0); }
static int skns_load(void *ctx) { return skns_state(ctx, 1); }

const rbx_driver rbx_drv_suprnova = { "Kaneko Super Nova System", skns_init, skns_exit, skns_reset, skns_frame, skns_save,
                                      skns_load, skns_supported, skns_render, skns_help };
