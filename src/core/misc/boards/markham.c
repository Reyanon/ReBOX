/*  Sun Electronics Markham / Strength & Skill hardware (Markham, Strength & Skill, The Guiness, BanBam, Pettan Pyuu).
    Ported from MAME 0.289 src/mame/sunelectronics/markham.cpp (BSD-3-Clause, copyright-holders: Uki).
    Two Z80 at 4 MHz sharing 2 KB of RAM (MAME's quantum: 128 cycles), a 32 x 32 column-scanned tilemap of 8 x 8 tiles
    with per-row scroll (Strength & Skill: chosen by a scroll PROM), 3-bit 16 x 16 sprites, PROM palette (256 colours,
    1024 pens by lookup), two SN76496. Markham: both CPUs' IRQ 0 at vblank; Strength & Skill: the main CPU's IRQ 0 at
    lines 109 and 240 (the source readable at d800), the sub CPU's at 118 Hz.
    BanBam / Pettan Pyuu: the SUN 8212 MCU simulated as in MAME (MACHINE_UNEMULATED_PROTECTION there too).
    Ikki / Farmers Rebellion: from MAME 0.289 src/mame/sunelectronics/ikki.cpp (BSD-3-Clause, copyright-holders: Uki),
    the Strength & Skill board with the IRQ at lines 120 and 240 (the source at e000 bit 1), a perfect quantum, a
    column-scanned background whose scrolled columns a PROM picks (drawn tile by tile as MAME, the masking columns
    again over the sprites), 3-bit 16 x 32 sprites through a sprite bitmap with a punch-through pen.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 4000000
#define LINES 262
#define LINE_CYCLES 256          // (320 pixels at 5 MHz: 64 us at 4 MHz)
#define SLICE 128                // (MAME set_maximum_quantum: 8 MHz / 256)
#define FRAME_MHZ 59637          // (5 MHz / (320 x 262))
#define VBSTART 240
#define VIS_X0 8
#define VIS_W 240
#define VIS_Y0 16
#define VIS_H 224
#define NPENS 1024
#define SUB_HZ 118               // (2 * (PIXEL_CLOCK / HTOTAL / VTOTAL), integer division as in MAME)

enum { M_MARKHAM, M_STRNSKIL, M_BANBAM, M_IKKI, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "markham", "strnskil", "banbam", "ikki" };

static int s_m, s_slice;
static uint8_t *s_rom1, *s_rom2, *s_proms, *s_sprom, *s_prot, *s_vattr;
static uint32_t s_rom1_size, s_rom2_size, s_proms_size, s_sprom_size, s_prot_size, s_vattr_size;
static uint16_t *s_ik_spr;             // ikki: the sprite bitmap (VIS_W x VIS_H, calloc)
static uint16_t s_ik_ind[NPENS];       // ikki: pen -> indirect colour (0x100: the punch-through black)
static uint16_t s_ik_punch;
static uint8_t *s_chars, *s_sprites;   // (decoded: a byte a pixel)
static int s_port[5];                  // DSW1 DSW2 P1 P2 SYSTEM
static z80 s_cpu1, s_cpu2;
static const uint8_t *s_map1[256], *s_map2[256];
static sn76496_t s_sn[2];
static int32_t s_mix[2048];
static int s_mix_n;

static struct {
	uint8_t ram[0x800], share[0x800], vram[0x800], spr[0x800];
	uint8_t xscroll[2], flip, scroll_ctrl, irq_source;
	uint8_t packet[2], packet_pos, packet_reset;
	uint32_t rng;
	int irq1, irq2;
	int sl;                        // (the scanline about to run)
	uint64_t now;                  // (the CPUs' common cycle grid, rebased each frame)
	uint64_t sub_next;             // (the sub CPU's periodic IRQ, in cycles x SUB_HZ)
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t vram[0x800], spr[0x800];
	uint8_t xscroll[2], flip, scroll_ctrl;
} *s_snap;

static uint8_t mk_rand(void)   // running_machine::rand
{
	t->rng = 1664525u * t->rng + 1013904223u;
	return (uint8_t)((t->rng >> 16) | (t->rng << 16));
}

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff; }

static uint8_t banbam_protection_r(void)
{
	const uint8_t init = t->packet[0] & 0x0f;
	uint8_t comm = t->packet[1] & 0xf0, arg = t->packet[1] & 0x0f;
	if (t->packet_reset)
		return 0xa5;
	if (init == 0x08 || init == 0x05) {
		switch (comm) {
		case 0x30: { const uint32_t o = 0x799 + arg * 4u; arg = o < s_prot_size ? s_prot[o] : 0; break; }
		case 0x40: { const uint32_t o = 0x7c5 + arg * 4u; arg = o < s_prot_size ? s_prot[o] : 0; break; }
		case 0x60: arg = mk_rand(); break;
		case 0x70: arg++; break;
		case 0xb0: arg = (uint8_t)(arg + 3); break;
		default: arg = 0; break;
		}
		arg &= 0x0f;
	} else {
		comm = 0xf0;
		arg = 0x0f;
	}
	return comm | arg;
}

static void banbam_protection_w(uint8_t v)
{
	t->packet_reset = t->packet_pos ? 0 : 1;
	t->packet[t->packet_pos] = v;
	t->packet_pos = t->packet_pos ? 0 : 1;
}

static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the main CPU ----
static uint8_t cpu1_read(void *u, uint16_t a)
{
	(void)u;
	const uint32_t romend = s_m == M_MARKHAM ? 0x6000 : 0xa000;
	if (a < romend) return a < s_rom1_size ? s_rom1[a] : 0;
	if (a >= 0xc000 && a < 0xc800) return t->ram[a & 0x7ff];
	if (a >= 0xd000 && a < 0xd800) return t->vram[a & 0x7ff];
	if (s_m == M_MARKHAM) {
		if (a >= 0xc800 && a < 0xd000) return t->spr[a & 0x7ff];
		if (a >= 0xd800 && a < 0xe000) return t->share[a & 0x7ff];
		switch (a) {
		case 0xe000: return port(1);
		case 0xe001: return port(0);
		case 0xe002: return port(2);
		case 0xe003: return port(3);
		case 0xe005: return port(4);
		default: return 0;
		}
	}
	if (a >= 0xc800 && a < 0xd000) return t->share[a & 0x7ff];
	if (s_m == M_IKKI) {
		switch (a) {
		case 0xe000: return (uint8_t)(t->irq_source << 1);
		case 0xe001: return port(0);
		case 0xe002: return port(1);
		case 0xe003: return port(4);
		case 0xe004: return port(2);
		case 0xe005: return port(3);
		default: return 0;
		}
	}
	switch (a) {
	case 0xd800: return t->irq_source;
	case 0xd801: return port(0);
	case 0xd802: return port(1);
	case 0xd803: return port(4);
	case 0xd804: return port(2);
	case 0xd805: return port(3);
	case 0xd806: return s_m == M_BANBAM ? banbam_protection_r() : 0;
	default: return 0;
	}
}

static void cpu1_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) t->ram[a & 0x7ff] = v;
	else if (a >= 0xd000 && a < 0xd800) t->vram[a & 0x7ff] = v;
	else if (s_m == M_MARKHAM) {
		if (a >= 0xc800 && a < 0xd000) t->spr[a & 0x7ff] = v;
		else if (a >= 0xd800 && a < 0xe000) t->share[a & 0x7ff] = v;
		else if (a == 0xe00c || a == 0xe00d) t->xscroll[a & 1] = v;
		else if (a == 0xe00e) t->flip = v & 1;
	} else if (s_m == M_IKKI) {
		if (a >= 0xc800 && a < 0xd000) t->share[a & 0x7ff] = v;
		else if (a == 0xe008) t->flip = (v >> 2) & 1;   // scrn_ctrl_w
		else if (a == 0xe00a || a == 0xe00b) t->xscroll[a & 1] = v;
	} else {
		if (a >= 0xc800 && a < 0xd000) t->share[a & 0x7ff] = v;
		else if (a == 0xd808) {   // strnskil_master_output_w
			t->scroll_ctrl = v >> 5;
			t->flip = (v >> 3) & 1;
		} else if (a == 0xd80a || a == 0xd80b) t->xscroll[a & 1] = v;
		else if (a == 0xd80d && s_m == M_BANBAM) banbam_protection_w(v);
	}
}

// ---- the sub CPU ----
static uint8_t cpu2_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000) return a < s_rom2_size ? s_rom2[a] : 0;
	if (s_m == M_MARKHAM) {
		if (a >= 0x8000 && a < 0x8800) return t->share[a & 0x7ff];
	} else {
		if (a >= 0xc000 && a < 0xc800) return t->spr[a & 0x7ff];
		if (a >= 0xc800 && a < 0xd000) return t->share[a & 0x7ff];
	}
	return 0;
}

static void cpu2_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_MARKHAM) {
		if (a >= 0x8000 && a < 0x8800) t->share[a & 0x7ff] = v;
		else if (a == 0xc000) sn76496_write(&s_sn[0], v);
		else if (a == 0xc001) sn76496_write(&s_sn[1], v);
	} else {
		if (a >= 0xc000 && a < 0xc800) t->spr[a & 0x7ff] = v;
		else if (a >= 0xc800 && a < 0xd000) t->share[a & 0x7ff] = v;
		else if (a == 0xd801) sn76496_write(&s_sn[0], v);
		else if (a == 0xd802) sn76496_write(&s_sn[1], v);
	}
}

static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = z_in;
	z->port_out = z_out;
	z->read_map = map;
	z->int_data = 0xff;
}

// ---- video ----
static void decode_ikki(void)
{
	uint32_t nt = 0, ns = 0;
	const uint8_t *gt = rbx_region("tiles", &nt), *gs = rbx_region("sprites", &ns);
	for (int c = 0; c < 2048; c++)   // charlayout: planes 0, 0x4000, 0x8000 (the first the high bit), x bit 0 first
		for (int y = 0; y < 8; y++) {
			const uint32_t o = (uint32_t)c * 8 + y;
			for (int x = 0; x < 8; x++) {
				uint8_t p = 0;
				if (gt && o + 0x8000 < nt)
					p = (uint8_t)((((gt[o] >> x) & 1) << 2) | (((gt[o + 0x4000] >> x) & 1) << 1) | ((gt[o + 0x8000] >> x) & 1));
				s_chars[c * 64 + y * 8 + x] = p;
			}
		}
	for (int c = 0; c < 256; c++)    // spritelayout 16 x 32: right half 16 bytes on, rows 16..31 32 bytes on
		for (int y = 0; y < 32; y++)
			for (int x = 0; x < 16; x++) {
				const uint32_t o = (uint32_t)c * 64 + (x >= 8 ? 16 : 0) + (y < 16 ? y : y + 16);
				const int b = x & 7;
				uint8_t p = 0;
				if (gs && o + 0x8000 < ns)
					p = (uint8_t)((((gs[o] >> b) & 1) << 2) | (((gs[o + 0x4000] >> b) & 1) << 1) | ((gs[o + 0x8000] >> b) & 1));
				s_sprites[c * 512 + y * 16 + x] = p;
			}
	// ikki_state::palette: the sprites' lookup (inverted; a pen 7 of colour 0 is the punch-through), the tiles'
	const uint8_t *ct = s_proms + 0x300;
	s_ik_punch = 0;
	for (int i = 0; i < 0x200; i++) {
		uint16_t e = (uint16_t)(ct[i] ^ 0xff);
		if ((i & 7) == 7 && e == 0) {
			s_ik_punch = (uint16_t)i;
			e = 0x100;
		}
		s_ik_ind[i] = e;
	}
	for (int i = 0x200; i < 0x400; i++)
		s_ik_ind[i] = ct[i];
}

static void decode_gfx(void)
{
	if (s_m == M_IKKI) {
		decode_ikki();
		return;
	}
	uint32_t n1 = 0, n2 = 0;
	const uint8_t *g1 = rbx_region("gfx1", &n1), *g2 = rbx_region("gfx2", &n2);
	for (int c = 0; c < 1024; c++)   // charlayout: planes 0, 0x2000, 0x4000 (bit 2 first)
		for (int y = 0; y < 8; y++) {
			const uint32_t o = (uint32_t)c * 8 + y;
			for (int x = 0; x < 8; x++) {
				const int b = x;   // (xoffset 7..0: MAME bit 7 is the byte's bit 0)
				uint8_t p = 0;
				if (g2 && o + 0x4000 < n2)
					p = (uint8_t)((((g2[o] >> b) & 1) << 2) | (((g2[o + 0x2000] >> b) & 1) << 1) | ((g2[o + 0x4000] >> b) & 1));
				s_chars[c * 64 + y * 8 + x] = p;
			}
		}
	for (int c = 0; c < 256; c++)    // spritelayout: planes 0x4000, 0x2000, 0 (bit 2 first)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const uint32_t o = (uint32_t)c * 32 + (x >= 8 ? 16 : 0) + y;
				const int b = x & 7;
				uint8_t p = 0;
				if (g1 && o + 0x4000 < n1)
					p = (uint8_t)((((g1[o + 0x4000] >> b) & 1) << 2) | (((g1[o + 0x2000] >> b) & 1) << 1) | ((g1[o] >> b) & 1));
				s_sprites[c * 256 + y * 16 + x] = p;
			}
}

static const uint8_t pal4[16] = { 0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77,
                                  0x88, 0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff };

// one opaque 8 x 8 background tile at screen (x, y), clipped to the visible area (gfx_element::opaque)
static void ik_tile(int idx, int flip, int x, int y)
{
	const uint8_t attr = s_snap->vram[idx * 2];
	const int code = s_snap->vram[idx * 2 + 1] + ((attr & 0xe0) << 3);
	const uint16_t pen = (uint16_t)(512 + ((attr & 0x1f) | ((attr & 0x80) >> 2)) * 8);
	const uint8_t *g = s_chars + code * 64;
	for (int yy = 0; yy < 8; yy++) {
		const int dy = y + yy - VIS_Y0;
		if ((unsigned)dy >= VIS_H)
			continue;
		const uint8_t *r = g + (flip ? 7 - yy : yy) * 8;
		uint16_t *d = rbx_video.bitmap + dy * rbx_video.pitch;
		for (int xx = 0; xx < 8; xx++) {
			const int dx = x + xx - VIS_X0;
			if ((unsigned)dx < VIS_W)
				d[dx] = (uint16_t)(pen + r[flip ? 7 - xx : xx]);
		}
	}
}

static void ik_render(void)   // ikki_state::screen_update
{
	for (int i = 0; i < NPENS; i++) {
		const int c = s_ik_ind[i];
		rbx_video.palette[i] = c >= 0x100 ? 0 : ((uint32_t)pal4[s_proms[c] & 15] << 16) |
		                                        ((uint32_t)pal4[s_proms[0x100 | c] & 15] << 8) | pal4[s_proms[0x200 | c] & 15];
	}
	const int flip = s_snap->flip;
	// the background
	for (int offs = 0; offs < 0x400; offs++) {
		const int sx = offs >> 5, sy = offs & 31;
		int x = sx * 8, y = sy * 8;
		if (s_vattr[sx] == 0x02) {   // (the scroll area)
			x = sx * 8 - s_snap->xscroll[1];
			if (x < 0)
				x += 8 * 22;
			y = (sy * 8 + (uint8_t)~s_snap->xscroll[0]) & 0xff;
		}
		if (flip) {
			x = 248 - x;
			y = 248 - y;
		}
		ik_tile(offs, flip, x, y);
	}
	// the sprites into the sprite bitmap (the punch-through pen as its background), then its pens not 0x100 copied
	uint16_t *sb = s_ik_spr;
	for (int i = 0; i < VIS_W * VIS_H; i++)
		sb[i] = s_ik_punch;
	for (int offs = 0; offs < 0x800; offs += 4) {
		const uint8_t *sp = s_snap->spr + offs;
		const int code = (sp[2] & 0x80) | (sp[1] >> 1), color = sp[2] & 0x3f;
		int x = sp[3], y = sp[0];
		if (flip)
			x = 240 - x;
		else
			y = 224 - y;
		x &= 0xff;
		y &= 0xff;
		if (x > 248)
			x -= 256;
		if (y > 240)
			y -= 256;
		const uint8_t *g = s_sprites + code * 512;
		const uint16_t *ind = s_ik_ind + color * 8;
		for (int yy = 0; yy < 32; yy++) {
			const int dy = y + yy - VIS_Y0;
			if ((unsigned)dy >= VIS_H)
				continue;
			const uint8_t *r = g + (flip ? 31 - yy : yy) * 16;
			uint16_t *d = sb + dy * VIS_W;
			for (int xx = 0; xx < 16; xx++) {
				const int dx = x + xx - VIS_X0;
				if ((unsigned)dx >= VIS_W)
					continue;
				const uint8_t p = r[flip ? 15 - xx : xx];
				if (ind[p])   // (transmask: the pens whose indirect colour is 0)
					d[dx] = (uint16_t)(color * 8 + p);
			}
		}
	}
	for (int yy = 0; yy < VIS_H; yy++) {
		const uint16_t *s = sb + yy * VIS_W;
		uint16_t *d = rbx_video.bitmap + yy * rbx_video.pitch;
		for (int xx = 0; xx < VIS_W; xx++)
			if (s_ik_ind[s[xx]] != 0x100)
				d[xx] = s[xx];
	}
	// the masking columns over the sprites
	for (int offs = 0; offs < 0x400; offs++) {
		const int sx = offs >> 5, sy = offs & 31;
		const uint8_t k = s_vattr[sx];
		if (k == 0 || k == 0x0d)
			ik_tile(offs, flip, flip ? 248 - sx * 8 : sx * 8, flip ? 248 - sy * 8 : sy * 8);
	}
}

static void mk_render(void)
{
	if (s_m == M_IKKI) {
		ik_render();
		return;
	}
	const uint8_t *ctab = s_proms + 0x300;
	for (int i = 0; i < NPENS; i++) {
		const int c = ctab[i];
		rbx_video.palette[i] = ((uint32_t)pal4[s_proms[c] & 15] << 16) | ((uint32_t)pal4[s_proms[0x100 | c] & 15] << 8) |
		                       pal4[s_proms[0x200 | c] & 15];
	}
	// the tilemap's per-row scroll (screen_update_markham / screen_update_strnskil)
	int scroll[32];
	for (int row = 0; row < 32; row++) {
		if (s_m == M_MARKHAM)
			scroll[row] = row > 3 && row < 16 ? s_snap->xscroll[0] : row >= 16 ? s_snap->xscroll[1] : 0;
		else {
			const uint32_t o = (uint32_t)s_snap->scroll_ctrl * 32 + row;
			const uint8_t k = s_sprom && o < s_sprom_size ? s_sprom[o] : 0;
			scroll[row] = k == 2 ? s_snap->xscroll[1] + 1 : k == 4 ? s_snap->xscroll[0] + 1 : 0;   // (-~xscroll)
		}
	}
	const int flip = s_snap->flip;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		// (MAME tilemap flip: the y scroll becomes 262 - 256, the x scroll 320 - 256 + scroll; rows by the source row)
		const int sy = flip ? 255 - ((y - (LINES - 256)) & 255) : y;
		const int sc = scroll[sy >> 3];
		const int col0 = sy >> 3, py = sy & 7;
		for (int x = VIS_X0; x < VIS_X0 + VIS_W; x++) {
			const int sx = flip ? 255 - ((x - (320 - 256) - sc) & 255) : (x + sc) & 255;
			const int idx = (sx >> 3) * 32 + col0;
			const uint8_t attr = s_snap->vram[idx * 2];
			const int code = s_snap->vram[idx * 2 + 1] + ((attr & 0x60) << 3);
			const int color = (attr & 0x1f) | ((attr & 0x80) >> 2);
			d[x - VIS_X0] = (uint16_t)(512 + color * 8 + s_chars[code * 64 + py * 8 + (sx & 7)]);
		}
	}
	// draw_sprites
	for (int offs = 0x60; offs < 0x100; offs += 4) {
		const uint8_t *sp = s_snap->spr + offs;
		const int chr = sp[1], col = sp[2] & 0x3f;
		int px, py;
		if (!flip) {
			px = sp[3] - 2;
			py = 240 - sp[0];
		} else {
			px = 240 - sp[3];
			py = sp[0];
		}
		px &= 0xff;
		if (px > 248)
			px -= 256;
		const uint8_t *g = s_sprites + chr * 256;
		const uint8_t *ct = ctab + col * 8;
		for (int yy = 0; yy < 16; yy++) {
			const int dy = py + yy;
			if (dy < VIS_Y0 || dy >= VIS_Y0 + VIS_H)
				continue;
			uint16_t *d = rbx_video.bitmap + (dy - VIS_Y0) * rbx_video.pitch;
			const uint8_t *src = g + (flip ? 15 - yy : yy) * 16;
			for (int xx = 0; xx < 16; xx++) {
				const int dx = px + xx;
				if (dx < VIS_X0 || dx >= VIS_X0 + VIS_W)
					continue;
				const uint8_t p = src[flip ? 15 - xx : xx];
				if (ct[p])   // (transpen_mask: the pens whose colour is 0)
					d[dx - VIS_X0] = (uint16_t)(col * 8 + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(s_snap->vram));
	memcpy(s_snap->spr, t->spr, sizeof(s_snap->spr));
	s_snap->xscroll[0] = t->xscroll[0];
	s_snap->xscroll[1] = t->xscroll[1];
	s_snap->flip = t->flip;
	s_snap->scroll_ctrl = t->scroll_ctrl;
	rbx_video_frame_done();
}

// ---- frame ----
static void run_cpus(uint64_t end)
{
	if (s_cpu1.cyc < end)
		z80_run(&s_cpu1, (unsigned long)end, &t->irq1, 1);
	if (s_cpu2.cyc < end)
		z80_run(&s_cpu2, (unsigned long)end, &t->irq2, 1);
}

static void run_line(void)
{
	if (s_m != M_MARKHAM && t->sl == (s_m == M_IKKI ? 120 : 109)) {   // strnskil_scanline
		t->irq1 = 1;
		t->irq_source = 1;
	}
	for (int c = 0; c < LINE_CYCLES; c += s_slice) {
		const uint64_t end = t->now + (uint64_t)s_slice;
		if (s_m != M_MARKHAM) {
			// the sub CPU's periodic IRQ (both CPUs brought to its time first, as MAME's scheduler does)
			for (;;) {
				const uint64_t at = (t->sub_next + SUB_HZ - 1) / SUB_HZ;
				if (at >= end)
					break;
				run_cpus(at);
				t->irq2 = 1;
				t->sub_next += CPU_CLOCK;
			}
		}
		run_cpus(end);
		t->now = end;
	}
	// two SN76496 at 4 MHz / 2 / 32 (Strength & Skill's first at 2 MHz / 2 / 16): 4 samples a line
	const int room = (int)(sizeof(s_mix) / sizeof(s_mix[0])) - s_mix_n;
	const int k = sn76496_render(&s_sn[1], LINE_CYCLES, s_mix + s_mix_n, room);
	sn76496_render(&s_sn[0], s_m == M_MARKHAM ? LINE_CYCLES : LINE_CYCLES / 2, s_mix + s_mix_n, k);
	s_mix_n += k;
	t->sl = t->sl + 1 == LINES ? 0 : t->sl + 1;
}

static void mk_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	do
		run_line();
	while (t->sl != VBSTART);
	// the vblank's start: MAME's update, then the vblank IRQs (Strength & Skill: the scanline timer's line 240)
	vblank_capture();
	t->irq1 = 1;
	if (s_m == M_MARKHAM)
		t->irq2 = 1;
	else
		t->irq_source = 0;
	// (rebase the cycle counts: z80's are unsigned long)
	const uint64_t k = t->now;
	s_cpu1.cyc -= (unsigned long)k;
	s_cpu2.cyc -= (unsigned long)k;
	t->now = 0;
	t->sub_next -= k * SUB_HZ;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

// ---- init ----
static void mk_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	z_setup(&s_cpu1, cpu1_read, cpu1_write, s_map1);
	z_setup(&s_cpu2, cpu2_read, cpu2_write, s_map2);
	sn76496_reset(&s_sn[0]);
	sn76496_reset(&s_sn[1]);
	s_mix_n = 0;
	t->packet_reset = 1;
	t->rng = 0x9d14abd7;
	t->sub_next = CPU_CLOCK;   // (the first periodic IRQ after one period)
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int mk_supported(const char *machine) { return machine_of(machine) >= 0; }

static void mk_exit(void)
{
	rbx_video_wait_idle();
	free(s_snap);
	s_snap = NULL;
	free(s_chars);
	s_chars = NULL;
	free(s_sprites);
	s_sprites = NULL;
	free(s_ik_spr);
	s_ik_spr = NULL;
	free(t);
	t = NULL;
}

static int mk_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_chars = malloc(2048 * 64);
	s_sprites = malloc(256 * 512);
	s_ik_spr = s_m == M_IKKI ? calloc(VIS_W * VIS_H, sizeof(uint16_t)) : NULL;
	s_slice = s_m == M_IKKI ? 8 : SLICE;   // (ikki: MAME's perfect quantum, approximated)
	if (!t || !s_snap || !s_chars || !s_sprites || (s_m == M_IKKI && !s_ik_spr)) {
		rbx_fail("%s: out of memory", g->set);
		mk_exit();
		return -1;
	}
	s_rom1 = rbx_region("maincpu", &s_rom1_size);
	s_rom2 = rbx_region(s_m == M_IKKI ? "sub" : "subcpu", &s_rom2_size);
	s_proms = rbx_region("proms", &s_proms_size);
	s_sprom = rbx_region("scroll_prom", &s_sprom_size);
	s_prot = rbx_region("prot", &s_prot_size);
	s_vattr = rbx_region("videoattr_proms", &s_vattr_size);
	if (!s_rom1 || !s_rom2 || !s_proms || s_proms_size < 0x700 || (s_m == M_IKKI && (!s_vattr || s_vattr_size < 32))) {
		rbx_fail("%s: ROM regions missing", g->set);
		mk_exit();
		return -1;
	}
	if (!s_prot)
		s_prot_size = 0;
	decode_gfx();
	// (ikki: two SN76489A, both at 0.75)
	sn76496_init(&s_sn[0], s_m == M_MARKHAM ? CPU_CLOCK : CPU_CLOCK / 2, SN76496_CONFIG, s_m == M_IKKI ? 192 : 51,
	             s_m == M_MARKHAM ? 32 : 16, 0);   // (0.2)
	sn76496_init(&s_sn[1], CPU_CLOCK, SN76496_CONFIG, s_m == M_IKKI ? 192 : 256, 32, 0);   // (1.0; 62.5 kHz)
	if (rbx_audio_setup(sn76496_rate(&s_sn[1])) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		mk_exit();
		return -1;
	}
	memset(s_map1, 0, sizeof(s_map1));
	memset(s_map2, 0, sizeof(s_map2));
	const uint32_t romend = s_m == M_MARKHAM ? 0x60 : 0xa0;
	for (uint32_t p = 0; p < romend; p++)
		if (p * 256 + 256 <= s_rom1_size)
			s_map1[p] = s_rom1 + p * 256;
	for (uint32_t p = 0; p < 0x60; p++)
		if (p * 256 + 256 <= s_rom2_size)
			s_map2[p] = s_rom2 + p * 256;
	static const char *const names[5] = { "DSW1", "DSW2", "P1", "P2", "SYSTEM" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	mk_reset();
	return 0;
}

// ---- save state ----
static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = map;
		*z = c;
	}
	return rc;
}

static int mk_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "markham", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "mk_cpu1", &s_cpu1, load, cpu1_read, cpu1_write, s_map1);
	rc |= z_state(ctx, "mk_cpu2", &s_cpu2, load, cpu2_read, cpu2_write, s_map2);
	rc |= rbx_state_io(ctx, "mk_sn0", &s_sn[0], sn76496_state_size());
	rc |= rbx_state_io(ctx, "mk_sn1", &s_sn[1], sn76496_state_size());
	return rc ? -1 : 0;
}

static int mk_save(void *ctx) { return mk_state(ctx, 0); }
static int mk_load(void *ctx) { return mk_state(ctx, 1); }

const rbx_driver rbx_drv_markham = { "Sun Electronics Markham", mk_init, mk_exit, mk_reset, mk_frame, mk_save,
                                     mk_load, mk_supported, mk_render, NULL };
