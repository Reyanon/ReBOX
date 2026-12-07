/*  Nihon System Free Kick hardware (Free Kick, Counter Run, Gigas, Gigas Mark II, Oigas, Omega, Perfect Billiard).
    Ported from MAME 0.289 src/mame/misc/freekick.cpp (BSD-3-Clause, copyright-holders: Tomasz Slanina, David Haywood).
    A Z80 at 3 MHz (Omega and the Perfect Billiard bootleg 3.072 MHz; Gigas, Omega and two Perfect Billiard sets in a
    NEC MC-8123 module, the bootlegs with their own opcode ROMs), IRQ 0 held at 120 Hz, the NMI at vblank behind an
    LS259 output; a 32 x 32 tilemap of 8 x 8 tiles and 64 16 x 16 sprites, 512 colours from three 4-bit PROMs; four
    SN76489A (the Perfect Billiard bootleg: two SN76496). Free Kick / Counter Run read their DIP switches and the
    "sound" ROM through two 8255s. Gigas / Omega / Free Kick read a dial.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../machine/i8255.h"
#include "../../machine/mc8123.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define VTOTAL 263
#define VBSTART 240
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224

enum { V_FREEKICK, V_GIGAS, V_GIGASB, V_OIGAS, V_OMEGA, V_PBILLRD, V_PBILLRDS, V_PBILLRDBL, V_COUNT };
static const char *const s_mnames[V_COUNT] = { "freekick", "gigasm:gigas", "gigas:gigasb", "oigas:gigasb", "omega:gigas",
                                               "pbillrd:pbillrd", "pbillrdm:pbillrds", "pbillrdbl:pbillrdbl" };

static int s_v, s_fam;   // (family: 0 Free Kick, 1 Gigas / Omega, 2 Perfect Billiard)
static uint8_t *s_rom, *s_snd, *s_proms;
static uint32_t s_rom_size, s_snd_size;
static uint8_t *s_ops, *s_dec;   // (the opcode space (64 KB), the MC-8123's decrypted opcodes)
static rbx_gfx s_tiles, s_sprites;
static uint32_t s_pal[0x200];
static int s_port[7];            // IN0, IN1, IN2, IN3, DSW1, DSW2, DSW3
static z80 s_cpu;
static const uint8_t *s_map[256];
static i8255_t s_ppi[2];
static sn76496_t s_sn[4];
static int s_nsn;
static uint32_t s_cpu_clock, s_pix, s_fps_mhz, s_irq_period;
static int32_t *s_mix;
static int s_mix_cap;
static uint32_t s_rate;

static struct {
	uint8_t ram[0x3000];         // c000-efff
	uint8_t latch, bank, spin_sel, ff, nmi_line;
	uint16_t romaddr;
	uint16_t o_inval, o_outval;
	uint8_t o_cnt;
	int irq;
	uint64_t cyc_frac, end, irq_next;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct { uint8_t vram[0x800], spr[0x100], latch; } *s_snap;

static uint16_t vram_base(void) { return s_fam == 0 ? 0xe000 : 0xd000; }

// ---- banks ----
static void set_bank(int b)
{
	t->bank = (uint8_t)(b & 1);
	if (s_fam != 2)
		return;
	const uint8_t *data = s_rom + 0x8000 + t->bank * 0x4000;
	for (int p = 0; p < 0x40; p++)
		s_map[0x80 + p] = data + p * 256;
	if (s_ops) {
		const uint8_t *op = s_v == V_PBILLRDS ? s_dec + 0x8000 + t->bank * 0x4000 :
		                    s_v == V_PBILLRDBL ? s_rom + 0x18000 + t->bank * 0x4000 : NULL;
		if (op)
			memcpy(s_ops + 0x8000, op, 0x4000);
	}
}

// ---- the outputs (LS259) ----
static int nmi_en(void) { return (t->latch >> 4) & 1; }
static void latch_w(int bit, int v)
{
	const uint8_t old = t->latch;
	t->latch = (uint8_t)((t->latch & ~(1 << bit)) | ((v & 1) << bit));
	if (bit == 4 && !(t->latch & 0x10) && (old & 0x10))
		t->nmi_line = 0;   // (nmi_enable_w: the line cleared)
	if (bit == 6 && s_fam == 0)
		t->spin_sel = (uint8_t)(v & 1);
}

// ---- memory ----
static uint8_t spinner_r(void) { return (uint8_t)rbx_port_read(s_port[2 + (t->spin_sel & 1)]); }

static uint8_t mem_read(void *u, uint16_t a)
{
	(void)u;
	if (s_fam == 0) {
		if (a < 0xd000) return a < s_rom_size ? s_rom[a] : 0;
		if (a < 0xe900) return t->ram[a - 0xc000];
		if (a >= 0xec00 && a < 0xec04) return i8255_read(&s_ppi[0], a & 3);
		if (a >= 0xf000 && a < 0xf004) return i8255_read(&s_ppi[1], a & 3);
		if (a == 0xf800) return (uint8_t)rbx_port_read(s_port[0]);
		if (a == 0xf801) return (uint8_t)rbx_port_read(s_port[1]);
		if (a == 0xf803) return spinner_r();
		return 0;
	}
	if (a < 0xc000) {
		if (s_fam == 2 && a >= 0x8000)
			return s_rom[0x8000 + t->bank * 0x4000 + (a - 0x8000)];
		return s_rom[a];
	}
	if (a < 0xe000) return t->ram[a - 0xc000];
	if (a == 0xe000) return (uint8_t)rbx_port_read(s_port[0]);
	if (a == 0xe800) return (uint8_t)rbx_port_read(s_port[1]);
	if (a == 0xf000) return (uint8_t)rbx_port_read(s_port[4]);
	if (a == 0xf800) return (uint8_t)rbx_port_read(s_port[5]);
	return 0;
}

static void mem_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_fam == 0) {
		if (a < 0xd000) return;
		if (a < 0xe900) { t->ram[a - 0xc000] = v; return; }
		if (a >= 0xec00 && a < 0xec04) { i8255_write(&s_ppi[0], a & 3, v); return; }
		if (a >= 0xf000 && a < 0xf004) { i8255_write(&s_ppi[1], a & 3, v); return; }
		if (a >= 0xf800 && a < 0xf808) { latch_w(a & 7, v & 1); return; }
	} else {
		if (a < 0xc000) return;
		if (a < 0xe000) { t->ram[a - 0xc000] = v; return; }
		if (a >= 0xe000 && a < 0xe008) { latch_w(a & 7, v & 1); return; }
		if (a == 0xf000 && s_fam == 2) { set_bank(v & 1); return; }
	}
	if (a >= 0xfc00 && a < 0xfc04) {
		const int c = a & 3;
		if (s_v == V_PBILLRDBL) {   // (sn1 at fc00, sn3 at fc02 only)
			if (c == 0) sn76496_write(&s_sn[0], v);
			else if (c == 2) sn76496_write(&s_sn[1], v);
		} else
			sn76496_write(&s_sn[c], v);
	}
}

static uint8_t oigas_3_r(void)
{
	switch (++t->o_cnt) {
	case 2: return (uint8_t)~(t->o_inval >> 8);
	case 3: return (uint8_t)~(t->o_inval & 0xff);
	case 4:
		switch (t->o_inval) {
		case 0xc500: t->o_outval = 0x17ef; break;
		case 0xc520: case 0xc540: t->o_outval = 0x19c1; break;
		case 0xc560: t->o_outval = 0x1afc; break;
		case 0xc580: case 0xc5a0: case 0xc5c0: t->o_outval = 0x1f28; break;
		case 0xc680: t->o_outval = 0x2e8a; break;
		case 0xc5e0: case 0xc600: case 0xc620: case 0xc640: case 0xc660: t->o_outval = 0x25cc; break;
		case 0xc6c0: case 0xc6e0: t->o_outval = 0x09d7; break;
		case 0xc6a0: t->o_outval = 0x3168; break;
		case 0xc720: t->o_outval = 0x2207; break;
		case 0xc700: t->o_outval = 0x0e34; break;
		case 0xc710: t->o_outval = 0x0fdd; break;
		case 0xc4f0: t->o_outval = 0x05b6; break;
		case 0xc4e0: t->o_outval = 0xae1e; break;
		}
		return (uint8_t)(t->o_outval >> 8);
	case 5: t->o_cnt = 0; return (uint8_t)(t->o_outval & 0xff);
	}
	return 0;
}

static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	if (s_fam == 0)
		return port == 0xff ? t->ff : 0;
	if (s_fam == 2)
		return 0;
	switch (port) {
	case 0: return spinner_r();
	case 1: return s_v == V_OMEGA ? (uint8_t)rbx_port_read(s_port[6]) : 0;
	case 2: return s_v == V_OIGAS ? 1 : 0;
	case 3: return s_v == V_OIGAS ? oigas_3_r() : 0;
	}
	return 0;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (s_fam == 0) {
		if (port == 0xff) t->ff = v;
		return;
	}
	if (s_fam == 2)
		return;
	if (port == 0)
		t->spin_sel = v & 1;
	else if (port == 5 && s_v == V_OIGAS) {   // (oigas _5_w)
		if (v > 0xc0 && v < 0xe0)
			t->o_cnt = 1;
		if (t->o_cnt == 1) t->o_inval = (uint16_t)(v << 8);
		else if (t->o_cnt == 2) t->o_inval |= v;
	}
}

// ---- the 8255s (Free Kick) ----
static void ppi0_pa(void *u, uint8_t v) { (void)u; t->romaddr = (uint16_t)((t->romaddr & 0xff00) | v); }
static void ppi0_pb(void *u, uint8_t v) { (void)u; t->romaddr = (uint16_t)((t->romaddr & 0x00ff) | (v << 8)); }
static uint8_t ppi0_pc(void *u) { (void)u; return s_snd[t->romaddr & 0x7fff & (s_snd_size - 1)]; }
static uint8_t ppi1_pa(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[4]); }
static uint8_t ppi1_pb(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[5]); }
static uint8_t ppi1_pc(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[6]); }

static void z_setup(void)
{
	z80_init(&s_cpu);
	s_cpu.read_byte = mem_read;
	s_cpu.write_byte = mem_write;
	s_cpu.port_in = z_in;
	s_cpu.port_out = z_out;
	s_cpu.read_map = s_map;
	s_cpu.op_rom = s_ops;
	s_cpu.ix = s_cpu.iy = 0xffff;   // (MAME z80: IX and IY are FFFF after a reset)
}

// ---- video ----
static void fk_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	const uint8_t *vr = s_snap->vram, *sp = s_snap->spr;
	const uint8_t l = s_snap->latch;
	// (flips: Free Kick / Gigas Q0 inverted both ways, Perfect Billiard Q0 inverted x, Q1 inverted y)
	const int fx = !(l & 1), fy = s_fam == 2 ? !(l & 2) : !(l & 1);
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		const int ty = fy ? 255 - y : y;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = fx ? 255 - x : x;
			const int idx = (ty >> 3) * 32 + (tx >> 3);
			const int code = vr[idx] + ((vr[idx + 0x400] & 0xe0) << 3);
			const uint8_t p = s_tiles.pix[(size_t)(code % s_tiles.count) * 64 + (ty & 7) * 8 + (tx & 7)];
			d[x] = (uint16_t)((vr[idx + 0x400] & 0x1f) * 8 + p);
		}
	}
	for (int offs = 0; offs < 0x100; offs += 4) {
		int xpos = sp[offs + 3], ypos, code, color, flipx = 0, flipy = 0, yoff;
		if (s_fam == 0) {
			ypos = sp[offs + 0];
			code = sp[offs + 1] + ((sp[offs + 2] & 0x20) << 3);
			flipx = sp[offs + 2] & 0x80;
			flipy = sp[offs + 2] & 0x40;
			color = sp[offs + 2] & 0x1f;
			yoff = 248;
		} else if (s_fam == 1) {
			ypos = sp[offs + 2];
			code = sp[offs + 0] | ((sp[offs + 1] & 0x20) << 3);
			color = sp[offs + 1] & 0x1f;
			yoff = 240;
		} else {
			ypos = sp[offs + 2];
			code = sp[offs + 0];
			color = sp[offs + 1] & 0x0f;
			yoff = 240;
		}
		if (fx) { xpos = 240 - xpos; flipx = !flipx; }
		if (fy) { ypos = 256 - ypos; flipy = !flipy; }
		const int sx = xpos, sy = yoff - ypos;
		const uint8_t *src = s_sprites.pix + (size_t)(code % s_sprites.count) * 256;
		const uint16_t base = (uint16_t)(0x100 + color * 8);
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy;
			if (y < VIS_Y0 || y >= VIS_Y0 + VIS_H)
				continue;
			const uint8_t *s = src + (flipy ? 15 - yy : yy) * 16;
			uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				if (x < 0 || x >= VIS_W)
					continue;
				const uint8_t p = s[flipx ? 15 - xx : xx];
				if (p)
					d[x] = (uint16_t)(base + p);
			}
		}
	}
}

static void vblank(void)
{
	rbx_video_wait_idle();
	const uint16_t vb = vram_base();
	memcpy(s_snap->vram, t->ram + (vb - 0xc000), 0x800);
	memcpy(s_snap->spr, t->ram + (vb + 0x800 - 0xc000), 0x100);
	s_snap->latch = t->latch;
	rbx_video_frame_done();
	if (nmi_en() && !t->nmi_line) {   // (vblank_irq: the NMI line asserted)
		t->nmi_line = 1;
		z80_gen_nmi(&s_cpu);
		z80_check_interrupts(&s_cpu, t->irq);
	}
}

// ---- init / frame ----
static void fk_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	t->irq_next = s_irq_period;
	z_setup();
	set_bank(0);
	i8255_reset(&s_ppi[0]);
	i8255_reset(&s_ppi[1]);
	for (int i = 0; i < s_nsn; i++)
		sn76496_reset(&s_sn[i]);
}

static int variant_of(const char *machine)
{
	for (int i = 0; i < V_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return i;
	return -1;
}
static int fk_supported(const char *machine) { return variant_of(machine) >= 0; }

static void fk_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_sprites);
	free(s_mix);
	s_mix = NULL;
	free(s_ops);
	s_ops = NULL;
	free(s_dec);
	s_dec = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int fk_init(const rbx_game *g)
{
	s_v = variant_of(g->machine);
	if (s_v < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_fam = s_v == V_FREEKICK ? 0 : s_v >= V_PBILLRD ? 2 : 1;
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!t || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		fk_exit();
		return -1;
	}
	uint32_t ts = 0, ss = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss);
	s_proms = rbx_region("proms", &ps);
	s_snd = s_fam == 0 ? rbx_region("sound_data", &s_snd_size) : NULL;
	const uint32_t need = s_v == V_GIGASB || s_v == V_OIGAS ? 0x18000 : s_v == V_PBILLRDBL ? 0x20000 :
	                      s_fam == 2 ? 0x10000 : s_fam == 1 ? 0xc000 : 0xd000;
	if (!s_rom || s_rom_size < need || !tiles || !spr || !s_proms || ps < 0x600 || (s_fam == 0 && (!s_snd || !s_snd_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		fk_exit();
		return -1;
	}
	int rc = 0;
	if (s_v == V_GIGAS || s_v == V_OMEGA || s_v == V_PBILLRDS) {   // (MC-8123)
		uint32_t ks = 0;
		const uint8_t *key = rbx_region("maincpu:key", &ks);
		const unsigned len = s_v == V_PBILLRDS ? 0x10000 : 0xc000;
		s_dec = calloc(1, 0x10000);
		s_ops = calloc(1, 0x10000);
		if (!key || ks < 0x2000 || !s_dec || !s_ops)
			rc = -1;
		else {
			mc8123_decode(s_rom, s_dec, len, key);
			memcpy(s_ops, s_dec, s_v == V_PBILLRDS ? 0x8000 : 0xc000);
		}
	} else if (s_v == V_GIGASB || s_v == V_OIGAS) {
		s_ops = calloc(1, 0x10000);
		if (!s_ops) rc = -1;
		else {
			memcpy(s_ops, s_rom + 0xc000, 0x8000);
			memcpy(s_ops + 0x8000, s_rom + 0x14000, 0x4000);
		}
	} else if (s_v == V_PBILLRDBL) {
		s_ops = calloc(1, 0x10000);
		if (!s_ops) rc = -1;
		else memcpy(s_ops, s_rom + 0x10000, 0x8000);
	}
	// palette (RGB_444_PROMS: weights 0x0e, 0x1f, 0x43, 0x8f)
	for (int i = 0; i < 0x200; i++) {
		uint32_t c[3];
		for (int k = 0; k < 3; k++) {
			const uint8_t v = s_proms[i + k * 0x200];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		s_pal[i] = c[0] << 16 | c[1] << 8 | c[2];
	}
	// gfx: tiles gfx_8x8x3_planar, sprites 16 x 16 (planes 0, 2/3, 1/3)
	{
		const uint32_t th = ts / 3 * 8;
		uint32_t pl[3] = { 2 * th, th, 0 }, xo[8], yo[8];
		for (int i = 0; i < 8; i++) { xo[i] = (uint32_t)i; yo[i] = (uint32_t)i * 8; }
		const rbx_gfx_layout l = { 8, 8, 3, pl, xo, yo, 64 };
		if (!rc) rc = rbx_gfx_decode(&s_tiles, &l, tiles, ts / 3);
	}
	{
		const uint32_t th = ss / 3 * 8;
		uint32_t pl[3] = { 0, 2 * th, th }, xo[16], yo[16];
		for (int i = 0; i < 8; i++) { xo[i] = (uint32_t)i; xo[8 + i] = 128 + (uint32_t)i; }
		for (int i = 0; i < 16; i++) yo[i] = (uint32_t)i * 8;
		const rbx_gfx_layout l = { 16, 16, 3, pl, xo, yo, 256 };
		if (!rc) rc = rbx_gfx_decode(&s_sprites, &l, spr, ss / 3);
	}
	// clocks
	const int fast = s_v == V_OMEGA || s_v == V_PBILLRDBL;
	s_cpu_clock = fast ? 3072000 : 3000000;
	s_pix = s_v == V_OMEGA ? 6144000 : 6000000;
	s_fps_mhz = (uint32_t)((uint64_t)s_pix * 1000 / (384 * VTOTAL));
	s_irq_period = s_cpu_clock / 120;
	s_nsn = s_v == V_PBILLRDBL ? 2 : 4;
	for (int i = 0; i < s_nsn; i++)
		sn76496_init(&s_sn[i], s_cpu_clock, SN76489A_CONFIG, 128, 30, 0);   // (0.5 each; the SN76496's values are the same)
	s_rate = sn76496_rate(&s_sn[0]);
	s_mix_cap = (int)(s_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (rc || !s_mix || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, 0x200)) {
		rbx_fail("%s: out of memory", g->set);
		fk_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	const uint32_t romend = s_fam == 0 ? 0xd0 : s_fam == 1 ? 0xc0 : 0x80;
	for (uint32_t p = 0; p < romend; p++)
		s_map[p] = s_rom + p * 256;
	memset(s_ppi, 0, sizeof(s_ppi));
	s_ppi[0].out_pa = ppi0_pa;
	s_ppi[0].out_pb = ppi0_pb;
	s_ppi[0].in_pc = ppi0_pc;
	s_ppi[1].in_pa = ppi1_pa;
	s_ppi[1].in_pb = ppi1_pb;
	s_ppi[1].in_pc = ppi1_pc;
	for (int i = 0; i < 2; i++)
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0xff;
	static const char *const names[7] = { "IN0", "IN1", "IN2", "IN3", "DSW1", "DSW2", "DSW3" };
	for (int i = 0; i < 7; i++)
		s_port[i] = rbx_port_find(names[i]);
	fk_reset();
	return 0;
}

static void fk_frame(void)
{
	rbx_audio.frame_mhz = s_fps_mhz;
	int n = 0;
	for (int line = 0; line < VTOTAL; line++) {
		if (line == VBSTART)
			vblank();
		t->cyc_frac += (uint64_t)s_cpu_clock * 384;   // (exact: 384 pixel clocks a line)
		const uint32_t adv = (uint32_t)(t->cyc_frac / s_pix);
		t->cyc_frac %= s_pix;
		const uint64_t end = t->end + adv;
		while (t->end < end) {   // (the 120 Hz IRQ 0, held)
			uint64_t stop = end;
			if (t->irq_next < stop)
				stop = t->irq_next;
			if ((long)(s_cpu.cyc - (unsigned long)stop) < 0)
				z80_run(&s_cpu, (unsigned long)stop, &t->irq, 1);
			t->end = stop;
			if (stop == t->irq_next) {
				t->irq = 1;
				s_cpu.int_data = 0xff;
				t->irq_next += s_irq_period;
			}
		}
		const uint32_t clocks = adv;
		int k = 0;
		for (int i = 0; i < s_nsn; i++) {
			const int kk = sn76496_render(&s_sn[i], clocks, s_mix + n, s_mix_cap - n);
			if (kk > k) k = kk;
		}
		n += k;
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static int fk_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "freekick", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "fk_cpu", &c, sizeof(c));
	if (!rc && load) {
		s_cpu = c;
		s_cpu.read_byte = mem_read;
		s_cpu.write_byte = mem_write;
		s_cpu.port_in = z_in;
		s_cpu.port_out = z_out;
		s_cpu.userdata = NULL;
		s_cpu.read_map = s_map;
		s_cpu.op_rom = s_ops;
		set_bank(t->bank);
	}
	for (int i = 0; i < 2; i++) {
		char tag[8] = { 'f', 'k', '_', 'p', 'p', (char)('0' + i), 0 };
		rc |= rbx_state_io(ctx, tag, (uint8_t *)&s_ppi[i] + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	}
	for (int i = 0; i < s_nsn; i++) {
		char tag[8] = { 'f', 'k', '_', 's', 'n', (char)('0' + i), 0 };
		rc |= rbx_state_io(ctx, tag, &s_sn[i], (uint32_t)SN76496_STATE_END);
	}
	return rc ? -1 : 0;
}

static int fk_save(void *ctx) { return fk_state(ctx, 0); }
static int fk_load(void *ctx) { return fk_state(ctx, 1); }

const rbx_driver rbx_drv_freekick = { "Nihon System Free Kick", fk_init, fk_exit, fk_reset, fk_frame, fk_save, fk_load,
                                      fk_supported, fk_render, NULL };
