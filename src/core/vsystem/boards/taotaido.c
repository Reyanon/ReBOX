/*  Video System Tao Taido. Ported from MAME 0.289 src/mame/vsystem/taotaido.cpp, vsystem_spr.cpp (VS9108 sprites),
    vs9209.cpp (VS9209 I/O) (BSD-3-Clause, copyright-holders: David Haywood, AJR).
    A 68000 at 16 MHz; one 16x16 tile layer of 128x64 tiles (eight tile banks), scrolled and row-selected line by line
    from the scroll RAM; the VS9108 sprites (16x16 tiles through a look-up RAM, the sprite and look-up RAMs delayed by
    two frames, codes 0x4000+ re-banked); a palette of 2048 xRGB 555. A Z80 at 5 MHz with a YM2610 (as Aero Fighters).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decoband.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define Z80_CLOCK 5000000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_W 320
#define VIS_H 224
#define PAL_N 2048
#define BANDS 8
#define MAX_OPS 40000

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static vsg_t s_bg, s_sprg;
static int s_ports[2][8];   // the two VS9209s' ports A..H
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;

// ---- the state (saved) ----
static struct taotaido_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];          // 0xfe0000-0xfeffff
	uint16_t look[0x8000];         // 0xc00000-0xc0ffff (spriteram 2: the sprite tile look-up)
	uint16_t look_old[0x8000], look_older[0x8000];
	uint16_t spr[0x1000];          // 0xa00000-0xa01fff
	uint16_t spr_old[0x1000], spr_older[0x1000];
	uint16_t bgram[0x2000];        // 0x800000-0x803fff
	uint16_t pal[0x800];           // 0xffc000-0xffcfff
	uint16_t scroll[0x200];        // 0xffe000-0xffe3ff
	uint8_t bgbank[8], sprbank[8];
	uint8_t io_latch[2][8], io_dir[2][8];
	uint8_t latch, pending, zbank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t bgram[0x2000];
	uint8_t bgbank[8];
	int16_t sx[VIS_H];
	uint16_t sy[VIS_H];
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
static int s_pal_valid;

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

// ---- the VS9209s ----
static uint8_t io_read(int chip, int off)
{
	const int port = off & 7;
	if (off & 8)
		return 0;
	uint8_t mask = (uint8_t)~b.io_dir[chip][port];
	if (port == 7)
		mask &= 0x0f;
	uint8_t in = 0;
	if (mask && s_ports[chip][port] >= 0)
		in = (uint8_t)(rbx_port_read(s_ports[chip][port]) & mask);
	return (uint8_t)(in | (b.io_latch[chip][port] & b.io_dir[chip][port]));
}
static void io_write(int chip, int off, uint8_t v)
{
	const int port = off & 7;
	if (port == 7)
		v &= 0x0f;
	if (off & 8)
		b.io_dir[chip][port] = v;
	else
		b.io_latch[chip][port] = v;   // (io1 port G bit 7: the MB3773 watchdog, not emulated)
}

// ---- the 68000 ----
static inline void combine(uint16_t *p, uint16_t d, uint16_t m) { *p = (uint16_t)((*p & ~m) | (d & m)); }

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0xffff80 && a < 0xffffc0)
		return io_read(a >= 0xffffa0, (int)((a & 0x1f) >> 1));
	if (a == 0xffffe0) {
		z80_catchup();
		return b.pending;
	}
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
	if (a >= 0xffff08 && a < 0xffff10) {   // tileregs_w 4..7: the tile banks
		const int o = (int)((a - 0xffff08) >> 1) << 1;
		if (m & 0xff00)
			b.bgbank[o] = (uint8_t)(d >> 8);
		if (m & 0x00ff)
			b.bgbank[o + 1] = (uint8_t)d;
	} else if (a >= 0xffff40 && a < 0xffff48) {   // spritebank_w (a byte each)
		const int o = (int)(a - 0xffff40);
		if (m & 0xff00)
			b.sprbank[o] = (uint8_t)(d >> 8);
		if (m & 0x00ff)
			b.sprbank[o + 1] = (uint8_t)d;
	} else if (a >= 0xffff80 && a < 0xffffc0) {
		if (m & 0x00ff)
			io_write(a >= 0xffffa0, (int)((a & 0x1f) >> 1), (uint8_t)d);
	} else if (a == 0xffffc0 && (m & 0x00ff))
		latch_w((uint8_t)d);
}
static void main_w16(uint32_t a, uint16_t v) { main_w(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		main_w(a, v, 0x00ff);
	else
		main_w(a, (uint16_t)(v << 8), 0xff00);
}

static void map_mem(void)
{
	m68k_bus_reset_map();
	const uint32_t n = s_rom_size < 0x100000 ? s_rom_size : 0x100000;
	m68k_bus_map(0x000000, n - 1, s_rom, n, 1, 0);
	m68k_bus_map(0x800000, 0x803fff, b.bgram, 0x4000, 1, 1);
	m68k_bus_map(0xa00000, 0xa01fff, b.spr, 0x2000, 1, 1);
	m68k_bus_map(0xc00000, 0xc0ffff, b.look, 0x10000, 1, 1);
	m68k_bus_map(0xfe0000, 0xfeffff, b.ram, 0x10000, 1, 1);
	m68k_bus_map(0xffc000, 0xffcfff, b.pal, 0x1000, 1, 1);
	m68k_bus_map(0xffe000, 0xffe3ff, b.scroll, 0x400, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
}

// ---- the Z80 ----
static void z_bank(void)
{
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = (uint32_t)b.zbank * 0x8000 + (uint32_t)(p - 0x80) * 256;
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
	if (p <= 0x03) return rbx_ym_read(0, p & 3);
	if (p == 0x0c) return b.latch;
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 0x03) rbx_ym_write(0, p & 3, v);
	else if (p == 0x04) { b.zbank = v & 3; z_bank(); }
	else if (p == 0x08) b.pending = 0;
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
static uint32_t tile_cb(uint32_t code)   // (tile_callback: the look-up RAM two frames old, the current banks)
{
	code = b.look_older[code & 0x7fff];
	if (code > 0x3fff) {
		const int block = (int)((code & 0x3800) >> 11);
		code = (code & 0x07ff) | (uint32_t)b.sprbank[block] << 11;
	}
	return code;
}

static void vblank(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < PAL_N; i++) {
		const uint16_t v = b.pal[i];
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;
		s_snap->pens[i] = (uint32_t)(pal5((v >> 10) & 31) << 16 | pal5((v >> 5) & 31) << 8 | pal5(v & 31));
	}
	s_pal_valid = 1;
	memcpy(s_snap->bgram, b.bgram, sizeof(b.bgram));
	memcpy(s_snap->bgbank, b.bgbank, sizeof(b.bgbank));
	for (int y = 0; y < VIS_H; y++) {   // (screen_update: the scroll of each line; scrolly - line + line = the row)
		s_snap->sx[y] = (int16_t)((b.scroll[2 * y] >> 4) + 30);
		s_snap->sy[y] = (uint16_t)(b.scroll[2 * y + 1] >> 4);
	}
	s_snap->ol.n = 0;
	vsg_spr1(&s_snap->ol, 0, b.spr_older, 0x1000, 0, 0, 0x3f, 0, tile_cb);
	rbx_video_frame_done();
	// (screen_vblank: the sprite RAMs delayed by two frames)
	memcpy(b.look_older, b.look_old, sizeof(b.look));
	memcpy(b.look_old, b.look, sizeof(b.look));
	memcpy(b.spr_older, b.spr_old, sizeof(b.spr));
	memcpy(b.spr_old, b.spr, sizeof(b.spr));
}

static void bg_line(int y, uint16_t *d)
{
	const int row = s_snap->sy[y] & 1023;
	const int ty = row >> 4, py = row & 15;
	int x = 0, px = (s_snap->sx[y]) & 2047;
	while (x < VIS_W) {
		const int col = px >> 4, sub = px & 15;
		const uint16_t e = s_snap->bgram[(col & 0x3f) | (ty & 0x3f) << 6 | (col & 0x40) << 6];
		const uint32_t code = ((uint32_t)(e & 0x01ff) | (uint32_t)s_snap->bgbank[(e & 0x0e00) >> 9] << 9) % s_bg.count;
		const uint16_t pen = (uint16_t)(s_bg.colorbase + ((e >> 12) & 15) * 16);
		const uint8_t *src = s_bg.pix + (size_t)code * 256 + py * 16;
		int n = 16 - sub;
		if (n > VIS_W - x)
			n = VIS_W - x;
		for (int i = 0; i < n; i++)
			d[x + i] = (uint16_t)(pen + src[sub + i]);
		x += n;
		px = (px + n) & 2047;
	}
}

static void band(int j)
{
	const int y0 = VIS_H * j / BANDS, y1 = VIS_H * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	for (int y = y0; y <= y1; y++)
		bg_line(y, rbx_video.bitmap + y * pitch);
	const vsg_target t = { rbx_video.bitmap, NULL, pitch, 0, 0, 0, VIS_W - 1, y0, y1 };
	vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int tt_help(int helper) { return decoband_help(&s_bands, helper); }

static void tt_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

static void tt_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank();
			m68k_bus_hold_irq(1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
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

static void tt_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	map_mem();
	z_start();
	s_zirq = 0;
	rbx_ym_reset(0);
	s_pal_valid = 0;
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void tt_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	vsg_free(&s_bg);
	vsg_free(&s_sprg);
	free(s_snap);
	s_snap = NULL;
	free(s_mix_l);
	free(s_mix_r);
	s_mix_l = s_mix_r = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int tt_supported(const char *machine) { return !strcmp(machine, "taotaido"); }

static int tt_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct taotaido_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t tsz = 0, ssz = 0, asz = 0, bsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *tiles = rbx_region("bgtiles", &tsz), *spr = rbx_region("sprites", &ssz);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bsz);
	if (!s_rom || !s_zrom || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&s_bg, 0, sizeof(s_bg));
	memset(&s_sprg, 0, sizeof(s_sprg));
	if (vsg_packed(&s_bg, tiles, tsz, 16, 0, 0x300, 256) || vsg_packed(&s_sprg, spr, ssz, 16, 0, 0, 256)) {
		rbx_fail("%s: out of memory", g->set);
		tt_exit();
		return -1;
	}
	static const char *const tags[2][8] = { { "P1", "P2", "SYSTEM", "DSW1", "DSW2", "DSW3", "", "JP" },
	                                        { "P3", "P4", "", "", "", "", "", "" } };
	for (int c = 0; c < 2; c++)
		for (int i = 0; i < 8; i++)
			s_ports[c][i] = tags[c][i][0] ? rbx_port_find(tags[c][i]) : -1;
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
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		tt_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix_l || !s_mix_r || !s_snap || rbx_audio_setup_stereo(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N)) {
		rbx_fail("%s: out of memory", g->set);
		tt_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	s_snap->ol.vx0 = 0;
	s_snap->ol.vx1 = VIS_W - 1;
	s_snap->ol.vy0 = 0;
	s_snap->ol.vy1 = VIS_H - 1;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	tt_reset();
	return 0;
}

static int tt_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	z80 z = s_z80;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "taotaido", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", &s_zirq, sizeof(s_zirq));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		z_bank();
		s_pal_valid = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int tt_save(void *ctx) { return tt_state(ctx, 0); }
static int tt_load(void *ctx) { return tt_state(ctx, 1); }

const rbx_driver rbx_drv_taotaido = { "Video System Tao Taido", tt_init, tt_exit, tt_reset, tt_frame, tt_save, tt_load,
                                      tt_supported, tt_render, tt_help };
