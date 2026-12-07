/*  Video System Welltris and EIM Quiz 18-Kin. Ported from MAME 0.289 src/mame/vsystem/welltris.cpp, vsystem_spr2.cpp
    (VS8904 sprites) (BSD-3-Clause, copyright-holders: Nicola Salmoria, David Haywood, AJR).
    A 68000 at 10 MHz; a 512x256 bitmap of byte pixels (two pixels a word), an 8x8 tile layer of 512x256 (pen 15
    transparent), the VS8904 sprites (16x16 tiles, zoomed, drawn in list order without priorities); a palette of 2048
    xRGB 555; a Z80 at 4 MHz with a YM2610. The C7-01 GGA (video timing) is written but changes nothing.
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

#define CPU_CLOCK 10000000
#define Z80_CLOCK 4000000
#define FPS_MHZ 60000
#define LINES 256
#define PAL_N 2048
#define BANDS 8
#define MAX_OPS 8192

static int s_quiz;                 // quiz18k: the visible area 15..334 x 0..223, sprites offset (6, 1)
static int s_vx0, s_vx1, s_vy0, s_vy1;
static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static vsg_t s_chars, s_sprg;
static int s_ports[8];             // SYSTEM P1 P2 P3 P4 EXTRA DSW1 DSW2
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

// ---- the state (saved) ----
static struct welltris_state {   // (on the heap while the game runs, ADR-040)
	uint16_t pixel[0x10000];        // 0x800000-0x81ffff
	uint16_t ram[0x2000];           // 0xff8000-0xffbfff
	uint16_t spr[0x200];            // 0xffc000-0xffc3ff
	uint16_t vram[0x800];           // 0xffd000-0xffdfff
	uint16_t pal[0x800];            // 0xffe000-0xffefff
	uint8_t gfxbank[2], charpal, sprpal, pixpal, flip;
	int16_t scrollx, scrolly;
	uint8_t latch, pending, zbank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t vram[0x800];
	uint16_t pixel[0x10000];
	int pixpal;
	int32_t rowscroll;
	vsg_layer lay;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
static int s_pal_valid;
static uint8_t *s_pri;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- the sound latch (generic_latch_8 with the separate acknowledge; the NMI on pending, 100 us perfect quantum) ----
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

// ---- the 68000 ----
static uint16_t port(int i) { return s_ports[i] >= 0 ? (uint16_t)rbx_port_read(s_ports[i]) : 0xffff; }

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	switch (a) {
	case 0xfff000: return port(1);
	case 0xfff002: return port(2);
	case 0xfff004: return port(3);
	case 0xfff006: return port(4);
	case 0xfff008:
		z80_catchup();
		return (uint16_t)((port(0) & ~0x80) | (b.pending ? 0x80 : 0));
	case 0xfff00a: return port(5);
	case 0xfff00c: return port(6);
	case 0xfff00e: return port(7);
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
	if (a == 0xfff000 && (m & 0x00ff)) {   // palette_bank_w
		b.charpal = d & 0x03;
		b.flip = (d & 0x80) ? 1 : 0;
		b.sprpal = (d & 0x20) >> 5;
		b.pixpal = (d & 0x08) >> 3;
	} else if (a == 0xfff002 && (m & 0x00ff)) {   // gfxbank_w
		b.gfxbank[0] = (d & 0xf0) >> 4;
		b.gfxbank[1] = d & 0x0f;
	} else if (a == 0xfff004)
		b.scrollx = (int16_t)(d - 14);
	else if (a == 0xfff006)
		b.scrolly = (int16_t)d;
	else if (a == 0xfff008 && (m & 0x00ff))
		latch_w((uint8_t)d);
	// (0xfff00c-0xfff00f: the GGA)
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
	m68k_bus_map(0x000000, 0x03ffff, s_rom, 0x40000, 1, 0);
	if (s_rom_size >= 0x180000)
		m68k_bus_map(0x100000, 0x17ffff, s_rom + 0x100000, 0x80000, 1, 0);
	m68k_bus_map(0x800000, 0x81ffff, b.pixel, 0x20000, 1, 1);
	m68k_bus_map(0xff8000, 0xffbfff, b.ram, 0x4000, 1, 1);
	m68k_bus_map(0xffc000, 0xffc3ff, b.spr, 0x400, 1, 1);
	m68k_bus_map(0xffd000, 0xffdfff, b.vram, 0x1000, 1, 1);
	m68k_bus_map(0xffe000, 0xffefff, b.pal, 0x1000, 1, 1);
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
	if (p >= 0x08 && p <= 0x0b) return rbx_ym_read(0, p & 3);
	if (p == 0x10) return b.latch;
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00) { b.zbank = v & 3; z_bank(); }
	else if (p >= 0x08 && p <= 0x0b) rbx_ym_write(0, p & 3, v);
	else if (p == 0x18) b.pending = 0;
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
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->pixel, b.pixel, sizeof(b.pixel));
	s_snap->pixpal = b.pixpal;
	s_snap->rowscroll = b.scrollx;
	vsg_layer *y = &s_snap->lay;
	memset(y, 0, sizeof(*y));
	y->vram = s_snap->vram;
	y->gfx = &s_chars;
	y->cols = 64;
	y->rows = 32;
	y->code_mask = 0x0fff;
	y->bank_shift = 12;
	y->bank_mask = 1;
	y->bank[0] = (uint32_t)b.gfxbank[0] << 12;
	y->bank[1] = (uint32_t)b.gfxbank[1] << 12;
	y->color_shift = 13;
	y->color_add = 8 * b.charpal;
	y->priority = 1;
	y->scrollrows = 1;
	y->rowscroll = &s_snap->rowscroll;
	y->colscroll = b.scrolly;
	y->xextent = 512;
	y->yextent = 256;
	if (b.flip) {   // (flip_screen_set: every tilemap flipped)
		y->flip = 3;
		y->xextent = s_vx1 + s_vx0 + 1;
		y->yextent = s_vy1 + s_vy0 + 1;
	}
	s_snap->ol.n = 0;
	vsg_spr2(&s_snap->ol, 0, b.spr, b.sprpal, 0, 0, -1, s_quiz ? 6 : 0, s_quiz ? 1 : 0, NULL);
	rbx_video_frame_done();
}

static void band(int j)
{
	const int h = s_vy1 - s_vy0 + 1, w = s_vx1 - s_vx0 + 1;
	const int y0 = s_vy0 + h * j / BANDS, y1 = s_vy0 + h * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = rbx_video.bitmap + (y - s_vy0) * pitch;
		uint8_t *p = s_pri + (y - s_vy0) * pitch;
		memset(p, 0, (size_t)w);
		const uint16_t *px = s_snap->pixel + (y & 0xff) * 256;
		const uint16_t base = (uint16_t)(0x400 + 0x100 * s_snap->pixpal);
		for (int x = s_vx0; x <= s_vx1; x++) {   // draw_background
			const uint16_t v = px[(x >> 1) & 0xff];
			d[x - s_vx0] = (uint16_t)(base + ((x & 1) ? (v & 0xff) : (v >> 8)));
		}
		vsg_layer_line(&s_snap->lay, y, s_vx0, s_vx1, d, p);
	}
	const vsg_target t = { rbx_video.bitmap, s_pri, pitch, s_vx0, s_vy0, s_vx0, s_vx1, y0, y1 };
	vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int wt_help(int helper) { return decoband_help(&s_bands, helper); }

static void wt_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

// ---- the frame ----
static void wt_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == s_vy1 + 1) {
			vblank();
			m68k_bus_hold_irq(1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zirq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 8000000, FPS_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void wt_reset(void)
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

static void wt_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	vsg_free(&s_chars);
	vsg_free(&s_sprg);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int wt_supported(const char *machine) { return !strncmp(machine, "welltris", 8) || !strcmp(machine, "quiz18k"); }

static int wt_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct welltris_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_quiz = !strcmp(g->machine, "quiz18k");
	s_vx0 = 15;
	s_vx1 = s_quiz ? 334 : 366;
	s_vy0 = s_quiz ? 0 : 8;
	s_vy1 = s_quiz ? 223 : 247;
	uint32_t csz = 0, ssz = 0, asz = 0, bsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *chars = rbx_region("chars", &csz), *spr = rbx_region("sprites", &ssz);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bsz);
	if (!s_rom || s_rom_size < 0x40000 || !s_zrom || !chars || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&s_chars, 0, sizeof(s_chars));
	memset(&s_sprg, 0, sizeof(s_sprg));
	if (vsg_packed(&s_chars, chars, csz, 8, 0, 0, 64) || vsg_packed(&s_sprg, spr, ssz, 16, 0, 16 * 96, 32)) {
		rbx_fail("%s: out of memory", g->set);
		wt_exit();
		return -1;
	}
	static const char *const tags[8] = { "SYSTEM", "P1", "P2", "P3", "P4", "EXTRA", "DSW1", "DSW2" };
	for (int i = 0; i < 8; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2610;
	yc.clock = 8000000;
	yc.adpcma = pa;
	yc.adpcma_size = asz;
	yc.adpcmb = pb ? pb : pa;
	yc.adpcmb_size = pb ? bsz : asz;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 192;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		wt_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(s_vx1 - s_vx0 + 1, s_vy1 - s_vy0 + 1, PAL_N) ||
	    !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * (size_t)(s_vy1 - s_vy0 + 1), 1))) {
		rbx_fail("%s: out of memory", g->set);
		wt_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	s_snap->ol.vx0 = s_vx0;
	s_snap->ol.vx1 = s_vx1;
	s_snap->ol.vy0 = s_vy0;
	s_snap->ol.vy1 = s_vy1;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	wt_reset();
	return 0;
}

static int wt_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "welltris", &b, (uint32_t)offsetof(__typeof__(b), state_end));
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

static int wt_save(void *ctx) { return wt_state(ctx, 0); }
static int wt_load(void *ctx) { return wt_state(ctx, 1); }

const rbx_driver rbx_drv_welltris = { "Video System Welltris", wt_init, wt_exit, wt_reset, wt_frame, wt_save, wt_load,
                                      wt_supported, wt_render, wt_help };
