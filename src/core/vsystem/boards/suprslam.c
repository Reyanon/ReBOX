/*  Video System Super Slams (From TV Animation Slam Dunk). Ported from MAME 0.289 src/mame/vsystem/suprslam.cpp,
    vsystem_spr.cpp (VS9108 sprites), vs9209.cpp (VS9209 I/O) (BSD-3-Clause, copyright-holders: David Haywood, AJR) and
    src/devices/video/k053936.cpp (BSD-3-Clause, copyright-holders: David Haywood) with tilemap_t::draw_roz.
    A 68000 at 16 MHz; a K053936 ROZ layer of 64x64 16x16 tiles (wrapped, the "line" mode from its line RAM), the VS9108
    sprites (16x16 tiles through a look-up RAM) and an 8x8 text layer (pen 15 transparent), the sprites above or below
    it by the VS9209's port H; a palette of 2048 xGBR 555. A Z80 at 4 MHz with a YM2610. The screen is drawn at the end
    of the vblank (VIDEO_UPDATE_AFTER_VBLANK, a vblank of 2300 us).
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
#define Z80_CLOCK 4000000
#define FPS_MHZ 60000
#define LINES 512                // (set_size(64*8, 64*8))
#define VBLANK_LINE 224
#define DRAW_LINE 295            // (the vblank's end: 2300 us of 1 / 60 / 512 s lines after its start)
#define VIS_W 320
#define VIS_H 224
#define PAL_N 2049               // (2048 and black_pen)
#define BANDS 8
#define MAX_OPS 40000
#define K_XOFF (-45)             // (set_offsets(-45, -21))
#define K_YOFF (-21)

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static vsg_t s_fg, s_bg, s_sprg;
static int s_ports[8];
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;

// ---- the state (saved) ----
static struct suprslam_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];          // 0xfd0000-0xfdffff
	uint16_t look[0x8000];         // 0xfc0000-0xfcffff (sp_videoram: the sprite tile look-up)
	uint16_t spr[0x1000];          // 0xfb0000-0xfb1fff
	uint16_t fgram[0x800];         // 0xfe0000-0xfe0fff (screen_videoram)
	uint16_t bgram[0x1000];        // 0xff0000-0xff1fff
	uint16_t vregs[0x20];          // 0xff2000-0xff203f
	uint16_t linectrl[0x800];      // 0xff8000-0xff8fff (the K053936's line RAM)
	uint16_t pal[0x800];           // 0xffa000-0xffafff
	uint16_t kctrl[16];            // 0xffd000-0xffd01f (the K053936's control)
	uint16_t screen_bank, bg_bank;
	uint8_t spr_ctrl;
	uint8_t io_latch[8], io_dir[8];
	uint8_t latch, pending, zbank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t fgram[0x800], bgram[0x1000], linectrl[0x800], kctrl[16];
	uint16_t bg_bank;
	int spr_front;
	int32_t fgscroll;
	vsg_layer fg;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
static int s_pal_valid;
static uint8_t *s_pri;   // (vsg_layer_line's priority bitmap: unused here)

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

// ---- the VS9209 ----
static uint8_t io_read(int off)
{
	const int port = off & 7;
	if (off & 8)
		return 0;
	uint8_t mask = (uint8_t)~b.io_dir[port];
	if (port == 7)
		mask &= 0x0f;
	uint8_t in = 0;
	if (mask && s_ports[port] >= 0)
		in = (uint8_t)(rbx_port_read(s_ports[port]) & mask);
	return (uint8_t)(in | (b.io_latch[port] & b.io_dir[port]));
}
static void io_write(int off, uint8_t v)
{
	const int port = off & 7;
	if (port == 7)
		v &= 0x0f;
	if (off & 8) {
		const uint8_t old = b.io_dir[port];
		b.io_dir[port] = v;
		if (port == 7 && (v & ~old))   // (the output begun from the latch)
			b.spr_ctrl = b.io_latch[7];
	} else {
		b.io_latch[port] = v;
		if (port == 7 && b.io_dir[7])   // spr_ctrl_w
			b.spr_ctrl = v & b.io_dir[7];
	}
}

// ---- the 68000 ----
static inline void combine(uint16_t *p, uint16_t d, uint16_t m) { *p = (uint16_t)((*p & ~m) | (d & m)); }

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0xfff000 && a < 0xfff020)
		return io_read((int)((a & 0x1f) >> 1));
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
	if (a >= 0xffd000 && a < 0xffd020)
		combine(&b.kctrl[(a & 0x1f) >> 1], d, m);
	else if (a == 0xffe000) {   // bank_w (the bus's data)
		b.screen_bank = d & 0xf000;
		b.bg_bank = (uint16_t)((d & 0x0f00) << 4);
	} else if (a == 0xff9000) {
		if (m & 0x00ff)
			latch_w((uint8_t)d);
	} else if (a >= 0xfff000 && a < 0xfff020) {
		if (m & 0x00ff)
			io_write((int)((a & 0x1f) >> 1), (uint8_t)d);
	}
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
	m68k_bus_map(0xfb0000, 0xfb1fff, b.spr, 0x2000, 1, 1);
	m68k_bus_map(0xfc0000, 0xfcffff, b.look, 0x10000, 1, 1);
	m68k_bus_map(0xfd0000, 0xfdffff, b.ram, 0x10000, 1, 1);
	m68k_bus_map(0xfe0000, 0xfe0fff, b.fgram, 0x1000, 1, 1);
	m68k_bus_map(0xff0000, 0xff1fff, b.bgram, 0x2000, 1, 1);
	m68k_bus_map(0xff2000, 0xff203f, b.vregs, 0x40, 1, 1);
	m68k_bus_map(0xff8000, 0xff8fff, b.linectrl, 0x1000, 1, 1);
	m68k_bus_map(0xffa000, 0xffafff, b.pal, 0x1000, 1, 1);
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
	if (p == 0x04) return b.latch;
	if (p >= 0x08 && p <= 0x0b) return rbx_ym_read(0, p & 3);
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00) { b.zbank = v & 3; z_bank(); }
	else if (p == 0x04) b.pending = 0;
	else if (p >= 0x08 && p <= 0x0b) rbx_ym_write(0, p & 3, v);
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
static uint32_t tile_cb(uint32_t code) { return b.look[code & 0x7fff]; }   // (m_sp_videoram[code]: 0x8000 words)

static void draw_snapshot(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 2048; i++) {
		const uint16_t v = b.pal[i];
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;   // (xGBR_555)
		s_snap->pens[i] = (uint32_t)(pal5(v & 31) << 16 | pal5((v >> 10) & 31) << 8 | pal5((v >> 5) & 31));
	}
	s_pal_valid = 1;
	memcpy(s_snap->fgram, b.fgram, sizeof(b.fgram));
	memcpy(s_snap->bgram, b.bgram, sizeof(b.bgram));
	memcpy(s_snap->linectrl, b.linectrl, sizeof(b.linectrl));
	memcpy(s_snap->kctrl, b.kctrl, sizeof(b.kctrl));
	s_snap->bg_bank = b.bg_bank;
	s_snap->spr_front = (b.spr_ctrl & 8) != 0;
	vsg_layer *y = &s_snap->fg;
	memset(y, 0, sizeof(*y));
	y->vram = s_snap->fgram;
	y->gfx = &s_fg;
	y->cols = 64;
	y->rows = 32;
	y->code_mask = 0x0fff;
	y->bank[0] = b.screen_bank;
	y->color_shift = 12;
	y->priority = 1;
	y->scrollrows = 1;
	s_snap->fgscroll = b.vregs[2];
	y->rowscroll = &s_snap->fgscroll;
	y->xextent = VIS_W;
	y->yextent = VIS_H;
	s_snap->ol.n = 0;
	vsg_spr1(&s_snap->ol, 0, b.spr, 0x1000, 0, 0, 0x3f, 0, tile_cb);
	rbx_video_frame_done();
}

// the K053936 (zoom_draw: flags 0, priority 0, glfgreat_hack 1, wrap) over the 1024x1024 tilemap of 16x16 tiles
static inline uint16_t bg_pixel(uint32_t px, uint32_t py)
{
	const uint16_t e = s_snap->bgram[((py >> 4) & 63) * 64 + ((px >> 4) & 63)];
	const uint32_t code = ((uint32_t)(e & 0x0fff) + s_snap->bg_bank) % s_bg.count;
	return (uint16_t)(s_bg.colorbase + ((e >> 12) & 15) * 16 + s_bg.pix[code * 256 + (py & 15) * 16 + (px & 15)]);
}
static void roz_span(uint16_t *d, int x0, int x1, int y, uint32_t sx, uint32_t sy, uint32_t ixx, uint32_t ixy, uint32_t iyx,
                     uint32_t iyy)
{
	// (draw_roz: the clip's corner, then pixel by pixel; wrapped at 1024)
	uint32_t cx = sx + (uint32_t)x0 * ixx + (uint32_t)y * iyx;
	uint32_t cy = sy + (uint32_t)x0 * ixy + (uint32_t)y * iyy;
	for (int x = x0; x <= x1; x++, cx += ixx, cy += ixy)
		d[x] = bg_pixel((cx >> 16) & 1023, (cy >> 16) & 1023);
}
static void roz_line(int y, uint16_t *d)
{
	const uint16_t *c = s_snap->kctrl;
	if (c[0x07] & 0x0040) {
		int x0 = 0, x1 = VIS_W - 1;
		if ((c[0x07] & 0x0002) && c[0x09]) {   // (glfgreat_hack)
			x0 = c[0x08] + K_XOFF + 2;
			x1 = c[0x09] + K_XOFF + 2 - 1;
			if (x0 < 0) x0 = 0;
			if (x1 > VIS_W - 1) x1 = VIS_W - 1;
			int ymin = c[0x0a] + K_YOFF - 2, ymax = c[0x0b] + K_YOFF - 2 - 1;
			if (y < ymin || y > ymax)
				return;
		}
		if (x0 > x1)
			return;
		const uint16_t *l = s_snap->linectrl + 4 * ((y - K_YOFF) & 0x1ff);
		uint32_t startx = (uint32_t)(256 * (int16_t)(l[0] + c[0x00]));
		uint32_t starty = (uint32_t)(256 * (int16_t)(l[1] + c[0x01]));
		int incxx = (int16_t)l[2], incxy = (int16_t)l[3];
		if (c[0x06] & 0x8000)
			incxx *= 256;
		if (c[0x06] & 0x0080)
			incxy *= 256;
		startx -= (uint32_t)(K_XOFF * incxx);
		starty -= (uint32_t)(K_XOFF * incxy);
		// (draw_roz over the one-line clip: incyx = incyy = 0)
		roz_span(d, x0, x1, 0, startx << 5, starty << 5, (uint32_t)incxx << 5, (uint32_t)incxy << 5, 0, 0);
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
		startx -= (uint32_t)(K_YOFF * incyx);
		starty -= (uint32_t)(K_YOFF * incyy);
		startx -= (uint32_t)(K_XOFF * incxx);
		starty -= (uint32_t)(K_XOFF * incxy);
		roz_span(d, 0, VIS_W - 1, y, startx << 5, starty << 5, (uint32_t)incxx << 5, (uint32_t)incxy << 5,
		         (uint32_t)incyx << 5, (uint32_t)incyy << 5);
	}
}

static void band(int j)
{
	const int y0 = VIS_H * j / BANDS, y1 = VIS_H * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	const vsg_target t = { rbx_video.bitmap, NULL, pitch, 0, 0, 0, VIS_W - 1, y0, y1 };
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = rbx_video.bitmap + y * pitch;
		for (int x = 0; x < VIS_W; x++)   // (black_pen)
			d[x] = 2048;
		roz_line(y, d);
	}
	if (!s_snap->spr_front)
		vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
	for (int y = y0; y <= y1; y++)
		vsg_layer_line(&s_snap->fg, y, 0, VIS_W - 1, rbx_video.bitmap + y * pitch, s_pri + y * pitch);
	if (s_snap->spr_front)
		vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int ss_help(int helper) { return decoband_help(&s_bands, helper); }

static void ss_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

static void ss_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE)
			m68k_bus_hold_irq(1);
		else if (line == DRAW_LINE)
			draw_snapshot();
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

static void ss_reset(void)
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

static void ss_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	vsg_free(&s_fg);
	vsg_free(&s_bg);
	vsg_free(&s_sprg);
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

static int ss_supported(const char *machine) { return !strcmp(machine, "suprslam"); }

static int ss_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct suprslam_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t fsz = 0, tsz = 0, ssz = 0, asz = 0, bsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *fg = rbx_region("fgtiles", &fsz), *tiles = rbx_region("bgtiles", &tsz), *spr = rbx_region("sprites", &ssz);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bsz);
	if (!s_rom || !s_zrom || !fg || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(&s_fg, 0, sizeof(s_fg));
	memset(&s_bg, 0, sizeof(s_bg));
	memset(&s_sprg, 0, sizeof(s_sprg));
	if (vsg_packed(&s_fg, fg, fsz, 8, 0, 0x000, 16) || vsg_packed(&s_bg, tiles, tsz, 16, 1, 0x100, 16) ||
	    vsg_packed(&s_sprg, spr, ssz, 16, 1, 0x200, 16)) {
		rbx_fail("%s: out of memory", g->set);
		ss_exit();
		return -1;
	}
	static const char *const tags[8] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2", "", "", "" };
	for (int i = 0; i < 8; i++)
		s_ports[i] = tags[i][0] ? rbx_port_find(tags[i]) : -1;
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
		ss_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix_l || !s_mix_r || !s_snap || rbx_audio_setup_stereo(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N) ||
	    !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1))) {
		rbx_fail("%s: out of memory", g->set);
		ss_exit();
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
	ss_reset();
	return 0;
}

static int ss_state(void *ctx, int load)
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
	rc |= rbx_state_io(ctx, "suprslam", &b, (uint32_t)offsetof(__typeof__(b), state_end));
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

static int ss_save(void *ctx) { return ss_state(ctx, 0); }
static int ss_load(void *ctx) { return ss_state(ctx, 1); }

const rbx_driver rbx_drv_suprslam = { "Video System Super Slams", ss_init, ss_exit, ss_reset, ss_frame, ss_save, ss_load,
                                      ss_supported, ss_render, ss_help };
