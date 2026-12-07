/*  Sanritsu / Sega Bank Panic hardware (Bank Panic, its Tecfri bootleg, Combat Hawk).
    Ported from MAME 0.289 src/mame/sanritsu/bankp.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    One Z80 at 15.46848 MHz / 6, NMI at VBLANK (masked by the video control's bit 4), three SN76489A at the CPU clock.
    Two 32 x 32 tilemaps of 8x8 tiles: the front one 2 bpp with a scroll, the back one 3 bpp; the priority bits pick
    the opaque layer. Pens through two 256 x 4 lookup PROMs into a 32-colour PROM palette; a pen is transparent where
    its colour is 0 (MAME configure_groups). Screen 330 x 256 pixel clocks of 5.15616 MHz, visible 224 x 224.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 2578080u          // (15.46848 MHz / 6)
#define LINE_CYC 165             // (330 pixel clocks at 5.15616 MHz, the CPU at half)
#define LINES 256
#define VIS_X0 24
#define VIS_Y0 16
#define VIS_W 224
#define VIS_H 224
#define FRAME_MHZ 61037          // (5.15616 MHz / (330 x 256))
#define SN_DIV 27
#define BLACK 512

static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_fgc, s_bgc;
static uint32_t s_pens[513];
static uint8_t s_ind[512];       // (the pens' colour index: 0 is transparent)
static int s_port[4];
static sn76496_t s_sn[3];
static z80 s_cpu;
static const uint8_t *s_map[256];
static int32_t s_mix[1024];

static struct bankp_state {
	uint8_t ram[0x1000], vram[2][0x400], cram[2][0x400];
	uint8_t scroll, priority, color_hi, display_on, nmi_mask, flip;
	uint64_t tq;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[2][0x400], cram[2][0x400];
	uint8_t scroll, priority, color_hi, display_on, flip;
} *s_snap;

static void video_control_w(uint8_t v)
{
	b.priority = v & 3;
	b.display_on = (v >> 2) & 1;
	b.color_hi = (v >> 3) & 1;
	b.nmi_mask = (v >> 4) & 1;
	b.flip = (v >> 5) & 1;
}

static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xe000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xf000) return b.ram[a - 0xe000];
	const int w = (a >> 11) & 1;
	return (a & 0x400) ? b.cram[w][a & 0x3ff] : b.vram[w][a & 0x3ff];
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xe000) return;
	if (a < 0xf000) { b.ram[a - 0xe000] = v; return; }
	const int w = (a >> 11) & 1;
	if (a & 0x400) b.cram[w][a & 0x3ff] = v;
	else b.vram[w][a & 0x3ff] = v;
}
static uint8_t io_r(z80 *z, uint8_t p)
{
	(void)z;
	const int i = p == 0 ? 0 : p == 1 ? 1 : p == 2 ? 2 : p == 4 ? 3 : -1;
	return i >= 0 && s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff;
}
static void io_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 2) sn76496_write(&s_sn[p], v);
	else if (p == 5) b.scroll = v;
	else if (p == 7) video_control_w(v);
}

// ---- video ----
// one layer: the logical tilemap pixel of screen (x, y) after the scroll and the flip (MAME flips the whole map)
static void draw_layer(uint16_t *bm, int pitch, int which, int scroll, int flip, int opaque)
{
	const uint8_t *vr = s_snap->vram[which], *cr = s_snap->cram[which];
	const rbx_gfx *g = which ? &s_bgc : &s_fgc;
	const int hi = s_snap->color_hi;
	for (int y = 0; y < VIS_H; y++) {
		const int ly = flip ? 255 - (y + VIS_Y0) : y + VIS_Y0;
		const int row = (ly >> 3) * 32, py = (ly & 7) * 8;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			// (flipped, the map turns around the visible area's centre: 24 + 248 - 256 = 16)
			const int lx = flip ? 255 - ((x + VIS_X0 - 16 - scroll) & 255) : (x + VIS_X0 + scroll) & 255;
			const int i = row + (lx >> 3);
			const uint8_t c = cr[i];
			uint32_t code, color;
			int fx;
			if (which) {
				code = vr[i] + 256u * (c & 7);
				color = 256 + ((uint32_t)(c >> 4) | (uint32_t)hi << 4) * 8;
				fx = (c >> 3) & 1;
			} else {
				code = vr[i] + 256u * (c & 3);
				color = ((uint32_t)(c >> 3) | (uint32_t)hi << 5) * 4;
				fx = (c >> 2) & 1;
			}
			const int px = fx ? 7 - (lx & 7) : lx & 7;
			const uint32_t pen = color + g->pix[rbx_wrap(code, g->count) * 64 + py + px];
			if (opaque || s_ind[pen])
				d[x] = (uint16_t)pen;
		}
	}
}

static void bankp_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	if (!s_snap->display_on) {
		for (int y = 0; y < VIS_H; y++)
			for (int x = 0; x < VIS_W; x++)
				bm[y * pitch + x] = BLACK;
		return;
	}
	const int flip = s_snap->flip;
	const int fgs = flip ? (240 - s_snap->scroll) & 255 : s_snap->scroll, bgs = flip ? 240 : 0;
	if (s_snap->priority < 2) {
		draw_layer(bm, pitch, 1, bgs, flip, 1);
		draw_layer(bm, pitch, 0, fgs, flip, 0);
	} else {
		draw_layer(bm, pitch, 0, fgs, flip, 1);
		draw_layer(bm, pitch, 1, bgs, flip, 0);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	s_snap->scroll = b.scroll;
	s_snap->priority = b.priority;
	s_snap->color_hi = b.color_hi;
	s_snap->display_on = b.display_on;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void bankp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int irq = 0;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {
			vblank_capture();
			if (b.nmi_mask)
				z80_gen_nmi(&s_cpu);
		}
		const unsigned long start = s_cpu.cyc;
		b.tq += LINE_CYC;
		if ((long)(s_cpu.cyc - (unsigned long)b.tq) < 0)
			z80_run(&s_cpu, (unsigned long)b.tq, &irq, 0);
		const uint32_t n_cyc = (uint32_t)(s_cpu.cyc - start);
		int n = 0;
		for (int i = 0; i < 3; i++)
			n = sn76496_render(&s_sn[i], n_cyc, s_mix, 1024);
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	}
}

static void cpu_setup(z80 *z)
{
	z->read_byte = cpu_r;
	z->write_byte = cpu_w;
	z->port_in = io_r;
	z->port_out = io_w;
	z->userdata = NULL;
	z->read_map = s_map;
}

static void bankp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	for (int i = 0; i < 3; i++)
		sn76496_reset(&s_sn[i]);
	video_control_w(0);
}

static int bankp_supported(const char *machine) { return !strcmp(machine, "bankp"); }

static void bankp_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_fgc);
	rbx_gfx_free(&s_bgc);
	free(s_snap);
	s_snap = NULL;
}

static void palette_init(const uint8_t *prom)
{
	uint32_t rgb[32];
	for (int i = 0; i < 32; i++) {
		const uint8_t c = prom[i];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int bl = 0x52 * ((c >> 6) & 1) + 0xad * ((c >> 7) & 1);
		rgb[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	const uint8_t *lut = prom + 0x20;
	for (int p = 0; p < 512; p++) {   // (A7 of the lookup PROMs is GND: pen bit 7 picks the colour PROM's d4)
		const int ind = (lut[p & 0x17f] & 0x0f) | ((p & 0x80) ? 0x10 : 0);
		s_ind[p] = (uint8_t)ind;
		s_pens[p] = rgb[ind];
	}
	s_pens[BLACK] = 0;
}

static int bankp_init(const rbx_game *g)
{
	uint32_t fs = 0, bs = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *fg = rbx_region("fgtiles", &fs), *bg = rbx_region("bgtiles", &bs), *prom = rbx_region("proms", &ps);
	if (!s_rom || !fg || fs < 0x4000 || !bg || bs < 0xc000 || !prom || ps < 0x220) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	palette_init(prom);
	{
		static const uint32_t fp[2] = { 0, 4 };
		static const uint32_t fx[8] = { 67, 66, 65, 64, 3, 2, 1, 0 };
		static const uint32_t yy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t bp[3] = { 0, 2048 * 64, 2 * 2048 * 64 };
		static const uint32_t bx[8] = { 7, 6, 5, 4, 3, 2, 1, 0 };
		const rbx_gfx_layout lf = { 8, 8, 2, fp, fx, yy, 128 }, lb = { 8, 8, 3, bp, bx, yy, 64 };
		if (rbx_gfx_decode(&s_fgc, &lf, fg, 0x4000) || rbx_gfx_decode(&s_bgc, &lb, bg, 0x4000)) {
			rbx_fail("%s: out of memory", g->set);
			bankp_exit();
			return -1;
		}
	}
	static const char *const ports[4] = { "IN0", "IN1", "IN2", "DSW1" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(ports[i]);
	for (int i = 0; i < 3; i++)   // (1.0 each)
		sn76496_init(&s_sn[i], CPU_HZ, SN76489A_CONFIG, 256, SN_DIV, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(sn76496_rate(&s_sn[0])) || rbx_video_setup(VIS_W, VIS_H, 513)) {
		rbx_fail("%s: out of memory", g->set);
		bankp_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0xe0; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map[p] = s_rom + p * 256;
	bankp_reset();
	return 0;
}

static int bankp_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "bankp", &b, (uint32_t)offsetof(struct bankp_state, state_end));
	for (int i = 0; i < 3; i++) {
		static const char *const n[3] = { "sn0", "sn1", "sn2" };
		rc |= rbx_state_io(ctx, n[i], &s_sn[i], sn76496_state_size());
	}
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
	}
	return rc ? -1 : 0;
}

static int bankp_save(void *ctx) { return bankp_state_io(ctx, 0); }
static int bankp_load(void *ctx) { return bankp_state_io(ctx, 1); }

const rbx_driver rbx_drv_bankp = { "Sanritsu Bank Panic", bankp_init, bankp_exit, bankp_reset, bankp_frame, bankp_save,
                                   bankp_load, bankp_supported, bankp_render, NULL };
