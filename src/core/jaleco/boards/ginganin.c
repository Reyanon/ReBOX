/*  Ginga NinkyouDen (Jaleco, 1987). Ported from MAME 0.289 src/mame/jaleco/ginganin.cpp (BSD-3-Clause,
    copyright-holders: Luca Elia).
    68000 at 6 MHz (IRQ 1 held at vblank). Sound: MC6809 at 3.579545 MHz (E clock / 4) with a 6840 PTM on the E clock
    whose output 1 is the IRQ line, the sound latch with an NMI, a YM2149 at 1.79 MHz (0.10) and a Y8950 at
    3.58 MHz (1.0, ADPCM ROM). Video: a 8192x512 background from a ROM map, a 4096x512 foreground (pen 15
    transparent), 16x16 sprites (pen 15 transparent) and a fixed 256x256 text layer of 8x8 tiles on top, each layer
    switched by a register. Palette RAM RGBx 444. 60 Hz, 256 lines, visible 0-255 x 16-239.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m6809/m6809.h"
#include "../../machine/ptm6840.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 6000000
#define SND_XTAL 3579545
#define LINES 256
#define FRAME_MHZ 60000
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static const uint8_t *s_bgrom;
static rbx_gfx s_gbg, s_gfg, s_gtxt, s_gspr;
static int s_port[2];
static m6809_t s_snd;
static ptm6840_t s_ptm;
static ay8910_t s_ay;
static int32_t *s_mix, *s_mix2;
static int s_mix_cap;

// (68000 memory as host-order 16-bit words, as m68k_bus maps it)
struct gn_state {
	uint8_t ram[0x4000], txtram[0x800], spr[0x800], pal[0x800], fgram[0x4000];
	uint16_t vregs[8];
	uint8_t zram[0x800];
	uint8_t latch, layers_ctrl, flip, pad_;
	int64_t snd_t, ptm_time;
	uint64_t cpu_frac, snd_frac, ym_frac, ay_frac;
	uint8_t state_end;
};
static struct gn_state *s_bp;
#define b (*s_bp)

static struct {
	uint16_t txtram[0x400], spr[0x400], pal[0x400], fgram[0x2000];
	uint16_t vregs[8];
	uint8_t layers_ctrl, flip;
} *s_snap;

// ---- 68000 ----
static uint16_t io_r16(uint32_t a)
{
	if (a >= 0x060000 && a < 0x060010) return b.vregs[(a >> 1) & 7];
	if (a == 0x070000) return (uint16_t)rbx_port_read(s_port[0]);
	if (a == 0x070002) return (uint16_t)rbx_port_read(s_port[1]);
	return 0;
}
static void io_w16(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a < 0x060000 || a >= 0x060010)
		return;
	const int r = (a >> 1) & 7;
	b.vregs[r] = (uint16_t)((b.vregs[r] & ~mask) | (v & mask));
	const uint16_t d = b.vregs[r];
	switch (r) {
	case 4: b.layers_ctrl = (uint8_t)d; break;
	case 6: b.flip = !(d & 1); break;
	case 7:
		b.latch = (uint8_t)d;
		m6809_set_nmi(&s_snd, 1);   // (pulse_input_line(NMI))
		m6809_set_nmi(&s_snd, 0);
		break;
	}
}
static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v) { io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00); }
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x01ffff, s_rom, s_rom_size < 0x20000 ? s_rom_size : 0x20000, 1, 0);
	m68k_bus_map(0x020000, 0x023fff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x030000, 0x0307ff, b.txtram, sizeof(b.txtram), 1, 1);
	m68k_bus_map(0x040000, 0x0407ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x050000, 0x0507ff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x068000, 0x06bfff, b.fgram, sizeof(b.fgram), 1, 1);
}

// ---- sound ----
static void ptm_sync(void)
{
	if (s_snd.cycles > b.ptm_time) {
		ptm6840_advance(&s_ptm, (int32_t)(s_snd.cycles - b.ptm_time));
		b.ptm_time = s_snd.cycles;
	}
}
static void ptm_out1(void *u, int state) { (void)u; m6809_set_irq(&s_snd, state); }

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x0800 && a < 0x0808) {
		ptm_sync();
		return ptm6840_read(&s_ptm, a & 7);
	}
	if (a == 0x1800) return b.latch;
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x0800 && a < 0x0808) {
		ptm_sync();
		ptm6840_write(&s_ptm, a & 7, v);
	} else if (a == 0x2000 || a == 0x2001)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0x2800 || a == 0x2801)
		ay8910_write(&s_ay, a & 1, v);
}

static void run_snd(int64_t target)
{
	while (s_snd.cycles < target) {
		ptm_sync();
		const int32_t nx = ptm6840_next(&s_ptm);
		int64_t e = target;
		if (nx != INT32_MAX && b.ptm_time + nx < e)
			e = b.ptm_time + nx;
		if (e <= s_snd.cycles)
			e = s_snd.cycles + 1;
		m6809_run_until(&s_snd, e);
	}
	ptm_sync();
}

// ---- video ----
// MAME's tilemap flip: about the visible area (x 0-255, y 16-239: extents 256 and 256); W and H powers of 2
static void draw_scroll_layer(int bg)
{
	const int W = bg ? 8192 : 4096, H = 512;
	const int scy = s_snap->vregs[bg ? 2 : 0], scx = s_snap->vregs[bg ? 3 : 1];
	const int flip = s_snap->flip;
	const rbx_gfx *g = bg ? &s_gbg : &s_gfg;
	const uint16_t cb = bg ? 768 : 512;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		const int ly = (flip ? 255 - sy + scy : sy + scy) & (H - 1);
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (flip ? 255 - x + scx : x + scx) & (W - 1);
			const uint32_t ti = (uint32_t)(lx >> 4) * 32 + (uint32_t)(ly >> 4);   // (TILEMAP_SCAN_COLS, 32 rows)
			const uint32_t code = bg ? (uint32_t)s_bgrom[2 * ti] << 8 | s_bgrom[2 * ti + 1] : s_snap->fgram[ti];
			const uint8_t p = g->pix[(code % g->count) * 256 + (ly & 15) * 16 + (lx & 15)];
			if (bg || p != 15)
				d[x] = (uint16_t)(cb + (code >> 12) * 16 + p);
		}
	}
}

static void draw_text(void)
{
	const int flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		const int ly = flip ? 255 - sy : sy;
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = flip ? 255 - x : x;
			const uint16_t code = s_snap->txtram[(ly >> 3) * 32 + (lx >> 3)];
			const uint8_t p = s_gtxt.pix[(code % s_gtxt.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (p != 15)
				d[x] = (uint16_t)((code >> 12) * 16 + p);
		}
	}
}

static void draw_sprites(void)
{
	for (int o = 0; o < 0x400; o += 4) {
		int y = s_snap->spr[o], x = s_snap->spr[o + 1];
		const uint32_t code = s_snap->spr[o + 2];
		const uint16_t attr = s_snap->spr[o + 3];
		int fx = (code & 0x4000) != 0, fy = (code & 0x8000) != 0;
		x = (x & 0xff) - (x & 0x100);
		y = (y & 0xff) - (y & 0x100);
		if (s_snap->flip) {
			x = 240 - x;
			y = 240 - y;
			fx = !fx;
			fy = !fy;
		}
		const uint8_t *src = s_gspr.pix + ((code & 0x3fff) % s_gspr.count) * 256;
		const uint16_t cb = (uint16_t)(256 + (attr >> 12) * 16);
		for (int j = 0; j < 16; j++) {
			const int yy = y + j - VIS_Y0;
			if (yy < 0 || yy >= VIS_H) continue;
			uint16_t *d = rbx_video.bitmap + yy * rbx_video.pitch;
			const uint8_t *r = src + (fy ? 15 - j : j) * 16;
			for (int i = 0; i < 16; i++) {
				const int xx = x + i;
				if (xx < 0 || xx >= VIS_W) continue;
				const uint8_t p = r[fx ? 15 - i : i];
				if (p != 15)
					d[xx] = (uint16_t)(cb + p);
			}
		}
	}
}

static void gn_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // (RGBx 444)
		const uint16_t w = s_snap->pal[i];
		rbx_video.palette[i] = ((w >> 12) & 15) * 0x110000u | ((w >> 8) & 15) * 0x1100u | ((w >> 4) & 15) * 0x11u;
	}
	const uint8_t lc = s_snap->layers_ctrl;
	if (lc & 1)
		draw_scroll_layer(1);
	else
		for (int y = 0; y < VIS_H; y++)
			memset(rbx_video.bitmap + y * rbx_video.pitch, 0, VIS_W * sizeof(uint16_t));
	if (lc & 2)
		draw_scroll_layer(0);
	if (lc & 8)
		draw_sprites();
	if (lc & 4)
		draw_text();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->txtram, b.txtram, sizeof(b.txtram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->fgram, b.fgram, sizeof(b.fgram));
	memcpy(s_snap->vregs, b.vregs, sizeof(b.vregs));
	s_snap->layers_ctrl = b.layers_ctrl;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void gn_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0, n2 = 0;
	// (MAME's time 0 is the start of a vblank: a frame runs to the next one, where the screen is drawn and the
	// interrupt comes)
	for (int line = 0; line < LINES; line++) {
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		run_snd(b.snd_t += rbx_line_cycles(&b.snd_frac, SND_XTAL, FRAME_MHZ * 4, LINES));
		const uint32_t c = (uint32_t)rbx_line_cycles(&b.ym_frac, SND_XTAL, FRAME_MHZ, LINES);
		n += rbx_ym_advance(0, c, s_mix + n, s_mix_cap - n);
		n2 += ay8910_render(&s_ay, (uint32_t)rbx_line_cycles(&b.ay_frac, SND_XTAL / 2, FRAME_MHZ, LINES), s_mix2 + n2,
		                    s_mix_cap - n2);
	}
	vblank_capture();
	m68k_bus_hold_irq(1);
	if (n && n2)   // (the PSG onto the Y8950's samples, nearest)
		for (int i = 0; i < n; i++)
			s_mix[i] += s_mix2[(int)((int64_t)i * n2 / n)];
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	memset(s_mix2, 0, sizeof(int32_t) * (size_t)n2);
}

static void snd_setup(void)
{
	m6809_init(&s_snd);
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	for (int p = 0; p < 8; p++)
		s_snd.rpage[p] = s_snd.wpage[p] = b.zram + p * 256;
	for (int p = 0x40; p < 0x100; p++)
		s_snd.rpage[p] = s_zrom + p * 256;
}

static void gn_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct gn_state, state_end));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	snd_setup();
	m6809_reset(&s_snd);
	memset((uint8_t *)&s_ptm + PTM6840_STATE_OFFSET, 0, PTM6840_STATE_SIZE);
	ptm6840_reset(&s_ptm);
	ay8910_reset(&s_ay);
	rbx_ym_reset(0);
}

static int gn_supported(const char *machine) { return !strcmp(machine, "ginganin"); }

static void gn_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gtxt);
	rbx_gfx_free(&s_gspr);
	free(s_mix);
	free(s_mix2);
	s_mix = s_mix2 = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int gn_init(const rbx_game *g)
{
	free(s_bp);
	s_bp = (struct gn_state *)calloc(1, sizeof(*s_bp));
	if (!s_bp) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t s1, s2, s3, s4, s5, s6;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *bg = rbx_region("bgtiles", &s1), *fg = rbx_region("fgtiles", &s2), *txt = rbx_region("txttiles", &s3),
	              *spr = rbx_region("sprites", &s4);
	s_bgrom = rbx_region("bgrom", &s5);
	const uint8_t *adpcm = rbx_region("ymsnd", &s6);
	if (!s_rom || !s_zrom || s_zrom_size < 0x10000 || !bg || !fg || !txt || !spr || !s_bgrom || s5 < 0x8000 || !adpcm) {
		rbx_fail("%s: ROM regions missing", g->set);
		gn_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{	// gfx_8x8x4_packed_msb, gfx_8x8x4_col_2x2_group_packed_msb
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static const uint32_t x8[8] = { 0, 4, 8, 12, 16, 20, 24, 28 }, y8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		uint32_t x16[16], y16[16];
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)((i & 7) * 4 + (i >> 3) * 512);
			y16[i] = (uint32_t)((i & 7) * 32 + (i >> 3) * 256);
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 256 }, l16 = { 16, 16, 4, pl, x16, y16, 1024 };
		if (rbx_gfx_decode(&s_gbg, &l16, bg, s1) || rbx_gfx_decode(&s_gfg, &l16, fg, s2) ||
		    rbx_gfx_decode(&s_gtxt, &l8, txt, s3) || rbx_gfx_decode(&s_gspr, &l16, spr, s4)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			gn_exit();
			return -1;
		}
	}
	memset(&s_ptm, 0, sizeof(s_ptm));
	s_ptm.out[0] = ptm_out1;
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_Y8950;
	yc.clock = SND_XTAL;
	yc.adpcmb = adpcm;
	yc.adpcmb_size = s6;
	yc.gain[0] = 256;   // (1.0)
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: sound init failed", g->set);
		gn_exit();
		return -1;
	}
	const uint32_t rate = rbx_ym_rate(0);
	// the PSG at about the Y8950's rate, put onto its samples at the frame end
	int div = (int)((SND_XTAL / 2 / 8 + rate / 2) / rate);
	if (div < 1) div = 1;
	ay8910_init(&s_ay, AY8910_TYPE_YM2149, SND_XTAL / 2, AY8910_LEGACY_OUTPUT, 26, div, 0);   // (0.10)
	const uint32_t arate = ay8910_rate(&s_ay);
	s_mix_cap = (int)((rate > arate ? rate : arate) / 50) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix2 = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_mix2 || !s_snap || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		gn_exit();
		return -1;
	}
	s_port[0] = rbx_port_find("P1_P2");
	s_port[1] = rbx_port_find("DSW");
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	gn_reset();
	return 0;
}

static int gn_state(void *ctx, int load)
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
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "ginganin", &b, (uint32_t)offsetof(struct gn_state, state_end));
	rc |= rbx_state_io(ctx, "gn_snd", &s_snd, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "gn_ptm", (uint8_t *)&s_ptm + PTM6840_STATE_OFFSET, (uint32_t)PTM6840_STATE_SIZE);
	rc |= rbx_state_io(ctx, "gn_ay", &s_ay, ay8910_state_size());
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gn_save(void *ctx) { return gn_state(ctx, 0); }
static int gn_load(void *ctx) { return gn_state(ctx, 1); }

const rbx_driver rbx_drv_ginganin = { "Jaleco Ginga NinkyouDen", gn_init, gn_exit, gn_reset, gn_frame, gn_save, gn_load,
                                      gn_supported, gn_render, NULL };
