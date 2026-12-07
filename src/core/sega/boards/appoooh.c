/*  Sanritsu / Sega Appoooh hardware (Appoooh, Robo Wres 2001 and its bootleg).
    Ported from MAME 0.289 src/mame/sanritsu/appoooh.cpp (BSD-3-Clause, copyright-holders: Tatsuyuki Satoh).
    One Z80 at 18.432 MHz / 6 (Robo Wres 2001: the Sega 315-5179 encrypted Z80; the bootleg's opcodes in a ROM of their
    own), NMI at VBLANK (masked), a 2 x 0x6000 ROM bank at 0xa000. Three SN76489A (0.30 each) and an MSM5205 at
    384 kHz, 6 kHz (0.50) fed from the ADPCM ROM until a 0x70 byte. Two 32 x 32 tilemaps of 8x8 3 bpp tiles (the
    front one transparent pen 0), two sets of 8 16x16 3 bpp sprites; the priority bits order them. 256 x 256 lines at
    60 Hz, visible 256 x 224.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../sound/msm5205.h"
#include "../../machine/segacrpt.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3072000u          // (18.432 MHz / 6)
#define LINE_CYC 200             // (60 Hz, 256 lines)
#define LINES 256
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define FRAME_MHZ 60000
#define SN_DIV 32
#define SN_GAIN 77               // (0.30)
#define MSM_HZ 384000u

enum { M_APPOOOH, M_ROBOWRES, M_ROBOWRESB };
static int s_m;
static uint8_t *s_rom, *s_adpcm;
static uint32_t s_rom_size, s_adpcm_size;
static uint8_t *s_ops;           // (Robo Wres: the opcodes, 64 KB; NULL: none)
static rbx_gfx s_chr[2], s_spr[2];
static uint32_t s_pens[512];
static int s_port[4];
static sn76496_t s_sn[3];
static msm5205_t s_msm;
static z80 s_cpu;
static const uint8_t *s_map[256];
static int32_t s_mix[1024];
static uint32_t s_spritebase;

static struct appoooh_state {
	uint8_t ram[0x1000], vram[0x1000];   // (0xe000 work RAM, 0xf000 sprites / tiles / colours)
	uint8_t priority, nmi_mask, flip, bank, scroll;
	uint32_t adpcm_address;
	uint8_t adpcm_playing;
	uint32_t msm_acc;
	uint64_t tq;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x1000];
	uint8_t priority, flip;
} *s_snap;

static void set_bank(int bank)
{
	b.bank = (uint8_t)bank;
	const uint32_t base = 0xa000 + 0x6000u * (uint32_t)bank;
	for (uint32_t p = 0; p < 0x40; p++)
		s_map[0xa0 + p] = base + p * 256 + 256 <= s_rom_size ? s_rom + base + p * 256 : NULL;
	if (s_ops && base + 0x4000 <= s_rom_size)
		memcpy(s_ops + 0xa000, s_rom + base, 0x4000);
}

static void out_w(uint8_t v)
{
	b.nmi_mask = v & 1;
	b.flip = (v >> 1) & 1;
	b.priority = (v >> 4) & 3;
	const int bank = (v >> 6) & 1;
	if (bank != b.bank)
		set_bank(bank);
}

static void adpcm_int(void)   // (the MSM5205's VCK)
{
	if (!b.adpcm_playing)
		return;
	const uint8_t data = s_adpcm[rbx_wrap(b.adpcm_address / 2, s_adpcm_size)];
	if (data == 0x70) {
		msm5205_reset_w(&s_msm, 1);
		b.adpcm_playing = 0;
	} else {
		msm5205_data_w(&s_msm, (b.adpcm_address & 1) ? data & 0x0f : data >> 4);
		b.adpcm_address = (b.adpcm_address + 1) & 0x1ffff;
	}
}

static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xa000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xe000) {
		const uint32_t o = 0xa000 + 0x6000u * b.bank + (a - 0xa000u);
		return o < s_rom_size ? s_rom[o] : 0;
	}
	if (a < 0xf000) return b.ram[a - 0xe000];
	return b.vram[a - 0xf000];
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xe000) return;
	if (a < 0xf000) b.ram[a - 0xe000] = v;
	else b.vram[a - 0xf000] = v;
}
static uint8_t io_r(z80 *z, uint8_t p)
{
	(void)z;
	const int i = p == 0 ? 0 : p == 1 ? 1 : p == 3 ? 3 : p == 4 ? 2 : -1;
	return i >= 0 && s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff;
}
static void io_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 2) sn76496_write(&s_sn[p], v);
	else if (p == 3) {   // adpcm_w
		b.adpcm_address = ((uint32_t)v << 8) * 2;
		msm5205_reset_w(&s_msm, 0);
		b.adpcm_playing = 1;
	} else if (p == 4) out_w(v);
	else if (p == 5) b.scroll = v;
}

// ---- video ----
// a tilemap (scrolldy 8: the map's row y - 8 at screen y; flipped, turned around the visible area's centre)
static void draw_layer(uint16_t *bm, int pitch, int which, int opaque)
{
	const uint8_t *vr = s_snap->vram + 0x020 + which * 0x800, *cr = s_snap->vram + 0x420 + which * 0x800;
	const rbx_gfx *g = &s_chr[which];
	const uint32_t base = which ? 256 : 0;
	const int flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		const int ly = flip ? 255 - ((sy + 8) & 255) : (sy - 8) & 255;
		const int row = (ly >> 3) * 32, py = (ly & 7) * 8;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = flip ? 255 - x : x;
			const int i = row + (lx >> 3);
			if (i >= 0x3e0)
				continue;   // (row 31: past the video RAM, never visible)
			const uint8_t c = cr[i];
			const uint32_t code = vr[i] + 256u * ((c >> 5) & 7);
			const int px = (c & 0x10) ? 7 - (lx & 7) : lx & 7;
			const uint8_t p = g->pix[rbx_wrap(code, g->count) * 64 + py + px];
			if (opaque || p)
				d[x] = (uint16_t)(base + (c & 0x0f) * 8 + p);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch, int which)
{
	const uint8_t *spr = s_snap->vram + which * 0x800;
	const rbx_gfx *g = &s_spr[which];
	const uint32_t base = which ? 256 : 0;
	const int flipy = s_snap->flip;
	for (int offs = 0x20 - 4; offs >= 0; offs -= 4) {
		int sy = 240 - spr[offs];
		const uint32_t code = s_spritebase + (spr[offs + 1] >> 2) + ((spr[offs + 2] >> 5) & 7) * 0x40u;
		const uint32_t color = base + (spr[offs + 2] & 0x0f) * 8u;
		int sx = spr[offs + 3];
		int flipx = spr[offs + 1] & 1;
		if (sx >= 248)
			sx -= 256;
		if (flipy) {
			sx = 239 - sx;
			sy = 239 - sy;
			flipx = !flipx;
		}
		const uint8_t *t = g->pix + rbx_wrap(code, g->count) * 256;
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy - VIS_Y0;
			if (y < 0 || y >= VIS_H)
				continue;
			const uint8_t *src = t + (flipy ? 15 - yy : yy) * 16;
			uint16_t *d = bm + y * pitch;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				const uint8_t p = src[flipx ? 15 - xx : xx];
				if (p && x >= 0 && x < VIS_W)
					d[x] = (uint16_t)(color + p);
			}
		}
	}
}

static void appoooh_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int pri = s_snap->priority;
	draw_layer(bm, pitch, 1, 1);
	if (pri == 0)   // (the front layer behind the sprites)
		draw_layer(bm, pitch, 0, 0);
	if (pri == 1) {
		draw_sprites(bm, pitch, 0);
		draw_sprites(bm, pitch, 1);
	} else {
		draw_sprites(bm, pitch, 1);
		draw_sprites(bm, pitch, 0);
	}
	if (pri != 0)
		draw_layer(bm, pitch, 0, 0);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	s_snap->priority = b.priority;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void appoooh_frame(void)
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
		const uint32_t rate = sn76496_rate(&s_sn[0]);
		for (int i = 0; i < n; i++) {   // (MSM5205 0.50)
			b.msm_acc += MSM_HZ;
			const uint32_t k = b.msm_acc / rate;
			b.msm_acc -= k * rate;
			msm5205_advance(&s_msm, k);
			rbx_audio_put(s_mix[i] + msm5205_output(&s_msm) / 2);
		}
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
	z->op_rom = s_ops;
}

static void appoooh_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	for (int i = 0; i < 3; i++)
		sn76496_reset(&s_sn[i]);
	msm5205_reset(&s_msm);
	set_bank(0);
	out_w(0);
}

static int machine_of(const char *machine)
{
	return !strcmp(machine, "appoooh") ? M_APPOOOH : !strcmp(machine, "robowrese") ? M_ROBOWRES
	     : !strcmp(machine, "robowres:robowresb") ? M_ROBOWRESB : -1;
}
static int appoooh_supported(const char *machine) { return machine_of(machine) >= 0; }

static void appoooh_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 2; i++) {
		rbx_gfx_free(&s_chr[i]);
		rbx_gfx_free(&s_spr[i]);
	}
	free(s_ops);
	s_ops = NULL;
	free(s_snap);
	s_snap = NULL;
}

static void palette_init(const uint8_t *prom)
{
	for (int i = 0; i < 512; i++) {
		const uint8_t pen = (uint8_t)((prom[0x20 + i] & 0x0f) | (s_m == M_APPOOOH && i >= 0x100 ? 0x10 : 0x00));
		const uint8_t c = prom[pen];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int bl = 0x52 * ((c >> 6) & 1) + 0xad * ((c >> 7) & 1);
		s_pens[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
}

static int appoooh_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_spritebase = s_m == M_APPOOOH ? 0 : 0x200;
	uint32_t g1s = 0, g2s = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_adpcm = rbx_region("adpcm", &s_adpcm_size);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = rbx_region("gfx2", &g2s), *prom = rbx_region("proms", &ps);
	if (!s_rom || s_rom_size < 0x14000 || !s_adpcm || !s_adpcm_size || !g1 || !g2 || g1s % 3 || g2s != g1s || !prom ||
	    ps < 0x220) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	palette_init(prom);
	if (s_m != M_APPOOOH) {
		s_ops = calloc(1, 0x10000);
		if (!s_ops) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		if (s_m == M_ROBOWRES)
			segacrpt_decode("315-5179", s_rom, s_ops);
		else if (s_rom_size >= 0x24000)
			memcpy(s_ops, s_rom + 0x1c000, 0x8000);   // (init_robowresb)
		memcpy(s_ops + 0x8000, s_rom + 0x8000, 0x2000);
	}
	{
		const uint32_t third = g1s / 3;
		const uint32_t pl[3] = { 2 * third * 8, third * 8, 0 };
		static const uint32_t cx[8] = { 7, 6, 5, 4, 3, 2, 1, 0 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sx[16] = { 7, 6, 5, 4, 3, 2, 1, 0, 71, 70, 69, 68, 67, 66, 65, 64 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const rbx_gfx_layout lc = { 8, 8, 3, pl, cx, cy, 64 }, ls = { 16, 16, 3, pl, sx, sy, 256 };
		if (rbx_gfx_decode(&s_chr[0], &lc, g1, third) || rbx_gfx_decode(&s_chr[1], &lc, g2, third) ||
		    rbx_gfx_decode(&s_spr[0], &ls, g1, third) || rbx_gfx_decode(&s_spr[1], &ls, g2, third)) {
			rbx_fail("%s: out of memory", g->set);
			appoooh_exit();
			return -1;
		}
	}
	static const char *const ports[4] = { "P1", "P2", "BUTTON3", "DSW1" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(ports[i]);
	for (int i = 0; i < 3; i++)
		sn76496_init(&s_sn[i], CPU_HZ, SN76489A_CONFIG, SN_GAIN, SN_DIV, 0);
	msm5205_init(&s_msm, MSM_HZ, MSM5205_S64_4B, adpcm_int);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(sn76496_rate(&s_sn[0])) || rbx_video_setup(VIS_W, VIS_H, 512)) {
		rbx_fail("%s: out of memory", g->set);
		appoooh_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0xa0; p++)
		s_map[p] = s_rom + p * 256;
	appoooh_reset();
	return 0;
}

static int appoooh_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "appoooh", &b, (uint32_t)offsetof(struct appoooh_state, state_end));
	for (int i = 0; i < 3; i++) {
		static const char *const n[3] = { "sn0", "sn1", "sn2" };
		rc |= rbx_state_io(ctx, n[i], &s_sn[i], sn76496_state_size());
	}
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
		set_bank(b.bank);
	}
	return rc ? -1 : 0;
}

static int appoooh_save(void *ctx) { return appoooh_state_io(ctx, 0); }
static int appoooh_load(void *ctx) { return appoooh_state_io(ctx, 1); }

const rbx_driver rbx_drv_appoooh = { "Sanritsu Appoooh", appoooh_init, appoooh_exit, appoooh_reset, appoooh_frame,
                                     appoooh_save, appoooh_load, appoooh_supported, appoooh_render, NULL };
