/*  Orca's OVG-40c boards (Zodiack, Dog Fight, Moguchan, The Percussor, The Bounty). Ported from MAME 0.289
    src/mame/orca/zodiack.cpp and orca40c.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari, Nicola Salmoria).
    Two Z80s at 3.072 MHz: the main one (NMI and / or IRQ at vblank, masked), the sound one with an AY-3-8910 (IRQ
    while the main CPU's command is pending, an NMI 4 or 8 times a frame chosen through the AY's port A). Video: a 1 bpp
    back layer and a 2 bpp front layer with a scroll and a colour a column, 16x16 2 bpp sprites and one-pixel bullets;
    a PROM palette through a lookup. 256 x 224 at 60.6 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK 3072000
#define AY_CLOCK 1536000
#define FPS_MHZ 60606   // (6.144 MHz / 396 / 256)
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224

static int s_percuss;
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_g1, s_g2, s_gspr;
static uint8_t s_bullet[7];   // (the bullet's 7 x 1 pixels, from the character ROM as MAME's bulletlayout)
static uint32_t s_pens[0x32];
static int s_port_dsw0, s_port_dsw1, s_port_in0, s_port_in1;
static ay8910_t s_ay;
static z80 s_main, s_sub;
static int32_t s_mix[2048];
static int s_mix_n;

static struct zodiack_state {
	uint8_t ram[0x800], vram[0x400], vram2[0x400], attr[0x40], spr[0x20], bul[0x20], ram2[0x380], sram[0x400];
	uint8_t latch0, latch1, latch0_pending, main_nmi_en, main_irq_en, snd_nmi_en, snd_nmi_freq, flip;
	int main_irq, snd_irq;
	uint32_t snd_nmi_lines;   // (lines from the last sound NMI)
	uint64_t frac_m, frac_s, ay_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x400], vram2[0x400], attr[0x40], spr[0x20], bul[0x20], flip;
} *s_snap;

// ---- the main CPU ----
static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x5000 || (a >= 0xc000 && a < 0xd000))
		return a < s_rom_size ? s_rom[a] : 0xff;
	if (a >= 0x5800 && a < 0x6000)
		return b.ram[a - 0x5800];
	switch (a) {
	case 0x6081: return (uint8_t)rbx_port_read(s_port_dsw0);
	case 0x6082: return (uint8_t)rbx_port_read(s_port_dsw1);
	case 0x6083: return (uint8_t)rbx_port_read(s_port_in0);
	case 0x6084: return (uint8_t)rbx_port_read(s_port_in1);
	case 0x6090: return b.latch1;
	}
	if (a >= 0x9000 && a < 0x9040) return b.attr[a - 0x9000];
	if (a >= 0x9040 && a < 0x9060) return b.spr[a - 0x9040];
	if (a >= 0x9060 && a < 0x9080) return b.bul[a - 0x9060];
	if (a >= 0x9080 && a < 0x9400) return b.ram2[a - 0x9080];
	if (a >= 0xa000 && a < 0xa400) return b.vram[a - 0xa000];
	if (a >= 0xb000 && a < 0xb400) return b.vram2[a - 0xb000];
	return 0xff;
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x5800 && a < 0x6000) { b.ram[a - 0x5800] = v; return; }
	switch (a) {
	case 0x6090: b.latch0 = v; b.latch0_pending = 1; return;
	case 0x7100: b.main_nmi_en = (uint8_t)((v & 1) ^ 1); return;
	case 0x7200: b.flip = (uint8_t)(~v & 1); return;
	case 0x8000: b.main_irq_en = v & 1; return;
	}
	if (a >= 0x9000 && a < 0x9040) b.attr[a - 0x9000] = v;
	else if (a >= 0x9040 && a < 0x9060) b.spr[a - 0x9040] = v;
	else if (a >= 0x9060 && a < 0x9080) b.bul[a - 0x9060] = v;
	else if (a >= 0x9080 && a < 0x9400) b.ram2[a - 0x9080] = v;
	else if (a >= 0xa000 && a < 0xa400) b.vram[a - 0xa000] = v;
	else if (a >= 0xb000 && a < 0xb400) b.vram2[a - 0xb000] = v;
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return a < s_srom_size ? s_srom[a] : 0xff;
	if (a < 0x2400)
		return b.sram[a - 0x2000];
	if (a == 0x6000) {
		b.latch0_pending = 0;
		return b.latch0;
	}
	return 0xff;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2400)
		b.sram[a - 0x2000] = v;
	else if (a == 0x4000)
		b.snd_nmi_en = v & 1;
	else if (a == 0x6000)
		b.latch1 = v;
}
static void snd_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 1)
		ay8910_write(&s_ay, p & 1, v);
}
static void ay_porta_w(void *u, uint8_t v)   // (the sound NMI's rate: off, 4 or 8 a frame)
{
	(void)u;
	if (v != b.snd_nmi_freq && (v == 0 || v == 0xc0 || v == 0xe0)) {
		b.snd_nmi_freq = v;
		b.snd_nmi_lines = 0;
	}
}

// ---- video ----
static void zd_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = VIS_Y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = flip ? 255 - x : x;
			// the back layer (1 bpp, opaque)
			const int by = flip ? 255 - sy : sy;
			const int bi = (by >> 3) * 32 + (lx >> 3);
			const int bcol = (s_snap->attr[(lx >> 3) << 1 | 1] >> 4) & 7;
			const uint8_t bp = s_g1.pix[rbx_wrap(s_snap->vram2[bi], s_g1.count) * 64 + (by & 7) * 8 + (lx & 7)];
			uint16_t pen = (uint16_t)(0x20 + bcol * 2 + bp);
			// the front layer (2 bpp, pen 0 clear): its column's scroll (MAME's flipped colscroll as galaxian's)
			const int col = lx >> 3, s = s_snap->attr[col * 2];
			const int fy = flip ? 255 - ((sy - s) & 255) : (sy + s) & 255;
			const int fi = (fy >> 3) * 32 + col;
			const uint8_t fp = s_g2.pix[rbx_wrap(s_snap->vram[fi], s_g2.count) * 64 + (fy & 7) * 8 + (lx & 7)];
			if (fp)
				pen = (uint16_t)((s_snap->attr[col << 1 | 1] & 7) * 4 + fp);
			d[x] = pen;
		}
	}
	for (int offs = 0; offs < 0x20; offs += 4) {   // the bullets
		const int sx = s_snap->bul[offs + 3] + 7;
		int sy = s_snap->bul[offs + 1];
		if (!(flip && s_percuss))
			sy = 255 - sy;
		const int y = sy - VIS_Y0;
		if (y < 0 || y >= VIS_H)
			continue;
		for (int k = 0; k < 7; k++)
			if (s_bullet[k] && sx + k >= 0 && sx + k < 256)
				bm[y * pitch + sx + k] = 0x31;
	}
	for (int offs = 0x1c; offs >= 0; offs -= 4) {   // the sprites
		const uint8_t *r = s_snap->spr + offs;
		const int sx = 240 - r[3];
		int sy = 240 - r[0];
		const int flipx = !(r[1] & 0x40);
		int flipy = (r[1] & 0x80) != 0;
		if (flip && s_percuss) {
			sy = 240 - sy;
			flipy = !flipy;
		}
		const uint8_t *t = s_gspr.pix + rbx_wrap(r[1] & 0x3f, s_gspr.count) * 256;
		const int color = r[2] & 7;
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy - VIS_Y0;
			if (y < 0 || y >= VIS_H)
				continue;
			const uint8_t *row = t + (flipy ? 15 - yy : yy) * 16;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx;
				const uint8_t p = row[flipx ? 15 - xx : xx];
				if (p && x >= 0 && x < 256)
					bm[y * pitch + x] = (uint16_t)(color * 4 + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->vram2, b.vram2, sizeof(b.vram2));
	memcpy(s_snap->attr, b.attr, sizeof(b.attr));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->bul, b.bul, sizeof(b.bul));
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void zd_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			if (b.main_nmi_en)
				z80_gen_nmi(&s_main);
			if (b.main_irq_en)
				b.main_irq = 1;
		}
		if (b.snd_nmi_freq) {   // (a period of a frame / 4 or / 8: every 64 or 32 lines)
			const uint32_t period = b.snd_nmi_freq == 0xc0 ? LINES / 4 : LINES / 8;
			if (++b.snd_nmi_lines >= period) {
				b.snd_nmi_lines = 0;
				if (b.snd_nmi_en)
					z80_gen_nmi(&s_sub);
			}
		}
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&b.frac_m, CLOCK, FPS_MHZ, LINES), &b.main_irq, 1);
		b.snd_irq = b.latch0_pending;
		z80_run(&s_sub, s_sub.cyc + (unsigned long)rbx_line_cycles(&b.frac_s, CLOCK, FPS_MHZ, LINES), &b.snd_irq, 0);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay, ac, s_mix + s_mix_n, 2048 - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void zd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = no_in;
	s_main.port_out = no_out;
	z80_init(&s_sub);
	s_sub.read_byte = snd_r;
	s_sub.write_byte = snd_w;
	s_sub.port_in = no_in;
	s_sub.port_out = snd_out;
	ay8910_reset(&s_ay);
	s_mix_n = 0;
}

static int zd_supported(const char *machine)
{
	return !strncmp(machine, "zodiack", 7) || !strncmp(machine, "percuss", 7);
}

static void zd_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_g1);
	rbx_gfx_free(&s_g2);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
}

static int zd_init(const rbx_game *g)
{
	s_percuss = !strncmp(g->machine, "percuss", 7);
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	uint32_t vs = 0, ps = 0;
	const uint8_t *v = rbx_region("videopcb", &vs), *prom = rbx_region("videopcb:proms", &ps);
	if (!s_rom || !s_srom || !v || vs < 0x2800 || !prom || ps < 0x30) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	{   // the PROM's 48 colours through MAME's lookup
		uint32_t ind[0x31];
		for (int i = 0; i < 0x30; i++) {
			const uint8_t c = prom[i];
			const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
			const int gg = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
			const int bl = 0x47 * ((c >> 6) & 1) + 0x97 * ((c >> 7) & 1);
			ind[i] = (uint32_t)(r << 16 | gg << 8 | bl);
		}
		ind[0x30] = 0xffffff;
		for (int i = 0; i < 0x20; i++)
			s_pens[i] = ind[(i & 3) ? i : 0];
		for (int i = 0; i < 0x10; i += 2) {
			s_pens[0x20 + i] = ind[32 + i / 2];
			s_pens[0x21 + i] = ind[40 + i / 2];
		}
		s_pens[0x30] = ind[0];
		s_pens[0x31] = ind[0x30];
	}
	{
		static const uint32_t p1[1] = { 0 }, p2[2] = { 0, 512 * 8 * 8 }, ps2[2] = { 0, 128 * 32 * 8 };
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const rbx_gfx_layout l1 = { 8, 8, 1, p1, x8, y8, 64 }, l2 = { 8, 8, 2, p2, x8, y8, 64 },
		                     ls = { 16, 16, 2, ps2, sx, sy, 256 };
		if (rbx_gfx_decode(&s_g1, &l1, v, 256 * 8) || rbx_gfx_decode(&s_gspr, &ls, v + 0x800, 64 * 32) ||
		    rbx_gfx_decode(&s_g2, &l2, v + 0x1000, 256 * 8)) {
			rbx_fail("%s: out of memory", g->set);
			zd_exit();
			return -1;
		}
		static const int bx[7] = { 3, 7, 7, 7, 7, 7, 7 };   // (bulletlayout: plane 10*8*8, row 1*8)
		for (int k = 0; k < 7; k++) {
			const uint32_t bit = 10 * 8 * 8 + (uint32_t)bx[k] + 8;
			s_bullet[k] = (uint8_t)((v[bit >> 3] >> (7 - (bit & 7))) & 1);
		}
	}
	s_port_dsw0 = rbx_port_find("DSW0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 128, 4, 0);   // (0.50)
	s_ay.port_a_write = ay_porta_w;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(256, VIS_H, 0x32)) {
		rbx_fail("%s: out of memory", g->set);
		zd_exit();
		return -1;
	}
	zd_reset();
	return 0;
}

static int zd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "zodiack", &b, (uint32_t)offsetof(struct zodiack_state, state_end));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		m.read_byte = main_r;
		m.write_byte = main_w;
		m.port_in = no_in;
		m.port_out = no_out;
		s.read_byte = snd_r;
		s.write_byte = snd_w;
		s.port_in = no_in;
		s.port_out = snd_out;
		s_main = m;
		s_sub = s;
	}
	return rc ? -1 : 0;
}

static int zd_save(void *ctx) { return zd_state(ctx, 0); }
static int zd_load(void *ctx) { return zd_state(ctx, 1); }

const rbx_driver rbx_drv_zodiack = { "Orca OVG-40c", zd_init, zd_exit, zd_reset, zd_frame, zd_save, zd_load,
                                     zd_supported, zd_render, NULL };
