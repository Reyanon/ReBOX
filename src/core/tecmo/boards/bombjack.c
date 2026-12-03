/*  Tehkan Bomb Jack and Sega Calorie Kun vs Moguranian. Ported from MAME 0.289 src/mame/tecmo/bombjack.cpp
    (BSD-3-Clause, copyright-holders: Brad Oliver).
    A Z80 at 4 MHz (Calorie Kun: the Sega 317-0004 encrypted Z80; the bootleg: plain opcodes from its own ROM), a Z80
    at 3 MHz with three AY-3-8910 (Calorie Kun: YM2149) behind a sound latch. A 16x16 background from the map ROMs (an
    image of 16, or off), a 32x32 character layer, 24 sprites of 16x16 or 32x32, 128 colours of palette RAM (xBGR 444).
    Bomb Jack: the main CPU's NMI at vblank when enabled, the sound CPU's NMI at every vblank; Calorie Kun: an IRQ on
    both (HOLD_LINE). Not done: the watchdog (the games feed it).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"
#include "../../machine/segacrpt.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_HZ 4000000
#define SND_HZ 3000000
#define AY_HZ 1500000
#define PIX_HZ 6000000
#define HTOTAL 384
#define VTOTAL 264
#define VBSTART 240
#define VBEND 16
#define FPS_MHZ 59186                 // 6 MHz / (384 x 264)
#define LINE_MAIN 256                 // main clocks a line
#define LINE_SND 192

static int s_calorie;
static uint8_t *s_rom, *s_srom, *s_bgmap, *s_ops;
static uint32_t s_rom_size, s_srom_size, s_bgmap_size;
static rbx_gfx s_fg, s_bg, s_spr, s_spr32;
static z80 s_m, s_s;
static ay8910_t s_ay[3];
static int s_port[5];   // P1 P2 SYSTEM SW1 SW2
static uint32_t s_rate;
static int32_t s_mix[2048];
static int s_mix_n;

static struct bj_state {
	uint8_t ram[0x1000], vram[0x400], cram[0x400], spr[0x80], sprctrl[2], pal[0x100];
	uint8_t sram[0x800];
	uint8_t bg_image, flip, nmi_on, nmi_line, latch, irq_m, irq_s;
	uint64_t frac_a;
	int64_t mclk, sclk;               // (the frame's start, vblank, in each CPU's clocks)
	uint8_t state_end;
} b;

static struct { uint8_t vram[0x400], cram[0x400], spr[0x80], sprctrl[2], pal[0x100], bg_image, flip; } *s_snap;

// ---- main CPU ----
static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	const uint16_t base = s_calorie ? 0xc000 : 0x8000;
	if (a < base) return s_rom[a];
	if (!s_calorie && a >= 0xc000) return a < 0xe000 ? s_rom[a] : 0;
	const uint16_t o = (uint16_t)(a - base);
	if (o < 0x1000) return b.ram[o];
	if (o < 0x1400) return b.vram[o & 0x3ff];
	if (o < 0x1800) return b.cram[o & 0x3ff];
	if (o >= 0x1c00 && o < 0x1e00) return b.pal[o & 0xff];
	if (o >= 0x3000 && o < 0x3800) {
		switch (o & 7) {
		case 0: return (uint8_t)rbx_port_read(s_port[0]);
		case 1: return (uint8_t)rbx_port_read(s_port[1]);
		case 2: return (uint8_t)rbx_port_read(s_port[2]);
		case 4: return (uint8_t)rbx_port_read(s_port[3]);
		case 5: return (uint8_t)rbx_port_read(s_port[4]);
		default: return 0;
		}
	}
	return 0;
}
static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	const uint16_t base = s_calorie ? 0xc000 : 0x8000;
	if (a < base || (!s_calorie && a >= 0xc000))
		return;
	const uint16_t o = (uint16_t)(a - base);
	if (o < 0x1000) {
		b.ram[o] = v;
		if (s_calorie && s_ops) s_ops[0xc000 + o] = v;   // (the opcode space sees the RAM at c000-cfff)
		return;
	}
	if (o < 0x1400) { b.vram[o & 0x3ff] = v; return; }
	if (o < 0x1800) { b.cram[o & 0x3ff] = v; return; }
	if (o < 0x1a00) { b.spr[o & 0x7f] = v; return; }
	if (o < 0x1c00) { b.sprctrl[o & 1] = v & 0x0f; return; }
	if (o < 0x1e00) { b.pal[o & 0xff] = v; return; }
	if (o < 0x2000) { b.bg_image = v & 0x1f; return; }
	if (o >= 0x3000 && o < 0x3800) {
		switch (o & 7) {
		case 0:
			if (!s_calorie) {
				v &= 1;
				if (!v) b.nmi_line = 0;
				b.nmi_on = v;
			}
			break;
		case 4: b.flip = v & 1; break;
		default: break;
		}
		return;
	}
	if (o >= 0x3800 && o < 0x4000)
		b.latch = v;
}

// ---- sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (!s_calorie) {
		a &= 0x7fff;
		if (a < 0x4000) return s_srom[a];
		if (a < 0x6000) return b.sram[a & 0x7ff];
	} else {
		if (a < 0x8000) return s_srom[a & 0x3fff];
		if (a < 0xc000) return b.sram[a & 0x7ff];
	}
	const uint8_t r = b.latch;   // (soundlatch_r: read and cleared)
	b.latch = 0;
	return r;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (!s_calorie) {
		a &= 0x7fff;
		if (a >= 0x4000 && a < 0x6000) b.sram[a & 0x7ff] = v;
	} else if (a >= 0x8000 && a < 0xc000)
		b.sram[a & 0x7ff] = v;
}
static int ay_of(uint8_t p) { return (p & 0x91) >> 4 == 0 ? ((p & 0x80) ? 2 : 0) : ((p & 0x80) ? -1 : 1); }
static uint8_t s_in(z80 *z, uint8_t p)
{
	(void)z;
	const int c = ay_of(p);
	return (c >= 0 && (p & 1)) ? ay8910_data_r(&s_ay[c]) : 0;
}
static void s_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	const int c = ay_of(p);
	if (c >= 0)
		ay8910_write(&s_ay[c], p & 1, v);
}

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = pal[i * 2] | pal[i * 2 + 1] << 8;   // (xBGR 444, little-endian bytes)
	const unsigned r = v & 15, g = (v >> 4) & 15, bl = (v >> 8) & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

static void put_tile(uint16_t *bm, int pitch, const rbx_gfx *g, uint32_t code, int color, int fx, int fy, int sx, int sy,
                     int trans)
{
	const int w = g->width, h = g->height;
	const uint8_t *src = g->pix + (size_t)(code % g->count) * (size_t)(w * h);
	for (int y = 0; y < h; y++) {
		const int dy = sy + y - VBEND;
		if (dy < 0 || dy >= VBSTART - VBEND) continue;
		const uint8_t *row = src + (fy ? h - 1 - y : y) * w;
		for (int x = 0; x < w; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx > 255) continue;
			const uint8_t p = row[fx ? w - 1 - x : x];
			if (trans && !p) continue;
			bm[dy * pitch + dx] = (uint16_t)(color * 8 + p);
		}
	}
}

static void bj_render(void)
{
	for (int i = 0; i < 128; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->flip;
	for (int y = 0; y < VBSTART - VBEND; y++)
		memset(bm + y * pitch, 0, 256 * 2);
	// (a tile at map (col, row) lands at (col x size, row x size), or mirrored about 255 when flipped)
	if (s_snap->bg_image & 0x10)
		for (int t = 0; t < 256; t++) {
			const uint32_t idx = (uint32_t)t | (uint32_t)(s_snap->bg_image & 0x0f) << 9;
			const uint8_t attr = s_bgmap[(idx + 0x100) % s_bgmap_size];
			uint32_t code = s_bgmap[idx % s_bgmap_size];
			int fx = 0, fy = (attr >> 7) & 1;
			if (s_calorie) { code |= (uint32_t)((attr >> 4) & 1) << 8; fx = (attr >> 6) & 1; }
			int sx = (t & 15) * 16, sy = (t >> 4) * 16;
			if (fl) { sx = 240 - sx; sy = 240 - sy; fx ^= 1; fy ^= 1; }
			put_tile(bm, pitch, &s_bg, code, attr & 0x0f, fx, fy, sx, sy, 0);
		}
	for (int t = 0; t < 0x400; t++) {
		const uint8_t attr = s_snap->cram[t];
		uint32_t code = s_snap->vram[t] | (uint32_t)((attr >> 4) & 1) << 8;
		int fx = 0, fy = 0;
		if (s_calorie) { code |= (uint32_t)((attr >> 5) & 1) << 9; fx = (attr >> 6) & 1; fy = (attr >> 7) & 1; }
		int sx = (t & 31) * 8, sy = (t >> 5) * 8;
		if (fl) { sx = 248 - sx; sy = 248 - sy; fx ^= 1; fy ^= 1; }
		put_tile(bm, pitch, &s_fg, code, attr & 0x0f, fx, fy, sx, sy, 1);
	}
	for (int sprite = 31; sprite > 31 - HTOTAL / 16; sprite--) {   // (draw_sprites)
		const uint8_t *s = s_snap->spr + sprite * 4;
		uint32_t code = s[0];
		const uint8_t attr = s[1];
		int fx = (attr >> 6) & 1, fy = (attr >> 7) & 1, ypos = s[2], xpos = s[3];
		int large;
		if (s_calorie)
			large = (attr >> 4) & 1;
		else {
			const int idx = sprite >> 1, rev = s_snap->sprctrl[0] > s_snap->sprctrl[1];
			large = idx > s_snap->sprctrl[rev] && idx <= s_snap->sprctrl[rev ^ 1];
		}
		if (large) {
			if (sprite & 1) continue;
			code |= 0x40;
		}
		const int vpos = large ? VBSTART - 16 : VBSTART;
		ypos = (vpos + 1) - ypos;
		if (fl) { xpos = vpos - xpos; ypos = vpos - ypos; fx = !fx; fy = !fy; }
		put_tile(bm, pitch, large ? &s_spr32 : &s_spr, code, attr & 0x0f, fx, fy, xpos, ypos, 1);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->sprctrl, b.sprctrl, 2);
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	s_snap->bg_image = b.bg_image;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame (from vblank start, as MAME's screen) ----
static void run_cpu(z80 *z, int64_t end, uint8_t *irq)
{
	const unsigned long e = (unsigned long)end;
	if ((long)(z->cyc - e) >= 0)
		return;
	int line = *irq;
	z80_run(z, e, &line, 1);
	*irq = (uint8_t)line;
}

static void sound_line(int n)
{
	int32_t buf[3][32];
	int k = 0;
	for (int c = 0; c < 3; c++) {
		memset(buf[c], 0, sizeof(buf[c]));
		k = ay8910_render(&s_ay[c], (uint32_t)n, buf[c], 32);
	}
	for (int i = 0; i < k && s_mix_n < 2048; i++)
		s_mix[s_mix_n++] = buf[0][i] + buf[1][i] + buf[2][i];
}

static void bj_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const int64_t mb = b.mclk, sb = b.sclk;
	for (int i = 0; i < VTOTAL; i++) {
		run_cpu(&s_m, mb + (int64_t)(i + 1) * LINE_MAIN, &b.irq_m);
		run_cpu(&s_s, sb + (int64_t)(i + 1) * LINE_SND, &b.irq_s);
		sound_line(rbx_line_cycles(&b.frac_a, AY_HZ, FPS_MHZ, VTOTAL));
	}
	b.mclk = mb + (int64_t)VTOTAL * LINE_MAIN;
	b.sclk = sb + (int64_t)VTOTAL * LINE_SND;
	// the next vblank start (MAME's first is a frame after power on): the screen's frame, then the interrupts
	vblank_capture();
	if (!s_calorie) {
		if (b.nmi_on && !b.nmi_line) {
			b.nmi_line = 1;
			z80_gen_nmi(&s_m);
			z80_check_interrupts(&s_m, 0);
		}
		z80_gen_nmi(&s_s);
		z80_check_interrupts(&s_s, 0);
	} else {   // (HOLD_LINE: taken before the next instruction, as MAME; held until taken)
		b.irq_m = 1;
		b.irq_s = 1;
		z80_check_interrupts(&s_m, 1);
		if (!s_m.int_pending) b.irq_m = 0;
		z80_check_interrupts(&s_s, 1);
		if (!s_s.int_pending) b.irq_s = 0;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z, int main)
{
	z80_init(z);
	z->read_byte = main ? m_rd : s_rd;
	z->write_byte = main ? m_wr : s_wr;
	z->port_in = main ? NULL : s_in;
	z->port_out = main ? NULL : s_out;
	z->userdata = NULL;
	z->op_rom = main ? s_ops : NULL;
	z->int_data = 0xff;   // (the default vector: RST 38h)
}

static void bj_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	cpu_setup(&s_m, 1);
	cpu_setup(&s_s, 0);
	for (int c = 0; c < 3; c++)
		ay8910_reset(&s_ay[c]);
	if (s_ops)
		memset(s_ops + 0xc000, 0, 0x1000);
	s_mix_n = 0;
}

static int bj_supported(const char *m)
{
	return !strcmp(m, "bombjack") || !strcmp(m, "calorie") || !strcmp(m, "calorieb:calorieb");
}

static void bj_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_fg); rbx_gfx_free(&s_bg); rbx_gfx_free(&s_spr); rbx_gfx_free(&s_spr32);
	free(s_ops); s_ops = NULL;
	free(s_snap); s_snap = NULL;
}

// the 8x8 / 16x16 / 32x32 layouts: three planes at RGN_FRAC(0..2, 3)
static int decode(rbx_gfx *g, int size, const uint8_t *rom, uint32_t len)
{
	const uint32_t third = len / 3 * 8;
	const uint32_t planes[3] = { 0, third, third * 2 };
	uint32_t xo[32], yo[32];
	for (int i = 0; i < 8; i++) {
		xo[i] = (uint32_t)i; xo[i + 8] = 64u + (uint32_t)i; xo[i + 16] = 256u + (uint32_t)i; xo[i + 24] = 320u + (uint32_t)i;
		yo[i] = (uint32_t)i * 8; yo[i + 8] = 128u + (uint32_t)i * 8; yo[i + 16] = 512u + (uint32_t)i * 8;
		yo[i + 24] = 640u + (uint32_t)i * 8;
	}
	const rbx_gfx_layout l = { size, size, 3, planes, xo, yo, size == 8 ? 64u : size == 16 ? 256u : 1024u };
	return rbx_gfx_decode(g, &l, rom, len / 3);
}

static int bj_init(const rbx_game *g)
{
	s_calorie = strcmp(g->machine, "bombjack") != 0;
	uint32_t fs = 0, bs = 0, ss = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *fg = rbx_region("fgtiles", &fs), *bg = rbx_region("bgtiles", &bs), *sp = rbx_region("sprites", &ss);
	s_bgmap = rbx_region("bgmaps", &s_bgmap_size);
	if (!s_rom || s_rom_size < 0x10000 || !s_srom || s_srom_size < 0x4000 || !fg || !bg || !sp || !s_bgmap) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (s_calorie) {
		s_ops = calloc(1, 0x10000);
		if (s_ops) {
			if (!strcmp(g->machine, "calorie"))
				segacrpt_decode("317-0004", s_rom, s_ops);   // (0x0000-0x7fff: the data in place, the opcodes apart)
			else if (s_rom_size >= 0x18000)
				memcpy(s_ops, s_rom + 0x10000, 0x8000);   // (init_calorieb)
			memcpy(s_ops + 0x8000, s_rom + 0x8000, 0x4000);
		}
	}
	if (!s_snap || (s_calorie && !s_ops) || decode(&s_fg, 8, fg, fs) || decode(&s_bg, 16, bg, bs) ||
	    decode(&s_spr, 16, sp, ss) || decode(&s_spr32, 32, sp, ss)) {
		rbx_fail("%s: out of memory", g->set);
		bj_exit();
		return -1;
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "SW1", "SW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	for (int c = 0; c < 3; c++)   // (0.13 each)
		ay8910_init(&s_ay[c], s_calorie ? AY8910_TYPE_YM2149 : AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 33, 4, 0);
	s_rate = ay8910_rate(&s_ay[0]);
	if (rbx_audio_setup(s_rate) || rbx_video_setup(256, VBSTART - VBEND, 128)) {
		rbx_fail("%s: out of memory", g->set);
		bj_exit();
		return -1;
	}
	bj_reset();
	return 0;
}

static int bj_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "bj", &b, (uint32_t)offsetof(struct bj_state, state_end));
	z80 *zs[2] = { &s_m, &s_s };
	static const char *const tag[2] = { "main", "snd" };
	for (int i = 0; i < 2; i++) {
		z80 z = *zs[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			const z80 keep = *zs[i];
			z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
			z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = keep.op_rom;
			*zs[i] = z;
		}
	}
	static const char *const at[3] = { "ay0", "ay1", "ay2" };
	for (int c = 0; c < 3; c++)
		rc |= rbx_state_io(ctx, at[c], &s_ay[c], ay8910_state_size());
	if (!rc && load && s_ops)
		memcpy(s_ops + 0xc000, b.ram, 0x1000);
	return rc ? -1 : 0;
}
static int bj_save(void *ctx) { return bj_state(ctx, 0); }
static int bj_load(void *ctx) { return bj_state(ctx, 1); }

const rbx_driver rbx_drv_bombjack = { "Tecmo Bomb Jack", bj_init, bj_exit, bj_reset, bj_frame, bj_save, bj_load,
                                      bj_supported, bj_render, NULL };

