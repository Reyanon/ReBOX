/*  Tecmo Solomon's Key. Ported from MAME 0.289 src/mame/tecmo/solomon.cpp (BSD-3-Clause, copyright-holders:
    Mirko Buffoni).
    A Z80 at 4 MHz, a Z80 at 3.072 MHz with three YM2149 behind a sound latch (its NMI at each command, its IRQ at
    120 Hz). Two 32x32 layers of 8x8 tiles (the background opaque, with flips), 32 sprites of 16x16, 256 colours of
    palette RAM (xBGR 444). The main CPU's NMI at vblank while enabled (the line held until the mask is written 0).
    The protection read at e603 as MAME (by the reading instruction's PC).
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

#define MAIN_HZ 4000000
#define SND_HZ 3072000
#define AY_HZ 1500000
#define FPS_MHZ 60000
#define VTOTAL 256
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)

static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_fgt, s_bgt, s_spr;
static z80 s_m, s_s;
static ay8910_t s_ay[3];
static int s_port[5];   // P1 P2 SYSTEM DSW1 DSW2
static int32_t s_mix[2048];
static int s_mix_n;

static struct sol_state {
	uint8_t ram[0x1000], cram[2][0x400], vram[2][0x400], spr[0x80], pal[0x200], sram[0x800];
	uint8_t latch, nmi_mask, nmi_line, flip, irq_m, irq_s;
	uint64_t frac_m, frac_s, frac_a;
	int64_t mclk, sclk;
	uint8_t state_end;
} t;

static struct { uint8_t cram[2][0x400], vram[2][0x400], spr[0x80], pal[0x200], flip; } *s_snap;

// ---- main CPU ----
static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000 || a >= 0xf000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xd000) return t.ram[a & 0xfff];
	if (a < 0xd400) return t.cram[0][a & 0x3ff];
	if (a < 0xd800) return t.vram[0][a & 0x3ff];
	if (a < 0xdc00) return t.cram[1][a & 0x3ff];
	if (a < 0xe000) return t.vram[1][a & 0x3ff];
	if (a < 0xe080) return t.spr[a & 0x7f];
	if (a >= 0xe400 && a < 0xe600) return t.pal[a & 0x1ff];
	switch (a) {
	case 0xe600: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xe601: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xe602: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xe603:   // (_0xe603_r: by the PC after the reading instruction's operands)
		if (s_m.pc == 0x4cf0) return s_m.c & 0x08;
		return 0;
	case 0xe604: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xe605: return (uint8_t)rbx_port_read(s_port[4]);
	default: return 0;
	}
}

static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000 || a >= 0xf000) return;
	if (a < 0xd000) { t.ram[a & 0xfff] = v; return; }
	if (a < 0xd400) { t.cram[0][a & 0x3ff] = v; return; }
	if (a < 0xd800) { t.vram[0][a & 0x3ff] = v; return; }
	if (a < 0xdc00) { t.cram[1][a & 0x3ff] = v; return; }
	if (a < 0xe000) { t.vram[1][a & 0x3ff] = v; return; }
	if (a < 0xe080) { t.spr[a & 0x7f] = v; return; }
	if (a >= 0xe400 && a < 0xe600) { t.pal[a & 0x1ff] = v; return; }
	if (a == 0xe600) {
		t.nmi_mask = v & 1;
		if (!t.nmi_mask) t.nmi_line = 0;
	} else if (a == 0xe604)
		t.flip = v & 1;
	else if (a == 0xe800) {   // (sh_command_w: the latch and an NMI pulse)
		t.latch = v;
		z80_gen_nmi(&s_s);
	}
}

// ---- sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_srom_size ? s_srom[a] : 0;
	if (a < 0x4800) return t.sram[a & 0x7ff];
	if (a == 0x8000) return t.latch;
	return 0;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4800) t.sram[a & 0x7ff] = v;
}
static uint8_t s_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void s_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	const int c = (p >> 4) - 1;
	if (c >= 0 && c < 3 && (p & 0x0e) == 0)
		ay8910_write(&s_ay[c], p & 1, v);
}

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = pal[i * 2] | pal[i * 2 + 1] << 8;   // (xBGR 444, little-endian)
	const unsigned r = v & 15, g = (v >> 4) & 15, bl = (v >> 8) & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

static void sol_render(void)
{
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->flip;
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fl ? 255 - y : y;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fl ? 255 - x : x;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			// the background (opaque, the tile's flips)
			uint8_t attr = s_snap->cram[1][ti];
			uint32_t code = s_snap->vram[1][ti] + 256u * (attr & 0x07);
			int px = lx & 7, py = ly & 7;
			if (attr & 0x80) px = 7 - px;
			if (attr & 0x08) py = 7 - py;
			uint8_t pen = s_bgt.pix[(size_t)(code % s_bgt.count) * 64 + py * 8 + px];
			uint16_t c = (uint16_t)(128 + ((attr & 0x70) >> 4) * 16 + pen);
			// the foreground (pen 0 clear)
			attr = s_snap->cram[0][ti];
			code = s_snap->vram[0][ti] + 256u * (attr & 0x07);
			pen = s_fgt.pix[(size_t)(code % s_fgt.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			if (pen)
				c = (uint16_t)(((attr & 0x70) >> 4) * 16 + pen);
			d[x] = c;
		}
	}
	for (int offs = 0x80 - 4; offs >= 0; offs -= 4) {
		const uint8_t *s = s_snap->spr + offs;
		const uint32_t code = s[0] + 16u * (s[1] & 0x10);
		const int color = (s[1] & 0x0e) >> 1;
		int fx = (s[1] >> 6) & 1, fy = (s[1] >> 7) & 1;
		int sx = s[3], sy = 241 - s[2];
		if (fl) {
			sx = 240 - sx;
			sy = 242 - sy;
			fx = !fx;
			fy = !fy;
		}
		const uint8_t *src = s_spr.pix + (size_t)(code % s_spr.count) * 256;
		for (int y = 0; y < 16; y++) {
			const int dy = sy + y;
			if (dy < VBEND || dy >= VBSTART) continue;
			const uint8_t *row = src + (fy ? 15 - y : y) * 16;
			uint16_t *d = bm + (dy - VBEND) * pitch;
			for (int x = 0; x < 16; x++) {
				const int dx = sx + x;
				if (dx < 0 || dx > 255) continue;
				const uint8_t p = row[fx ? 15 - x : x];
				if (p) d[dx] = (uint16_t)(color * 16 + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->cram, t.cram, sizeof(t.cram));
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	s_snap->flip = t.flip;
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

static void sol_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int i = 0; i < VTOTAL; i++) {
		// the sound CPU's 120 Hz IRQ (from power on: screen lines 0 and 128, the frame's lines 16 and 144)
		if (i == 16 || i == 144) {
			t.irq_s = 1;
			z80_check_interrupts(&s_s, 1);
			if (!s_s.int_pending) t.irq_s = 0;
		}
		t.mclk += rbx_line_cycles(&t.frac_m, MAIN_HZ, FPS_MHZ, VTOTAL);
		t.sclk += rbx_line_cycles(&t.frac_s, SND_HZ, FPS_MHZ, VTOTAL);
		run_cpu(&s_m, t.mclk, &t.irq_m);
		run_cpu(&s_s, t.sclk, &t.irq_s);
		const int n = rbx_line_cycles(&t.frac_a, AY_HZ, FPS_MHZ, VTOTAL);
		int32_t buf[3][32];
		int k = 0;
		for (int c = 0; c < 3; c++) {
			memset(buf[c], 0, sizeof(buf[c]));
			k = ay8910_render(&s_ay[c], (uint32_t)n, buf[c], 32);
		}
		for (int j = 0; j < k && s_mix_n < 2048; j++)
			s_mix[s_mix_n++] = buf[0][j] + buf[1][j] + buf[2][j];
	}
	vblank_capture();
	if (t.nmi_mask && !t.nmi_line) {   // (vblank_w: the NMI line asserted, an edge when it was clear)
		t.nmi_line = 1;
		z80_gen_nmi(&s_m);
		z80_check_interrupts(&s_m, 0);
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
	z->int_data = 0xff;
}

static void sol_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	cpu_setup(&s_m, 1);
	cpu_setup(&s_s, 0);
	for (int c = 0; c < 3; c++)
		ay8910_reset(&s_ay[c]);
	s_mix_n = 0;
}

static int sol_supported(const char *m) { (void)m; return 1; }

static void sol_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_fgt); rbx_gfx_free(&s_bgt); rbx_gfx_free(&s_spr);
	free(s_snap); s_snap = NULL;
}

static int decode8(rbx_gfx *g, const uint8_t *rom, uint32_t len)   // (gfx_8x8x4_packed_msb)
{
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xo[8], yo[8];
	for (int i = 0; i < 8; i++) { xo[i] = (uint32_t)i * 4; yo[i] = (uint32_t)i * 32; }
	const rbx_gfx_layout l = { 8, 8, 4, planes, xo, yo, 256 };
	return rbx_gfx_decode(g, &l, rom, len);
}

static int decode_spr(rbx_gfx *g, const uint8_t *rom, uint32_t len)   // (spritelayout: four planes a quarter apart)
{
	const uint32_t q = len / 4 * 8;
	const uint32_t planes[4] = { 0, q, q * 2, q * 3 };
	uint32_t xo[16], yo[16];
	for (int i = 0; i < 8; i++) {
		xo[i] = (uint32_t)i; xo[i + 8] = 64u + (uint32_t)i;
		yo[i] = (uint32_t)i * 8; yo[i + 8] = 128u + (uint32_t)i * 8;
	}
	const rbx_gfx_layout l = { 16, 16, 4, planes, xo, yo, 256 };
	return rbx_gfx_decode(g, &l, rom, len / 4);
}

static int sol_init(const rbx_game *g)
{
	uint32_t fs = 0, bs = 0, ss = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *fg = rbx_region("fgtiles", &fs), *bg = rbx_region("bgtiles", &bs), *sp = rbx_region("sprites", &ss);
	if (!s_rom || s_rom_size < 0x10000 || !s_srom || !fg || !bg || !sp) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || decode8(&s_fgt, fg, fs) || decode8(&s_bgt, bg, bs) || decode_spr(&s_spr, sp, ss)) {
		rbx_fail("%s: out of memory", g->set);
		sol_exit();
		return -1;
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	for (int c = 0; c < 3; c++)   // (0.12 each)
		ay8910_init(&s_ay[c], AY8910_TYPE_YM2149, AY_HZ, AY8910_LEGACY_OUTPUT, 31, 4, 0);
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(256, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		sol_exit();
		return -1;
	}
	sol_reset();
	return 0;
}

static int sol_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "sol", &t, (uint32_t)offsetof(struct sol_state, state_end));
	z80 *zs[2] = { &s_m, &s_s };
	static const char *const tag[2] = { "main", "snd" };
	for (int i = 0; i < 2; i++) {
		z80 z = *zs[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			const z80 keep = *zs[i];
			z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
			z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
			*zs[i] = z;
		}
	}
	static const char *const at[3] = { "ay0", "ay1", "ay2" };
	for (int c = 0; c < 3; c++)
		rc |= rbx_state_io(ctx, at[c], &s_ay[c], ay8910_state_size());
	return rc ? -1 : 0;
}
static int sol_save(void *ctx) { return sol_state(ctx, 0); }
static int sol_load(void *ctx) { return sol_state(ctx, 1); }

const rbx_driver rbx_drv_solomon = { "Tecmo Solomon's Key", sol_init, sol_exit, sol_reset, sol_frame, sol_save, sol_load,
                                     sol_supported, sol_render, NULL };
