/*  Taito Space Cyclone. Ported from MAME 0.289 src/mame/taito/scyclone.cpp (BSD-3-Clause, copyright-holders: David
    Haywood) and src/devices/machine/mb14241.cpp (BSD-3-Clause, Fabio Priuli).
    A Z80 at 2.5 MHz (IRQ RST 10h at the vblank, cleared when taken), 256 x 256 at 60 Hz (256 x 224 visible, ROT270):
    a 3-plane bitmap written through two per-bit-pair write masks, one 32x32 2bpp sprite, a starfield from a PROM
    (its colours cycling with the frame number), the sprite / bitmap colour 7 collision read back on IN1 bit 0, an
    MB14241 shifter. Sound: a Z80 at 2.5 MHz interrupted (HOLD) by the 14.4 kHz clock that also drives the HC-55516 and
    shifts its speech byte out, an 8-bit R2R DAC for the music. The two SN76477s are never set up nor written (as MAME's:
    their parameters are unknown) and stay silent.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/hc55516.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 2500000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_W 256
#define VIS_H 224
#define CVSD_EDGES 28800   // (the 14.4 kHz clock's edges a second)
#define PAL_N 24

static uint8_t *s_rom, *s_srom, *s_gfx, *s_gpal, *s_stars;
static uint32_t s_rom_size, s_srom_size;
static uint8_t s_spr[8][32 * 32];   // the decoded sprites (gfx 0)
static uint32_t s_pens[PAL_N];
static int s_in0, s_in1, s_dsw;
static z80 s_main, s_sub;
static int s_mline, s_sline;
static uint8_t *s_frame_pix;   // the frame drawn at the vblank (pens; VIS_W x VIS_H)

// ---- the state (saved) ----
static struct scyclone_state {   // (on the heap while the game runs, ADR-040)
	uint8_t ram[0x400], sram[0x400];
	uint8_t vram[3][0x1c00];
	uint8_t mask1, mask2, sx, sy, scol, stile, starscroll, p0e, vidctrl, collided;
	uint8_t latch, speech, dac;
	uint8_t clk;
	uint16_t shift_data;
	uint8_t shift_count;
	uint32_t frame_no;
	uint64_t lines, edges;
	hc55516_t cvsd;
	uint8_t state_end;
} *s_sp;
#define s (*s_sp)

// ---- the main CPU ----
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x3000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x4000 && a < 0x4400)
		return s.ram[a - 0x4000];
	if (a >= 0x4400 && a < 0x6000) {
		const int o = a - 0x4400;
		return (uint8_t)(s.vram[0][o] | s.vram[1][o] | s.vram[2][o]);
	}
	return 0;
}
static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4400)
		s.ram[a - 0x4000] = v;
	else if (a >= 0x4400 && a < 0x6000) {   // (vram_w: each bit pair has its write mask)
		const int o = a - 0x4400;
		for (int i = 0; i < 8; i++) {
			const uint8_t bit = (uint8_t)(1 << i), db = v & bit;
			const int m = i >= 6 ? s.mask1 >> 4 : i >= 4 ? s.mask1 : i >= 2 ? s.mask2 >> 4 : s.mask2;
			for (int p = 0; p < 3; p++) {
				if (!(m & (1 << p)) && db)
					s.vram[p][o] |= db;
				else
					s.vram[p][o] &= (uint8_t)~bit;
			}
		}
	}
}
static uint8_t m_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x00: return (uint8_t)(s.shift_data >> s.shift_count);
	case 0x01: return s_in0 >= 0 ? (uint8_t)rbx_port_read(s_in0) : 0;
	case 0x02: return (uint8_t)(((s_in1 >= 0 ? rbx_port_read(s_in1) : 0) & 0xfe) | s.collided);
	case 0x03: return s_dsw >= 0 ? (uint8_t)rbx_port_read(s_dsw) : 0;
	default: return 0;
	}
}
static void m_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x00: s.shift_count = (uint8_t)(~v & 7); break;
	case 0x01: s.shift_data = (uint16_t)((s.shift_data >> 8) | ((uint16_t)v << 7)); break;
	case 0x03: s.vidctrl = v; break;
	case 0x04: s.sx = v; break;
	case 0x05: s.sy = v; break;
	case 0x08: s.scol = v; break;
	case 0x09: s.stile = v; break;
	case 0x0a: s.starscroll = v; break;
	case 0x0e: s.p0e = v; break;
	case 0x0f: s.latch = v; break;
	case 0x40: s.mask1 = v; break;
	case 0x80: s.mask2 = v; break;
	default: break;
	}
}

// ---- the sound CPU ----
static uint8_t s_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0x2000 && a < 0x2400)
		return s.sram[a - 0x2000];
	if (a == 0x3000)
		return s.latch;
	return 0;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2400)
		s.sram[a - 0x2000] = v;
	else if (a == 0x3000)
		s.dac = v;
	else if (a == 0x3001)
		s.latch = 0;   // (clear_w)
	else if (a == 0x3002)
		s.speech = v;
	else if (a == 0x3003)
		s.cvsd.buffered_fzq = (uint8_t)(~v >> 1 & 1);
}
static uint8_t s_in_(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void s_out_(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the video (drawn at the vblank: the collision comes from it) ----
static void draw_frame(void)
{
	memset(s_frame_pix, 0, VIS_W * VIS_H);
	for (int x = 0; x < 32; x++)   // (draw_starfield)
		for (int y = 0; y < 32; y++) {
			const uint8_t sx = (uint8_t)((x + (s.starscroll >> 3)) & 0x1f);
			const uint8_t star = s_stars[y << 5 | sx] & 0xf;
			const uint8_t color = (uint8_t)(((s.frame_no + (uint32_t)(star << 2)) >> 3) & 7);
			const uint8_t dx = (uint8_t)(x << 3 | (~s.starscroll & 7));
			const uint8_t dy = (uint8_t)((y << 3) - 32 + 7);
			if (dx >= 64 && star && dy < VIS_H)
				s_frame_pix[dy * VIS_W + dx] = color;
		}
	s.collided = 0;   // (draw_bitmap_and_sprite)
	const int minx = 0xe0 - s.sx, miny = 0xe0 - s.sy;
	const uint8_t *spr = s_spr[s.stile & 7];
	const int scol = (s.scol & 3) * 4;
	for (int y = 0; y < VIS_H; y++) {
		uint8_t *d = s_frame_pix + y * VIS_W;
		const int iny = y >= miny && y < miny + 32;
		for (int x = 0; x < VIS_W; x++) {
			const int o = y * 32 + (x >> 3), bit = x & 7;
			const uint8_t pal = (uint8_t)(((s.vram[0][o] >> bit) & 1) | ((s.vram[1][o] >> bit) & 1) << 1 |
			                              ((s.vram[2][o] >> bit) & 1) << 2);
			if (pal)
				d[x] = pal;
			if (iny && x >= minx && x < minx + 32) {
				const uint8_t p2 = (uint8_t)(spr[(y - miny) * 32 + (x - minx)] + scol);
				if (p2 & 3) {
					d[x] = (uint8_t)(8 + p2);
					if (pal == 7)
						s.collided = 1;
				}
			}
		}
	}
}

static void sc_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *p = s_frame_pix + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = p[x];
	}
}

// ---- the 14.4 kHz clock: an edge (cvsd_tick on the rising one, the HC-55516's clock, the sound CPU's IRQ) ----
static void clock_edge(void)
{
	s.clk ^= 1;
	if (s.clk) {
		hc55516_digit_w(&s.cvsd, (s.speech >> 7) & 1);
		s.speech = (uint8_t)(s.speech << 1);
	}
	hc55516_clock_w(&s.cvsd, s.clk);
	if (s.clk)
		s_sline = 1;   // (HOLD_LINE)
	const int32_t out = ((int32_t)s.dac - 128) * 256 / 10 + hc55516_out(&s.cvsd) * 2 / 5;
	rbx_audio_put(out);
}

static void sc_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {   // the vblank: the screen, IRQ (RST 10h)
			rbx_video_wait_idle();
			draw_frame();
			rbx_video_frame_done();
			s.frame_no++;
			s_main.int_data = 0xd7;
			s_mline = 1;
		}
		s.lines++;
		const uint64_t end = s.lines * (uint64_t)CPU_CLOCK / (60 * LINES);
		z80_run(&s_main, (unsigned long)end, &s_mline, 1);
		for (;;) {
			const uint64_t e = (s.edges + 1) * (uint64_t)CPU_CLOCK / CVSD_EDGES;
			if (e > end)
				break;
			z80_run(&s_sub, (unsigned long)e, &s_sline, 1);
			s.edges++;
			clock_edge();
		}
		z80_run(&s_sub, (unsigned long)end, &s_sline, 1);
	}
}

static void sc_reset(void)
{
	rbx_video_wait_idle();
	memset(&s, 0, offsetof(__typeof__(s), state_end));
	hc55516_reset(&s.cvsd);
	z80_init(&s_main);
	s_main.read_byte = m_read;
	s_main.write_byte = m_write;
	s_main.port_in = m_in;
	s_main.port_out = m_out;
	z80_init(&s_sub);
	s_sub.read_byte = s_read;
	s_sub.write_byte = s_write;
	s_sub.port_in = s_in_;
	s_sub.port_out = s_out_;
	s_mline = s_sline = 0;
	memset(s_frame_pix, 0, VIS_W * VIS_H);
}

static void sc_exit(void)
{
	rbx_video_wait_idle();
	free(s_frame_pix);
	free(s_sp);
	s_frame_pix = NULL;
	s_sp = NULL;
}

static int sc_init(const rbx_game *g)
{
	if (!s_sp)
		s_sp = (struct scyclone_state *)calloc(1, sizeof(*s_sp));
	if (!s_frame_pix)
		s_frame_pix = (uint8_t *)calloc(VIS_W * VIS_H, 1);
	if (!s_sp || !s_frame_pix) {
		rbx_fail("%s: out of memory", g->set);
		sc_exit();
		return -1;
	}
	uint32_t gsz = 0, psz = 0, ssz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("subcpu", &s_srom_size);
	s_gfx = rbx_region("gfx1", &gsz);
	s_gpal = rbx_region("gfx1pal", &psz);
	s_stars = rbx_region("stars", &ssz);
	if (!s_rom || !s_srom || !s_gfx || gsz < 0x800 || !s_gpal || psz < 16 || !s_stars || ssz < 0x400) {
		rbx_fail("%s: ROM regions missing", g->set);
		sc_exit();
		return -1;
	}
	for (int c = 0; c < 8; c++)   // (tiles32x32_layout: planes 0 and 4, MAME's first plane the high bit)
		for (int y = 0; y < 32; y++)
			for (int x = 0; x < 32; x++) {
				const uint32_t bitpos = (uint32_t)c * 2048 + (uint32_t)y * 8 + (uint32_t)(x >> 2) * 256 + (uint32_t)(x & 3);
				const uint32_t b0 = bitpos, b1 = bitpos + 4;
				const int hi = (s_gfx[b0 >> 3] >> (7 - (b0 & 7))) & 1, lo = (s_gfx[b1 >> 3] >> (7 - (b1 & 7))) & 1;
				s_spr[c][y * 32 + x] = (uint8_t)(hi << 1 | lo);
			}
	for (int i = 0; i < 8; i++)
		s_pens[i] = (uint32_t)((i & 1 ? 0xff0000 : 0) | (i & 2 ? 0xff00 : 0) | (i & 4 ? 0xff : 0));
	for (int i = 0; i < 16; i++) {
		const uint8_t c = s_gpal[i];
		s_pens[8 + i] = (uint32_t)((c & 4 ? 0xff0000 : 0) | (c & 2 ? 0xff00 : 0) | (c & 1 ? 0xff : 0));
	}
	s_in0 = rbx_port_find("IN0");
	s_in1 = rbx_port_find("IN1");
	s_dsw = rbx_port_find("DSW0");
	if (rbx_audio_setup(CVSD_EDGES) || rbx_video_setup(VIS_W, VIS_H, PAL_N)) {
		rbx_fail("%s: out of memory", g->set);
		sc_exit();
		return -1;
	}
	sc_reset();
	return 0;
}

static int sc_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 m = s_main, b = s_sub;
	int32_t l[2] = { s_mline, s_sline };
	int rc = 0;
	rc |= rbx_state_io(ctx, "scyclone", &s, (uint32_t)offsetof(__typeof__(s), state_end));
	rc |= rbx_state_io(ctx, "z80m", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "z80s", &b, sizeof(b));
	rc |= rbx_state_io(ctx, "lines", l, sizeof(l));
	if (!rc && load) {
		m.read_byte = m_read;
		m.write_byte = m_write;
		m.port_in = m_in;
		m.port_out = m_out;
		m.userdata = NULL;
		b.read_byte = s_read;
		b.write_byte = s_write;
		b.port_in = s_in_;
		b.port_out = s_out_;
		b.userdata = NULL;
		s_main = m;
		s_sub = b;
		s_mline = l[0];
		s_sline = l[1];
	}
	return rc ? -1 : 0;
}

static int sc_save(void *ctx) { return sc_state(ctx, 0); }
static int sc_load(void *ctx) { return sc_state(ctx, 1); }

const rbx_driver rbx_drv_scyclone = { "Space Cyclone", sc_init, sc_exit, sc_reset, sc_frame, sc_save, sc_load, NULL,
                                      sc_render, NULL };
