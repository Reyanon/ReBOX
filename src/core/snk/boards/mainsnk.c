/*  Main Event (1984) / Canvas Croquis, ported from MAME src/mame/snk/mainsnk.cpp (BSD-3-Clause, copyright-holders:
    Tomasz Slanina, Pierpaolo Prazzoli). Z80 (3.36 MHz) + sound Z80 (4 MHz, an NMI when the latch is written, IRQ 0 at
    244 Hz cleared by its port 0) + two AY-3-8910; a text layer (36 x 28, its two side columns opaque), a 32 x 32
    background and 25 sprites of 3 bits, colours from three PROMs. The screen flip (c600 bit 7, cocktail) is not drawn.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 3360000
#define SND_CLOCK 4000000
#define AY_CLOCK 2000000
#define FRAME_MHZ 60000
#define LINES 224
#define SLICES 4
#define VIS_W 288
#define VIS_Y0 8
#define VIS_H 216

struct ms_state {
	uint8_t ram[0x2800];     // 0xd800-0xffff (bg 0xd800, sprites 0xe800, fg 0xf000)
	uint8_t sram[0x800];
	uint8_t latch, pending, c600;
	int32_t irq, sirq;
	uint64_t frac, sfrac, irqfrac;
	ay8910_t ay[2];
	uint8_t state_end;
};
static struct ms_state *s_p;
#define t (*s_p)

static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static uint8_t *s_tiles, *s_spr;      // decoded: a byte a pixel
static uint32_t s_ntiles, s_nspr;
static uint32_t s_pal[0x400];
static uint8_t *s_map[256], *s_smap[256];
static z80 s_z, s_zs;
static int s_port[6];
static int32_t s_mix[4096];
static int s_mix_n;
static struct { uint8_t ram[0x2800]; uint8_t c600; } *s_snap;

// ---- main CPU ----
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_map[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a >= 0xc000 && a <= 0xc5ff && (a & 0xff) == 0) {
		uint8_t v = (uint8_t)rbx_port_read(s_port[(a >> 8) & 7]);
		if (a == 0xc000)   // (IN0 bit 5: the latch's data pending, the sound CPU's status)
			v = (uint8_t)((v & ~0x20) | (t.pending ? 0x20 : 0));
		return v;
	}
	return 0xff;
}
static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xd800) {
		t.ram[a - 0xd800] = v;
		return;
	}
	if (a == 0xc600)
		t.c600 = v;
	else if (a == 0xc700) {
		t.latch = v;
		if (!t.pending) {   // (data pending: the sound CPU's NMI line rises)
			t.pending = 1;
			z80_gen_nmi(&s_zs);
		}
	}
}
static uint8_t m_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void m_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- sound CPU ----
static uint8_t s_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_smap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a == 0xa000)
		return t.latch;
	if (a == 0xc000) {   // (acknowledge_r)
		t.pending = 0;
		return 0xff;
	}
	return 0xff;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		t.sram[a - 0x8000] = v;
	else if (a == 0xe000 || a == 0xe001)
		ay8910_write(&t.ay[0], a & 1, v);
	else if (a == 0xe008 || a == 0xe009)
		ay8910_write(&t.ay[1], a & 1, v);
}
static uint8_t s_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 0x00)   // (sound_ack_r: IRQ 0 cleared)
		t.sirq = 0;
	return 0xff;
}
static void s_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

static void maps(void)
{
	memset(s_map, 0, sizeof(s_map));
	memset(s_smap, 0, sizeof(s_smap));
	for (int p = 0; p < 0xc0 && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	for (int p = 0xd8; p < 0x100; p++)
		s_map[p] = t.ram + (p - 0xd8) * 256;
	for (int p = 0; p < 0x80 && (uint32_t)p * 256 + 256 <= s_srom_size; p++)
		s_smap[p] = s_srom + p * 256;
	for (int p = 0x80; p < 0x88; p++)
		s_smap[p] = t.sram + (p - 0x80) * 256;
}
static void cpus(void)
{
	z80_init(&s_z);
	s_z.read_byte = m_read;
	s_z.write_byte = m_write;
	s_z.port_in = m_in;
	s_z.port_out = m_out;
	s_z.read_map = (const uint8_t *const *)s_map;
	z80_init(&s_zs);
	s_zs.read_byte = s_read;
	s_zs.write_byte = s_write;
	s_zs.port_in = s_in;
	s_zs.port_out = s_out;
	s_zs.read_map = (const uint8_t *const *)s_smap;
}

// ---- video ----
static void ms_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	const uint8_t *ram = s_snap->ram, *bg = ram, *spr = ram + 0x1000, *fg = ram + 0x1800;
	const int c600 = s_snap->c600;
	const int poff = 0x100 + ((c600 & 7) << 4);
	const int bank = s_ntiles == 0x400 ? (c600 >> 4) & 3 : s_ntiles == 0x800 ? ((c600 >> 6) & 1) | ((c600 >> 3) & 6) : 0;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	// background (scan cols 32 x 32, scrolldx 16, scrolldy 8)
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = bm + (y - VIS_Y0) * pitch;
		const int my = (y - 8) & 255;
		for (int x = 0; x < VIS_W; x++) {
			const int mx = (x - 16) & 255;
			const uint32_t code = ((uint32_t)(bank << 8) + bg[(mx >> 3) * 32 + (my >> 3)]) % s_ntiles;
			const uint8_t px = s_tiles[code * 64 + (uint32_t)((my & 7) * 8 + (mx & 7))];
			d[x] = (uint16_t)(poff + px);
		}
	}
	// sprites (25, pen 7 transparent)
	for (int i = 0; i < 25; i++) {
		const uint8_t *s = spr + i * 4;
		const int attr = s[3];
		const uint32_t code = (uint32_t)(s[1] | ((attr << 4) & 0x300)) % s_nspr;
		int sy = s[0], sx = s[2];
		if (sy > 240) sy -= 256;
		sx = 288 - 16 - sx;
		sy += 8;
		const int base = (attr & 0xf) * 8;
		const uint8_t *src = s_spr + code * 256;
		for (int r = 0; r < 16; r++) {
			const int yy = sy + r;
			if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H)
				continue;
			uint16_t *d = bm + (yy - VIS_Y0) * pitch;
			for (int c = 0; c < 16; c++) {
				const int xx = sx + c;
				const uint8_t px = src[r * 16 + c];
				if (xx >= 0 && xx < VIS_W && px != 7)
					d[xx] = (uint16_t)(base + px);
			}
		}
	}
	// text layer (36 x 28, tx_scan_cols, scrolldy 8, pen 15 transparent; the side columns opaque)
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = bm + (y - VIS_Y0) * pitch;
		const int my = y - 8, row = my >> 3;
		for (int x = 0; x < VIS_W; x++) {
			const int col = (x >> 3) - 2;
			const int idx = (col & 0x20) ? 0x400 + row + ((col & 0x1f) << 5) : row + (col << 5);
			const uint32_t code = fg[idx & 0x7ff] % s_ntiles;
			const uint8_t px = s_tiles[code * 64 + (uint32_t)((my & 7) * 8 + (x & 7))];
			if (px != 15 || (idx & 0x400))
				d[x] = (uint16_t)(poff + px);
		}
	}
}

static void ms_frame(void)
{
	const uint32_t room = (uint32_t)(sizeof(s_mix) / sizeof(s_mix[0]));
	for (int line = 0; line < LINES; line++) {
		const int mc = rbx_line_cycles(&t.frac, MAIN_CLOCK, FRAME_MHZ, LINES);
		const int sc = rbx_line_cycles(&t.sfrac, SND_CLOCK, FRAME_MHZ, LINES);
		for (int s = 0; s < SLICES; s++) {
			const int m = mc / SLICES + (s == SLICES - 1 ? mc % SLICES : 0);
			const int n = sc / SLICES + (s == SLICES - 1 ? sc % SLICES : 0);
			z80_run(&s_z, s_z.cyc + (unsigned long)m, &t.irq, 1);
			// the 244 Hz IRQ 0 (asserted, cleared by the sound CPU's port 0 read)
			t.irqfrac += (uint64_t)n * 244u;
			if (t.irqfrac >= SND_CLOCK) {
				t.irqfrac -= SND_CLOCK;
				t.sirq = 1;
			}
			z80_run(&s_zs, s_zs.cyc + (unsigned long)n, &t.sirq, 0);
			const uint32_t ac = (uint32_t)n / 2;   // (AY 2 MHz)
			ay8910_render(&t.ay[0], ac, s_mix + s_mix_n, (int)(room - (uint32_t)s_mix_n));
			s_mix_n += ay8910_render(&t.ay[1], ac, s_mix + s_mix_n, (int)(room - (uint32_t)s_mix_n));
		}
	}
	// the vblank at the frame's end: drawn, then IRQ 0 (held until taken)
	rbx_video_wait_idle();
	memcpy(s_snap->ram, t.ram, sizeof(s_snap->ram));
	s_snap->c600 = t.c600;
	rbx_video_frame_done();
	t.irq = 1;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void ms_reset(void)
{
	memset(&t, 0, offsetof(struct ms_state, ay));
	ay8910_reset(&t.ay[0]);
	ay8910_reset(&t.ay[1]);
	maps();
	cpus();
	s_mix_n = 0;
}

static void ms_exit(void)
{
	free(s_tiles); s_tiles = NULL;
	free(s_spr); s_spr = NULL;
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

static int ms_init(const rbx_game *g)
{
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap)))) {
		rbx_fail("%s: out of memory", g->set);
		ms_exit();
		return -1;
	}
	uint32_t ts, ss, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *tiles = rbx_region("tiles", &ts), *spr = rbx_region("sprites", &ss), *prom = rbx_region("proms", &ps);
	if (!s_rom || !s_srom || !tiles || !spr || !prom || ps < 0xc00) {
		rbx_fail("%s: ROM regions missing", g->set);
		ms_exit();
		return -1;
	}
	// gfx_8x8x4_packed_lsb (the low nibble the left pixel)
	s_ntiles = ts / 32;
	s_tiles = malloc((size_t)s_ntiles * 64);
	// sprite_layout: 16 x 16, 3 planes at the region's thirds (the first the high bit), x bits 7..0 then 15..8
	const uint32_t third = ss / 3;
	s_nspr = third / 32;
	s_spr = malloc((size_t)s_nspr * 256);
	if (!s_tiles || !s_spr) {
		rbx_fail("%s: out of memory", g->set);
		ms_exit();
		return -1;
	}
	for (uint32_t i = 0; i < s_ntiles * 64; i++) {
		const uint8_t v = tiles[i >> 1];
		s_tiles[i] = (uint8_t)((i & 1) ? v >> 4 : v & 15);
	}
	for (uint32_t n = 0; n < s_nspr; n++)
		for (int y = 0; y < 16; y++)
			for (int x = 0; x < 16; x++) {
				const uint32_t bit = n * 256 + (uint32_t)(y * 16) + (uint32_t)(x < 8 ? 7 - x : 15 - (x - 8));
				int v = 0;
				for (int p = 2; p >= 0; p--)
					v = v << 1 | ((spr[(uint32_t)p * third + (bit >> 3)] >> (7 - (bit & 7))) & 1);
				s_spr[n * 256 + (uint32_t)(y * 16 + x)] = (uint8_t)v;
			}
	for (int i = 0; i < 0x400; i++) {
		const uint8_t a = prom[i], b2 = prom[i + 0x400], c = prom[i + 0x800];
		const int r = 0x0e * ((c >> 3) & 1) + 0x1f * ((a >> 1) & 1) + 0x43 * ((a >> 2) & 1) + 0x8f * ((a >> 3) & 1);
		const int gg = 0x0e * ((c >> 2) & 1) + 0x1f * ((b2 >> 2) & 1) + 0x43 * ((b2 >> 3) & 1) + 0x8f * (a & 1);
		const int bb = 0x0e * (c & 1) + 0x1f * ((c >> 1) & 1) + 0x43 * (b2 & 1) + 0x8f * ((b2 >> 1) & 1);
		s_pal[i] = (uint32_t)(r << 16 | gg << 8 | bb);
	}
	static const char *const pn[6] = { "IN0", "IN1", "IN2", "IN3", "DSW1", "DSW2" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(pn[i]);
	for (int i = 0; i < 2; i++)
		ay8910_init(&t.ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 90, 4, 0);   // (0.35 each)
	if (rbx_audio_setup(ay8910_rate(&t.ay[0])) || rbx_video_setup(VIS_W, VIS_H, 0x400)) {
		ms_exit();
		return -1;
	}
	ms_reset();
	return 0;
}

static int ms_state(void *ctx, int load)
{
	z80 z = s_z, zs = s_zs;
	int rc = 0;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "z80s", &zs, sizeof(zs));
	rc |= rbx_state_io(ctx, "ms", &t, (uint32_t)offsetof(struct ms_state, ay));
	rc |= rbx_state_io(ctx, "ay0", &t.ay[0], (uint32_t)AY8910_STATE_END);
	rc |= rbx_state_io(ctx, "ay1", &t.ay[1], (uint32_t)AY8910_STATE_END);
	if (!rc && load) {
		maps();
		cpus();
		const unsigned long c = s_z.cyc, cs = s_zs.cyc;
		(void)c; (void)cs;
		z.read_byte = m_read; z.write_byte = m_write; z.port_in = m_in; z.port_out = m_out;
		z.read_map = (const uint8_t *const *)s_map; z.userdata = NULL;
		zs.read_byte = s_read; zs.write_byte = s_write; zs.port_in = s_in; zs.port_out = s_out;
		zs.read_map = (const uint8_t *const *)s_smap; zs.userdata = NULL;
		s_z = z;
		s_zs = zs;
	}
	return rc ? -1 : 0;
}

static int ms_save(void *ctx) { return ms_state(ctx, 0); }
static int ms_load(void *ctx) { return ms_state(ctx, 1); }
static int ms_supported(const char *machine) { return !strcmp(machine, "mainsnk"); }

const rbx_driver rbx_drv_mainsnk = { "Main Event", ms_init, ms_exit, ms_reset, ms_frame, ms_save, ms_load,
                                     ms_supported, ms_render };
