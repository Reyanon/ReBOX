/*  Irem M80-A-A (Tamtex Shisensho / Match It, Sichuan II). Ported from MAME 0.289 src/mame/irem/m80.cpp
    (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    A Z80 at 3.58 MHz (IRQ at vblank, HOLD_LINE; 8 banks of 16 KB at 8000) with one 512 x 256 layer of 8x8x4 tiles
    (8 tile banks) and a 256-colour 5-bit RGB palette. Sound: the M72 sound board (irem_zsnd.c: a Z80, a YM2151 and the
    sample DAC, NMI every two lines). 512 x 256 at 55 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../video/gfxlayout.h"
#include "../machine/irem_zsnd.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 3579545
#define LINES 284
#define VBL_LINE 256
#define VIS_W 512
#define VIS_H 256
#define FRAME_MHZ 55018u   // (12 MHz / 768 / 284)

static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_tiles;
static int s_port_dsw1, s_port_dsw2, s_port_p1, s_port_p2, s_port_coin;
static z80 s_z;
static const uint8_t *s_map[256];

static struct m80_state {
	uint8_t ram[0x2000];   // e000-ffff
	uint8_t vram[0x1000];
	uint8_t pal[0x300];
	uint8_t bank, gfxbank, irq, pad;
	uint64_t cpu_frac;
	unsigned long z_end;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t vram[0x1000];
	uint8_t pal[0x300];
	uint8_t gfxbank, flip;
} *s_snap;

// ---- the main CPU ----
static void set_bank(void)
{
	const uint32_t base = (uint32_t)(b.bank & 7) * 0x4000;
	for (int p = 0; p < 0x40; p++)
		s_map[0x80 + p] = base + (uint32_t)p * 256 + 256 <= s_rom_size ? s_rom + base + p * 256 : NULL;
}

static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xc000) {
		const uint32_t o = (uint32_t)(b.bank & 7) * 0x4000 + (a - 0x8000);
		return o < s_rom_size ? s_rom[o] : 0;
	}
	if (a >= 0xe000)
		return b.ram[a - 0xe000];
	if (a >= 0xd000)
		return b.vram[a - 0xd000];
	if (a >= 0xc800 && a < 0xcb00)
		return b.pal[a - 0xc800];
	return 0;
}
static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000)
		b.ram[a - 0xe000] = v;
	else if (a >= 0xd000)
		b.vram[a - 0xd000] = v;
	else if (a >= 0xc800 && a < 0xcb00)
		b.pal[a - 0xc800] = v;
}
static uint8_t in_(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x00: return (uint8_t)rbx_port_read(s_port_dsw1);
	case 0x01: return (uint8_t)rbx_port_read(s_port_dsw2);
	case 0x02: return (uint8_t)rbx_port_read(s_port_p1);
	case 0x03: return (uint8_t)rbx_port_read(s_port_p2);
	case 0x04: return (uint8_t)rbx_port_read(s_port_coin);
	default: return 0;
	}
}
static void out_(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x01: zsnd_latch_w(v); break;
	case 0x02:   // bits 0-2 ROM bank, 3-5 tile bank
		b.bank = (uint8_t)(v & 7);
		b.gfxbank = (uint8_t)((v >> 3) & 7);
		set_bank();
		break;
	}
}

static void z_setup(void)
{
	s_z.read_byte = rd;
	s_z.write_byte = wr;
	s_z.port_in = in_;
	s_z.port_out = out_;
	s_z.read_map = s_map;
}

// ---- video ----
static void m80_render(void)
{
	for (int i = 0; i < 256; i++) {
		const uint32_t r = s_snap->pal[i] & 31, g = s_snap->pal[0x100 + i] & 31, bl = s_snap->pal[0x200 + i] & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	if (!s_tiles.count)
		return;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = s_snap->flip;
	const uint32_t bank = (uint32_t)s_snap->gfxbank << 12;
	for (int row = 0; row < 32; row++)
		for (int col = 0; col < 64; col++) {
			const uint8_t *v = s_snap->vram + (row * 64 + col) * 2;
			uint32_t code = (uint32_t)v[0] + ((uint32_t)(v[1] & 0x0f) << 8) + bank;
			if (code >= s_tiles.count)
				code %= s_tiles.count;
			const uint16_t cb = (uint16_t)((v[1] & 0xf0));   // (colour * 16)
			const uint8_t *p = s_tiles.pix + code * 64;
			for (int y = 0; y < 8; y++) {
				const int dy = flip ? VIS_H - 1 - (row * 8 + y) : row * 8 + y;
				uint16_t *d = bm + dy * pitch;
				if (flip)
					for (int x = 0; x < 8; x++)
						d[VIS_W - 1 - (col * 8 + x)] = (uint16_t)(cb + p[y * 8 + x]);
				else
					for (int x = 0; x < 8; x++)
						d[col * 8 + x] = (uint16_t)(cb + p[y * 8 + x]);
			}
		}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	s_snap->gfxbank = b.gfxbank;
	s_snap->flip = !(rbx_port_read(s_port_dsw2) & 1);
	rbx_video_frame_done();
}

// ---- frame ----
static void m80_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 0)
			b.irq = 0;   // (the vblank's end drops the line if not taken)
		if (line == VBL_LINE) {
			capture();
			b.irq = 1;
		}
		b.z_end += (unsigned long)rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		int irq = b.irq;
		z80_run(&s_z, b.z_end, &irq, 1);
		b.irq = (uint8_t)irq;
		zsnd_line(line);
	}
	zsnd_frame();
}

static void m80_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct m80_state, state_end));
	set_bank();
	z80_init(&s_z);
	z_setup();
	zsnd_reset(0);
}

static int m80_supported(const char *machine) { return !strcmp(machine, "shisen"); }

static void m80_exit(void)
{
	rbx_video_wait_idle();
	zsnd_exit();
	rbx_gfx_free(&s_tiles);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int m80_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct m80_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t tsize = 0, ssize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize);
	const uint8_t *samples = rbx_region("m72", &ssize);
	if (!s_rom || !tiles || tsize < 0x100000) {
		rbx_fail("%s: ROM regions missing", g->set);
		m80_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (int p = 0; p < 0x80; p++)
		if ((uint32_t)p * 256 + 256 <= s_rom_size)
			s_map[p] = s_rom + p * 256;
	for (int p = 0; p < 0x10; p++) {
		s_map[0xd0 + p] = b.vram + p * 256;
		s_map[0xe0 + p] = b.ram + p * 256;
		s_map[0xf0 + p] = b.ram + 0x1000 + p * 256;
	}
	{
		static const uint32_t xo[8] = { 0, 1, 2, 3, 64, 65, 66, 67 }, yo[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t pl[4] = { 0, 4, 0x80000 * 8, 0x80000 * 8 + 4 };   // (charlayout: 4096*8 tiles)
		const rbx_gfx_layout l = { 8, 8, 4, pl, xo, yo, 128 };
		if (rbx_gfx_decode(&s_tiles, &l, tiles, 0x80000)) {
			rbx_fail("%s: out of memory", g->set);
			m80_exit();
			return -1;
		}
	}
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_coin = rbx_port_find("COIN");
	zsnd_cfg z;
	memset(&z, 0, sizeof(z));
	z.ports = ZP_SHISEN;
	z.nmi = ZN_PULSE;
	z.nmi_lines = 2;   // (the "v1" timer: every second line)
	z.samples = samples;
	z.samples_size = samples ? ssize : 0;
	z.ym_gain = 64;    // (0.5 to each side of a stereo speaker: their mean)
	z.dac_gain = 64;   // (0.25)
	z.frame_mhz = FRAME_MHZ;
	z.lines = LINES;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_video_setup(VIS_W, VIS_H, 256) || zsnd_init(&z)) {
		rbx_fail("%s: out of memory", g->set);
		m80_exit();
		return -1;
	}
	rbx_audio.frame_mhz = FRAME_MHZ;
	m80_reset();
	return 0;
}

static int m80_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "m80", &b, (uint32_t)offsetof(struct m80_state, state_end));
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= zsnd_state(ctx, load);
	if (!rc && load) {
		s_z = z;
		z_setup();
		set_bank();
	}
	return rc ? -1 : 0;
}

static int m80_save(void *ctx) { return m80_state(ctx, 0); }
static int m80_load(void *ctx) { return m80_state(ctx, 1); }

const rbx_driver rbx_drv_m80 = { "Irem M80", m80_init, m80_exit, m80_reset, m80_frame, m80_save, m80_load,
                                 m80_supported, m80_render, NULL };
