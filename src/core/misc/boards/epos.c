/*  Epos Tristar 8000 / 9000 (Megadon, Catapult, Super Glob, The Glob, IGMO, Eeekk!, The Dealer, Revenger '84, Beastie
    Feastie). Ported from MAME 0.289 src/mame/misc/epos.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari).
    A Z80 at 2.75 MHz (IRQ at vblank) drawing into a 272 x 241 bitmap of 4 bpp pixels (two a byte), a 32-colour
    palette (Tristar 8000: a PROM with a bank bit; 9000: a RAM written through the I/O ports); an AY-3-8912. The
    Tristar 9000 games' program is encrypted with four keys, the key stepped through I/O writes, a PPI for the inputs
    and a ROM bank, battery-backed RAM.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 272
#define VIS_H 236

static int s_t9;   // Tristar 9000
static uint32_t s_clock, s_ay_clock, s_fps_mhz, s_lines;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint32_t s_prom_pens[32];
static int s_port_dsw, s_port_sys, s_port_in, s_port_in2, s_port_coin;
static ay8910_t s_ay;
static i8255_t s_ppi;
static z80 s_z80;
static int32_t s_mix[2048];
static int s_mix_n;
static char s_set[24];

static struct epos_state {
	uint8_t ram[0x1000], vram[0x8000], pal[16];
	uint8_t palbank, coin_latch, coin_prev, counter, bank1, mux, ay_mux, flip;
	int irq;
	uint64_t frac, ay_frac;
	uint8_t state_end;
} b;

static struct { uint8_t vram[0x8000], pal[16], palbank, flip; } *s_snap;

static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (!s_t9) {
		if (a < 0x7800)
			return a < s_rom_size ? s_rom[a] : 0xff;
		if (a < 0x8000)
			return b.ram[a - 0x7800];
		return b.vram[a - 0x8000];
	}
	if (a < 0x6000) {
		const uint32_t o = (uint32_t)b.counter * 0x10000 + a;
		return o < s_rom_size ? s_rom[o] : 0xff;
	}
	if (a < 0x7000) {
		const uint32_t o = 0x6000 + (uint32_t)b.bank1 * 0x1000 + (a - 0x6000);
		return o < s_rom_size ? s_rom[o] : 0xff;
	}
	if (a < 0x8000)
		return b.ram[a - 0x7000];
	return b.vram[a - 0x8000];
}
static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000)
		b.vram[a - 0x8000] = v;
	else if (!s_t9 && a >= 0x7800)
		b.ram[a - 0x7800] = v;
	else if (s_t9 && a >= 0x7000)
		b.ram[a - 0x7000] = v;
}

static uint8_t io_r(z80 *z, uint8_t p)
{
	(void)z;
	if (!s_t9) {
		switch (p) {
		case 0x00: return (uint8_t)rbx_port_read(s_port_dsw);
		case 0x01:   // (coin_r: the latched coin switches; bits 6 and 7 high)
			rbx_port_custom(s_port_sys, 0x03, b.coin_latch & 3);
			rbx_port_custom(s_port_sys, 0xc0, 0);
			return (uint8_t)rbx_port_read(s_port_sys);
		case 0x02: return (uint8_t)rbx_port_read(s_port_in);
		}
		return 0xff;
	}
	if (p >= 0x10 && p <= 0x13)
		return i8255_read(&s_ppi, p & 3);
	if (p == 0x38)
		return ay8910_data_r(&s_ay);
	return 0xff;
}
static void io_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (!s_t9) {
		switch (p) {
		case 0x01: b.palbank = (v >> 3) & 1; break;
		case 0x02: ay8910_data_w(&s_ay, v); break;
		case 0x03: b.coin_latch = 0; break;
		case 0x06: ay8910_address_w(&s_ay, v); break;
		}
		return;
	}
	if (p <= 0x0f)
		b.pal[p] = v;
	else if (p <= 0x13)
		i8255_write(&s_ppi, p & 3, v);
	else if (p >= 0x20 && p <= 0x24)   // decrypt_rom: the key steps up or down
		b.counter = (uint8_t)((p & 4) ? (b.counter + 1) & 3 : (b.counter - 1) & 3);
	else if (p == 0x34)
		ay8910_data_w(&s_ay, v);
	else if (p == 0x3c)
		ay8910_address_w(&s_ay, v);
}

static uint8_t ppi_pa(void *u)
{
	(void)u;
	uint8_t d = 0xff;
	if (!(b.mux & 1)) d &= (uint8_t)rbx_port_read(s_port_in);
	if (!(b.mux & 2)) d &= (uint8_t)rbx_port_read(s_port_in2);
	return d;
}
static void ppi_pc(void *u, uint8_t v) { (void)u; b.bank1 = v & 1; b.mux = (v >> 5) & 3; }
static uint8_t ay_pa(void *u) { (void)u; return b.ay_mux ? 0xff : (uint8_t)rbx_port_read(s_port_dsw); }
static void ay_pb(void *u, uint8_t v) { (void)u; b.flip = (v >> 7) & 1; b.ay_mux = (v >> 6) & 1; }

static uint32_t pal_color(uint8_t d)
{
	const int r = 0x92 * ((d >> 7) & 1) + 0x4a * ((d >> 6) & 1) + 0x23 * ((d >> 5) & 1);
	const int g = 0x92 * ((d >> 4) & 1) + 0x4a * ((d >> 3) & 1) + 0x23 * ((d >> 2) & 1);
	const int bl = 0xad * ((d >> 1) & 1) + 0x52 * (d & 1);
	return (uint32_t)(r << 16 | g << 8 | bl);
}

static void ep_render(void)
{
	if (s_t9) {
		for (int i = 0; i < 16; i++)
			rbx_video.palette[i] = pal_color(s_snap->pal[i]);
		for (int i = 16; i < 32; i++)
			rbx_video.palette[i] = 0;
	} else
		memcpy(rbx_video.palette, s_prom_pens, sizeof(s_prom_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, base = s_snap->palbank << 4;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = 0;
	for (int offs = 0; offs < 0x8000; offs++) {
		const uint8_t d = s_snap->vram[offs];
		const int x = (offs % 136) * 2, y = offs / 136;
		int px0, px1, py;
		if (s_snap->flip) {
			py = 240 - y;
			px1 = 270 - x + 1;
			px0 = 270 - x;
		} else {
			py = y;
			px0 = x;
			px1 = x + 1;
		}
		if (py < 0 || py >= VIS_H)
			continue;
		if (px0 >= 0 && px0 < VIS_W)
			bm[py * pitch + px0] = (uint16_t)(base | (s_snap->flip ? (d >> 4) : (d & 0x0f)));
		if (px1 >= 0 && px1 < VIS_W)
			bm[py * pitch + px1] = (uint16_t)(base | (s_snap->flip ? (d & 0x0f) : (d >> 4)));
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	s_snap->palbank = b.palbank;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

static void ep_frame(void)
{
	rbx_audio.frame_mhz = (int)s_fps_mhz;
	for (uint32_t line = 0; line < s_lines; line++) {
		if (line == VIS_H) {
			vblank_capture();
			b.irq = 1;
		}
		if (!s_t9) {   // (the coin switches clock a latch)
			const uint8_t c = (uint8_t)rbx_port_read(s_port_coin) & 3;
			b.coin_latch |= (uint8_t)(c & ~b.coin_prev);
			b.coin_prev = c;
		}
		z80_run(&s_z80, s_z80.cyc + (unsigned long)rbx_line_cycles(&b.frac, s_clock, (int)s_fps_mhz, (int)s_lines), &b.irq, 1);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, s_ay_clock, (int)s_fps_mhz, (int)s_lines);
		s_mix_n += ay8910_render(&s_ay, ac, s_mix + s_mix_n, 2048 - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void ep_reset(void)
{
	rbx_video_wait_idle();
	uint8_t nv[0x1000];
	memcpy(nv, b.ram, sizeof(nv));   // (the Tristar 9000's battery RAM kept)
	memset(&b, 0, sizeof(b));
	if (s_t9)
		memcpy(b.ram, nv, sizeof(nv));
	b.mux = 3;
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = io_r;
	s_z80.port_out = io_w;
	ay8910_reset(&s_ay);
	if (s_t9)
		i8255_reset(&s_ppi);
	s_mix_n = 0;
}

static int ep_supported(const char *machine) { return !strncmp(machine, "tristar8000", 11) || !strncmp(machine, "tristar9000", 11); }

extern const char *rbx_nvram_dir(void);
static int nv_path(char *out, int size)   // (the NVRAM folder's <set>.nv; 0 when there is none)
{
	const char *dir = rbx_nvram_dir();
	if (!dir)
		return 0;
	snprintf(out, (size_t)size, "%s%s.nv", dir, s_set);
	return 1;
}

static void ep_exit(void)
{
	rbx_video_wait_idle();
	if (s_t9) {   // (the battery RAM)
		char p[512];
		FILE *f = nv_path(p, sizeof(p)) ? fopen(p, "wb") : NULL;
		if (f) {
			fwrite(b.ram, 1, sizeof(b.ram), f);
			fclose(f);
		}
	}
	free(s_snap);
	s_snap = NULL;
}

static uint8_t bitswap8(uint8_t v, int b7, int b6, int b5, int b4, int b3, int b2, int b1, int b0)
{
	return (uint8_t)(((v >> b7) & 1) << 7 | ((v >> b6) & 1) << 6 | ((v >> b5) & 1) << 5 | ((v >> b4) & 1) << 4 |
	                 ((v >> b3) & 1) << 3 | ((v >> b2) & 1) << 2 | ((v >> b1) & 1) << 1 | ((v >> b0) & 1));
}

static int ep_init(const rbx_game *g)
{
	s_t9 = !strncmp(g->machine, "tristar9000", 11);
	snprintf(s_set, sizeof(s_set), "%s", g->set);
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t ps = 0;
	const uint8_t *prom = rbx_region("proms", &ps);
	if (!s_rom || (!s_t9 && (!prom || ps < 32)) || (s_t9 && s_rom_size < 0x40000)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_t9) {   // init_tristar9000: the four keys' copies
		for (int a = 0; a < 0x8000; a++)
			s_rom[a] = bitswap8(s_rom[a] ^ 0xbd, 2, 6, 4, 0, 5, 7, 1, 3);
		for (int a = 0; a < 0x8000; a++) {
			s_rom[a + 0x10000] = bitswap8(s_rom[a], 7, 5, 4, 6, 3, 2, 1, 0);
			s_rom[a + 0x20000] = bitswap8(s_rom[a] ^ 1, 7, 6, 5, 4, 3, 0, 2, 1);
			s_rom[a + 0x30000] = bitswap8(s_rom[a] ^ 1, 7, 5, 4, 6, 3, 0, 2, 1);
		}
		s_clock = 22118400 / 8;
		s_ay_clock = 22118400 / 32;
		s_fps_mhz = 60000;
		s_lines = 241;
	} else {
		for (int i = 0; i < 32; i++)
			s_prom_pens[i] = pal_color(prom[i]);
		s_clock = 11000000 / 4;
		s_ay_clock = 11000000 / 16;
		s_fps_mhz = 60563;   // (5.5 MHz / 352 / 258)
		s_lines = 258;
	}
	s_port_dsw = rbx_port_find("DSW");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_in = rbx_port_find("INPUTS");
	s_port_in2 = rbx_port_find("INPUTS2");
	s_port_coin = rbx_port_find("COIN");
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, s_ay_clock, AY8910_LEGACY_OUTPUT, 256, 4, 0);
	if (s_t9) {
		s_ay.port_a_read = ay_pa;
		s_ay.port_b_write = ay_pb;
		memset(&s_ppi, 0, sizeof(s_ppi));
		s_ppi.in_pa = ppi_pa;
		s_ppi.out_pc = ppi_pc;
		s_ppi.tri_pa = s_ppi.tri_pb = s_ppi.tri_pc = 0xff;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS_W, VIS_H, 32)) {
		rbx_fail("%s: out of memory", g->set);
		ep_exit();
		return -1;
	}
	memset(&b, 0, sizeof(b));
	if (s_t9) {   // (the battery RAM: the saved one, else the set's default "nvram" region)
		char p[512];
		FILE *f = nv_path(p, sizeof(p)) ? fopen(p, "rb") : NULL;
		uint32_t ns = 0;
		const uint8_t *nv = rbx_region("nvram", &ns);
		if (f) {
			if (fread(b.ram, 1, sizeof(b.ram), f) != sizeof(b.ram))
				memset(b.ram, 0, sizeof(b.ram));
			fclose(f);
		} else if (nv)
			memcpy(b.ram, nv, ns < sizeof(b.ram) ? ns : sizeof(b.ram));
	}
	ep_reset();
	return 0;
}

static int ep_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "epos", &b, (uint32_t)offsetof(struct epos_state, state_end));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	if (s_t9)
		rc |= rbx_state_io(ctx, "ppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = mem_r;
		z.write_byte = mem_w;
		z.port_in = io_r;
		z.port_out = io_w;
		s_z80 = z;
	}
	return rc ? -1 : 0;
}

static int ep_save(void *ctx) { return ep_state(ctx, 0); }
static int ep_load(void *ctx) { return ep_state(ctx, 1); }

const rbx_driver rbx_drv_epos = { "Epos Tristar", ep_init, ep_exit, ep_reset, ep_frame, ep_save, ep_load,
                                  ep_supported, ep_render, NULL };
