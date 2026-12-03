/*  Yun Sung's Z80 boards (Paradise, Paradise Deluxe, Paradise 2 Deluxe, Target Ball, Penky, Torus, Mad Ball). Ported
    from MAME 0.289 src/mame/yunsung/paradise.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    A Z80 at 6 MHz with banked ROM; three 256 x 256 layers of 8x8 tiles (4 bpp with a palette bank, 8 bpp, 8 bpp), a
    256 x 256 bitmap of 15 colours taken from a bank of the palette, and 16x16x8 sprites, in an order from a register;
    the palette RAM holds the red, green and blue bytes in three planes. Interrupts four times a frame after the first
    300, one or two OKIs (the second banked); the vblank is read from an input port. 54 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { P_PARADISE, P_TGTBALL, P_TORUS, P_MADBALL, P_PENKY, P_PENKYI, P_COUNT };
static const char *const s_mnames[P_COUNT] = { "paradise", "tgtball", "torus", "madball", "penky", "penkyi" };

#define CPU_CLOCK 6000000
#define LINES 256
#define FPS_MHZ 54000
#define VIS_Y0 16
#define VIS_H 224

static int s_m, s_torus_map, s_two_okis, s_sprite_inc, s_tgtball_flip, s_screen;   // (s_screen: 0 paradise, 1 torus, 2 madball)
static uint32_t s_spr_base, s_spr_size;   // (the sprite RAM in the 0xd800 RAM)
static uint8_t *s_rom, *s_oki_rom[2];
static uint32_t s_rom_size, s_oki_size[2], s_numbanks;
static rbx_gfx s_gspr, s_gbg, s_gmg, s_gfg;
static uint16_t s_spr_base_pen;
static int s_port[5];   // DSW1, DSW2, P1, P2, SYSTEM
static okim6295_t s_oki[2];
static z80 s_z80;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t s_out_rate;

static struct paradise_state {   // (on the heap while the game runs, ADR-040)
	uint8_t vram[0x1800];        // 0xc000 (layer 2), 0xc800 (layer 1), 0xd000 (layer 0)
	uint8_t ram[0x2800];         // 0xd800-0xffff (the sprites in it)
	uint8_t pal[0x1800];
	uint8_t pix[0x8000];         // the bitmap's RAM (two pixels a byte)
	uint8_t priority, flip, palbank, pixbank, rombank, oki2bank;
	int irq_line, irq_count;
	uint64_t cpu_frac, out_frac;
	uint32_t oki_acc[2];
	int32_t oki_hold[2];
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t vram[0x1800], spr[0x800], pal[0x1800], pix[0x8000];
	uint8_t priority, flip, palbank, pixbank;
} *s_snap;
static uint16_t *s_frame;   // (256 x 256, then the visible lines, flipped or not)

static int s_line;
static int in_vblank(void) { return s_line >= 240 || s_line < 19; }   // (2500 us from line 240)

// ---- memory ----
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0xff;
	if (a < 0xc000) {
		const uint32_t o = b.rombank * 0x4000u + (a - 0x8000);
		return o < s_rom_size ? s_rom[o] : 0xff;
	}
	if (a < 0xd800)
		return b.vram[a - 0xc000];
	return b.ram[a - 0xd800];
}
static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000)
		return;
	if (a < 0xd800)
		b.vram[a - 0xc000] = v;
	else
		b.ram[a - 0xd800] = v;
}

static uint8_t port_r(z80 *z, uint8_t p)
{
	(void)p;
	const uint16_t a = z->mem_ptr;
	if (a < 0x1800)
		return b.pal[a];
	if (a >= 0x8000)
		return b.pix[a - 0x8000];
	switch (a) {
	case 0x2010: return oki_read(&s_oki[0]);
	case 0x2030: return s_two_okis ? oki_read(&s_oki[1]) : 0xff;
	case 0x2020: case 0x2021: case 0x2022: case 0x2023: case 0x2024: {
		const int port = s_port[a - 0x2020];
		if (a == 0x2024) {   // (SYSTEM: the screen's vblank, bit 3 on Target Ball, else bit 6)
			const uint32_t m = s_m == P_TGTBALL ? 0x08 : 0x40;
			rbx_port_custom(port, m, in_vblank() ? m : 0);
		}
		return (uint8_t)rbx_port_read(port);
	}
	}
	return 0xff;
}
static void port_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)p;
	const uint16_t a = z->mem_ptr;
	if (a < 0x1800) {
		b.pal[a] = v;
		return;
	}
	if (a >= 0x8000) {
		b.pix[a - 0x8000] = v;
		return;
	}
	switch (a) {
	case 0x1800: b.priority = v; break;
	case 0x2001: b.flip = s_tgtball_flip ? (v ? 1 : 0) : (v ? 0 : 1); break;
	case 0x2004: b.palbank = (uint8_t)((v & 0x0e) | 1); b.pixbank = (uint8_t)(v & 0xf0); break;
	case 0x2006: b.rombank = (uint8_t)(s_numbanks ? v % s_numbanks : 0); break;
	case 0x2007: if (s_two_okis && s_m == P_PARADISE) b.oki2bank = (v & 2) >> 1; break;
	case 0x2010: oki_write(&s_oki[0], v); break;
	case 0x2030: if (s_two_okis && s_m == P_PARADISE) oki_write(&s_oki[1], v); break;
	}
}

static uint8_t oki2_read(void *user, uint32_t a)
{
	(void)user;
	const uint32_t o = (uint32_t)b.oki2bank * 0x40000 + a;
	return o < s_oki_size[1] ? s_oki_rom[1][o] : 0;
}

// ---- video (a 256 x 256 frame, flipped as a whole: the layers do not scroll) ----
static void draw_tiles(int l, uint16_t *f)   // l 0: 4 bpp banked, pen 15 clear; 1, 2: 8 bpp, pen 0xff clear
{
	const rbx_gfx *g = l == 0 ? &s_gbg : l == 1 ? &s_gmg : &s_gfg;
	if (!g->count)
		return;
	const uint8_t *v = s_snap->vram + (l == 0 ? 0x1000 : l == 1 ? 0x800 : 0);
	const uint16_t base = (uint16_t)(l == 0 ? 0x400 + s_snap->palbank * 16 : l == 1 ? 0x300 : 0);
	const uint8_t tp = l == 0 ? 0x0f : 0xff;
	for (int ty = 0; ty < 32; ty++)
		for (int tx = 0; tx < 32; tx++) {
			const int i = ty * 32 + tx;
			const uint32_t code = rbx_wrap((uint32_t)(v[i] | v[i + 0x400] << 8), g->count);
			if (!g->used[code] && l)
				continue;
			const uint8_t *t = g->pix + code * 64;
			for (int y = 0; y < 8; y++) {
				uint16_t *d = f + (ty * 8 + y) * 256 + tx * 8;
				for (int x = 0; x < 8; x++)
					if (t[y * 8 + x] != tp)
						d[x] = (uint16_t)(base + t[y * 8 + x]);
			}
		}
}

static void draw_pixmap(uint16_t *f)   // (0x80f - pen; 0x80f clear)
{
	for (int i = 0; i < 0x8000; i++) {
		const uint8_t v = s_snap->pix[i];
		uint16_t *d = f + (i >> 7) * 256 + ((i & 0x7f) << 1);
		if (v >> 4)
			d[0] = (uint16_t)(0x80f - (v >> 4));
		if (v & 0x0f)
			d[1] = (uint16_t)(0x80f - (v & 0x0f));
	}
}

static void draw_sprites(uint16_t *f)
{
	if (!s_gspr.count)
		return;
	const uint8_t *ram = s_snap->spr;
	for (uint32_t i = 0; i + 3 < s_spr_size; i += (uint32_t)s_sprite_inc) {
		const uint32_t code = rbx_wrap((uint32_t)(ram[i] + (ram[i + 3] << 8)), s_gspr.count);
		const int x0 = ram[i + 1], y = ram[i + 2] - 2;
		const uint8_t *t = s_gspr.pix + code * 256;
		for (int k = -1; k <= 1; k++) {   // (at x, x - 256 and x + 256)
			const int x = x0 + k * 256;
			if (x > 255 || x + 15 < 0)
				continue;
			for (int yy = 0; yy < 16; yy++) {
				const int py = y + yy;
				if (py < 0 || py > 255)
					continue;
				for (int xx = 0; xx < 16; xx++) {
					const int px = x + xx;
					const uint8_t c = t[yy * 16 + xx];
					if (px >= 0 && px < 256 && c != 0xff)
						f[py * 256 + px] = (uint16_t)(s_spr_base_pen + c);
				}
			}
		}
	}
}

static void pd_render(void)
{
	for (int i = 0; i < 0x800; i++)
		rbx_video.palette[i] = (uint32_t)(s_snap->pal[i] << 16 | s_snap->pal[i + 0x800] << 8 | s_snap->pal[i + 0x1000]);
	for (int i = 0; i < 16; i++) {   // (the bitmap's pens: 15 colours of a bank)
		const int o = 0x200 + s_snap->pixbank + i;
		rbx_video.palette[0x800 + i] = i < 15 ? (uint32_t)(s_snap->pal[o] << 16 | s_snap->pal[o + 0x800] << 8 |
		                                                   s_snap->pal[o + 0x1000]) : 0;
	}
	uint16_t *f = s_frame;
	for (int i = 0; i < 256 * 256; i++)   // (MAME's black pen: 0x80f, never set)
		f[i] = 0x80f;
	const uint8_t pr = s_snap->priority;
	int blank = 0;
	if (s_screen == 0) {   // screen_update_paradise
		if (!(pr & 4))
			blank = 1;
		else {
			if (pr & 1) draw_sprites(f);
			draw_tiles(0, f);
			draw_tiles(1, f);
			draw_pixmap(f);
			if (!(pr & 2)) draw_tiles(2, f);
			if (!(pr & 1)) draw_sprites(f);
			if (pr & 2) draw_tiles(2, f);
		}
	} else if (s_screen == 1) {   // screen_update_torus
		if (!(pr & 2))
			blank = 1;
		else {
			if (pr & 1) draw_sprites(f);
			draw_tiles(1, f);
			if (pr & 4) {
				if (!(pr & 1)) draw_sprites(f);
				draw_tiles(2, f);
			} else {
				draw_tiles(2, f);
				if (!(pr & 1)) draw_sprites(f);
			}
		}
	} else {   // screen_update_madball
		draw_tiles(0, f);
		draw_tiles(1, f);
		draw_tiles(2, f);
		draw_sprites(f);
	}
	const int flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		if (blank) {
			for (int x = 0; x < 256; x++)
				d[x] = 0x80f;
			continue;
		}
		const int sy = VIS_Y0 + y;
		if (!flip)
			memcpy(d, f + sy * 256, sizeof(uint16_t) * 256);
		else {
			const uint16_t *s = f + (255 - sy) * 256;
			for (int x = 0; x < 256; x++)
				d[x] = s[255 - x];
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->spr, b.ram + s_spr_base, s_spr_size);
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->pix, b.pix, sizeof(b.pix));
	s_snap->priority = b.priority;
	s_snap->flip = b.flip;
	s_snap->palbank = b.palbank;
	s_snap->pixbank = b.pixbank;
	rbx_video_frame_done();
}

// ---- frame ----
static void pd_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == 240)
			vblank_capture();
		if ((line & 63) == 0) {   // (4 x 54 Hz; the first 300 not taken)
			if (b.irq_count < 300)
				b.irq_count++;
			else
				b.irq_line = 1;
		}
		const int c = rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, s_z80.cyc + (unsigned long)c, &b.irq_line, 1);
		int n = rbx_line_cycles(&b.out_frac, s_out_rate, FPS_MHZ, LINES);
		if (n > s_mix_cap - s_mix_n)
			n = s_mix_cap - s_mix_n;
		for (int i = 0; i < n; i++) {
			int32_t s = 0;
			for (int k = 0; k < 1 + s_two_okis; k++) {
				b.oki_acc[k] += s_oki[k].rate;
				while (b.oki_acc[k] >= s_out_rate) {
					b.oki_acc[k] -= s_out_rate;
					b.oki_hold[k] = oki_sample(&s_oki[k]);
				}
				s += b.oki_hold[k];
			}
			s_mix[s_mix_n + i] = s;
		}
		s_mix_n += n;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void pd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = port_r;
	s_z80.port_out = port_w;
	for (int k = 0; k < 2; k++)
		oki_reset(&s_oki[k]);
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < P_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int pd_supported(const char *machine) { return machine_of(machine) >= 0; }

static void pd_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gbg);
	rbx_gfx_free(&s_gmg);
	rbx_gfx_free(&s_gfg);
	free(s_snap);
	s_snap = NULL;
	free(s_frame);
	s_frame = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int decode(void)
{
	uint32_t sz;
	const uint8_t *r;
	uint32_t x8[8], y8[8], pl4[4] = { 0, 1, 2, 3 };
	for (int i = 0; i < 8; i++) {
		x8[i] = (uint32_t)(i * 4);
		y8[i] = (uint32_t)(i * 32);
	}
	if ((r = rbx_region("bgtiles", &sz))) {   // gfx_8x8x4_packed_msb
		const rbx_gfx_layout l = { 8, 8, 4, pl4, x8, y8, 8 * 8 * 4 };
		if (rbx_gfx_decode(&s_gbg, &l, r, sz))
			return -1;
	}
	for (int k = 0; k < 2; k++)   // layout_8x8x8
		if ((r = rbx_region(k ? "fgtiles" : "mgtiles", &sz))) {
			const uint32_t h = sz / 2 * 8;
			const uint32_t pl[8] = { h, h + 1, h + 2, h + 3, 0, 1, 2, 3 };
			const rbx_gfx_layout l = { 8, 8, 8, pl, x8, y8, 8 * 8 * 4 };
			if (rbx_gfx_decode(k ? &s_gfg : &s_gmg, &l, r, sz / 2))
				return -1;
		}
	if ((r = rbx_region("sprites", &sz))) {
		const uint32_t h = sz / 2 * 8;
		const uint32_t pl[8] = { h, h + 1, h + 2, h + 3, 0, 1, 2, 3 };
		uint32_t sx[16], sy[16];
		for (int i = 0; i < 8; i++) {
			sx[i] = (uint32_t)(i * 4);
			if (s_screen == 0) {   // layout_16x16x8
				sx[8 + i] = (uint32_t)(256 + i * 4);
				sy[i] = (uint32_t)(i * 32);
				sy[8 + i] = (uint32_t)(512 + i * 32);
			} else   // torus_layout_16x16x8
				sx[8 + i] = (uint32_t)(32 + i * 4);
		}
		if (s_screen != 0)
			for (int i = 0; i < 16; i++)
				sy[i] = (uint32_t)(i * 64);
		const rbx_gfx_layout l = { 16, 16, 8, pl, sx, sy, 16 * 16 * 4 };
		if (rbx_gfx_decode(&s_gspr, &l, r, sz / 2))
			return -1;
	}
	return 0;
}

static int pd_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct paradise_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	const char *init = strchr(g->machine, ':');
	s_sprite_inc = init && !strcmp(init + 1, "paradise") ? 0x20 : 4;
	s_tgtball_flip = init && !strcmp(init + 1, "tgtball");
	s_torus_map = s_m == P_TORUS || s_m == P_MADBALL || s_m == P_PENKY || s_m == P_PENKYI;
	s_two_okis = s_m == P_PARADISE || s_m == P_TGTBALL || s_m == P_PENKY;
	s_screen = s_m == P_TORUS ? 1 : s_m == P_MADBALL ? 2 : 0;
	s_spr_base_pen = s_m == P_MADBALL ? 0x500 : 0x100;
	if (s_torus_map) {
		s_spr_base = 0;
		s_spr_size = 0x800;
	} else if (s_m == P_TGTBALL) {
		s_spr_base = 0x100;
		s_spr_size = 0x100;
	} else {
		s_spr_base = 0x100;
		s_spr_size = 0x800;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_oki_rom[0] = rbx_region("oki1", &s_oki_size[0]);
	s_oki_rom[1] = rbx_region("oki2", &s_oki_size[1]);
	if (!s_rom || !s_oki_rom[0] || (s_two_okis && !s_oki_rom[1])) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_numbanks = s_rom_size / 0x4000;
	if (decode()) {
		rbx_fail("%s: out of memory", g->set);
		pd_exit();
		return -1;
	}
	static const char *const pn[5] = { "DSW1", "DSW2", "P1", "P2", "SYSTEM" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(pn[i]);
	oki_init(&s_oki[0], 1000000, 1, s_oki_rom[0], s_oki_size[0], 128);   // (12 MHz / 12, 0.50)
	if (s_two_okis) {
		oki_init(&s_oki[1], 1000000, 1, s_oki_rom[1], s_oki_size[1], 128);
		s_oki[1].read = oki2_read;
		s_oki[1].user = NULL;
	}
	s_out_rate = s_oki[0].rate;
	s_mix_cap = (int)(s_out_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_frame = (uint16_t *)calloc(256 * 256, sizeof(uint16_t));
	if (!s_mix || !s_snap || !s_frame || rbx_audio_setup(s_out_rate) || rbx_video_setup(256, VIS_H, 0x810)) {
		rbx_fail("%s: out of memory", g->set);
		pd_exit();
		return -1;
	}
	pd_reset();
	return 0;
}

static int pd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "paradise", &b, (uint32_t)offsetof(struct paradise_state, state_end));
	for (int k = 0; k < 2; k++)
		rc |= rbx_state_io(ctx, k ? "oki1" : "oki0", &s_oki[k], (uint32_t)offsetof(okim6295_t, rom));
	z80 z = s_z80;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = mem_r;
		z.write_byte = mem_w;
		z.port_in = port_r;
		z.port_out = port_w;
		s_z80 = z;
	}
	return rc ? -1 : 0;
}

static int pd_save(void *ctx) { return pd_state(ctx, 0); }
static int pd_load(void *ctx) { return pd_state(ctx, 1); }

const rbx_driver rbx_drv_paradise = { "Yun Sung Paradise", pd_init, pd_exit, pd_reset, pd_frame, pd_save, pd_load,
                                      pd_supported, pd_render, NULL };
