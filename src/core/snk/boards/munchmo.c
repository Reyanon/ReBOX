/*  Joyful Road / Munch Mobile, ported from MAME src/mame/snk/munchmo.cpp (BSD-3-Clause, copyright-holders: Phil Stroffolino).
    Z80 (3.75 MHz) + sound Z80 (1.875 MHz, IRQ 0 from the latch, an NMI each vblank) + two AY-3-8910 (a read of
    0x8000 / 0xa000 resets one); a 512 x 512 background of 32 x 32 blocks (a look-up ROM of 4 x 8 tiles doubled wide)
    scrolled across, 16 x 32 sprites doubled wide (a colour or a one-bit bank), the status columns at both sides.
    The screen flip (cocktail) is not drawn.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 3750000
#define SND_CLOCK 1875000
#define FRAME_MHZ 57000
#define LINES 256
#define VBL_LINE 240
#define SLICES 4
#define VIS_W 320
#define VIS_H 240

struct mm_state {
	uint8_t ram[0x400];      // 0x8000
	uint8_t xpos[0x400], tile[0x400], attr[0x400];   // 0xa000 / 0xa800 / 0xb000 (mirrored)
	uint8_t vram[0x100];     // 0xb800
	uint8_t status[0x80];    // 0xbc00
	uint8_t vreg[4];         // 0xbf04
	uint8_t sram[0x800];
	uint8_t latch, latch_bits, nmi_line, snmi_line;
	int32_t irq, sirq;
	uint64_t frac, sfrac;
	ay8910_t ay[2];
	uint8_t state_end;
};
static struct mm_state *s_p;
#define t (*s_p)

static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static const uint8_t *s_lut;
static uint8_t *s_chars, *s_tiles, *s_spr[2];   // decoded
static uint32_t s_pal[256];
static uint8_t *s_map[256], *s_smap[256];
static z80 s_z, s_zs;
static int s_port[5];   // DSW1 DSW2 SYSTEM P1 P2
static int32_t s_mix[4096];
static int s_mix_n;
static struct mm_state *s_snap;   // (the video RAM at the vblank)
static uint16_t *s_bg;            // the 512 x 512 background

// ---- main CPU ----
static uint8_t *m_ptr(uint16_t a)
{
	if (a >= 0x8000 && a < 0x8400) return &t.ram[a - 0x8000];
	if (a >= 0xa000 && a < 0xa800) return &t.xpos[a & 0x3ff];
	if (a >= 0xa800 && a < 0xb000) return &t.tile[a & 0x3ff];
	if (a >= 0xb000 && a < 0xb800) return &t.attr[a & 0x3ff];
	if (a >= 0xb800 && a < 0xba00) return &t.vram[a & 0xff];
	if (a >= 0xbc00 && a < 0xbc80) return &t.status[a & 0x7f];
	return NULL;
}
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000)
		return a < s_rom_size ? s_rom[a] : 0xff;
	uint8_t *p = m_ptr(a);
	if (p)
		return *p;
	switch (a) {
	case 0xbe02: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xbe03: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xbf01: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xbf02: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xbf03: return (uint8_t)rbx_port_read(s_port[4]);
	}
	return 0xff;
}
static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	uint8_t *p = m_ptr(a);
	if (p) {
		*p = v;
		return;
	}
	if (a == 0xbe00) {
		t.latch = v;
		t.sirq = 1;   // (data pending: the sound CPU's IRQ 0, cleared when taken)
	} else if ((a & 0xff8f) == 0xbe01) {   // (LS259: bit (a >> 4) & 7 = d0)
		const int n = (a >> 4) & 7;
		t.latch_bits = (uint8_t)((t.latch_bits & ~(1 << n)) | ((v & 1) << n));
		if (n == 6 && !(v & 1))
			; // (NMI enable off: an asserted NMI stays until acknowledged)
	} else if (a == 0xbf00)
		t.nmi_line = 0;
	else if (a >= 0xbf04 && a <= 0xbf07)
		t.vreg[a & 3] = v;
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
	if (a >= 0x2000 && a < 0x4000)
		return t.latch;
	if (a >= 0x8000 && a < 0xa000) { ay8910_reset(&t.ay[0]); return 0; }
	if (a >= 0xa000 && a < 0xc000) { ay8910_reset(&t.ay[1]); return 0; }
	return 0xff;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xe000)
		t.sram[a & 0x7ff] = v;
	else if (a >= 0x4000 && a < 0x5000) ay8910_data_w(&t.ay[0], v);
	else if (a >= 0x5000 && a < 0x6000) ay8910_address_w(&t.ay[0], v);
	else if (a >= 0x6000 && a < 0x7000) ay8910_data_w(&t.ay[1], v);
	else if (a >= 0x7000 && a < 0x8000) ay8910_address_w(&t.ay[1], v);
	else if (a >= 0x8000 && a < 0xa000) ay8910_reset(&t.ay[0]);
	else if (a >= 0xa000 && a < 0xc000) ay8910_reset(&t.ay[1]);
	else if (a >= 0xc000 && a < 0xe000) t.snmi_line = 0;
}
static uint8_t s_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void s_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

static void maps(void)
{
	memset(s_map, 0, sizeof(s_map));
	memset(s_smap, 0, sizeof(s_smap));
	for (int p = 0; p < 0x40 && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	for (int p = 0; p < 0x20 && (uint32_t)p * 256 + 256 <= s_srom_size; p++)
		s_smap[p] = s_srom + p * 256;
	for (int p = 0xe0; p < 0x100; p++)
		s_smap[p] = t.sram + ((p - 0xe0) & 7) * 256;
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
static void mm_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	const struct mm_state *v = s_snap;
	const int pbank = v->latch_bits & 3;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	// the background (16 x 16 blocks of 4 x 4 tiles, each 4 x 8 doubled wide), copied scrolled
	for (int offs = 0; offs < 0x100; offs++) {
		const int by = (offs & 0xf) * 32, bx = (offs >> 4) * 32, tn = v->vram[offs];
		for (int row = 0; row < 4; row++)
			for (int col = 0; col < 4; col++) {
				const uint8_t code = s_lut[(col + tn * 4 + row * 0x400) & 0xfff];
				const uint8_t *src = s_tiles + code * 32;
				for (int y = 0; y < 8; y++) {
					uint16_t *d = s_bg + (by + row * 8 + y) * 512 + bx + col * 8;
					for (int x = 0; x < 8; x++)
						d[x] = (uint16_t)(64 + pbank * 16 + src[y * 4 + (x >> 1)]);
				}
			}
	}
	const int scrollx = -(v->vreg[2] * 2 + (v->vreg[3] >> 7)) - 64 - 128 - 16;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		const uint16_t *s = s_bg + y * 512;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[(x - scrollx) & 511];
	}
	// sprites
	const int scroll = v->vreg[2], flags = v->vreg[3];
	const int xadjust = -128 - 16 - ((flags >> 7) & 1);
	const uint8_t *gfx = s_spr[(flags >> 6) & 1];
	const int color_base = pbank * 4 + 3;
	const int first = v->vreg[0] & 0x3f;
	for (int i = first; i < first + 0x40; i++)
		for (int j = 0; j < 8; j++) {
			const int offs = (j << 6) | (i & 0x3f);
			const int tn = v->tile[offs], at = v->attr[offs];
			if (!(at & 0x80))
				continue;
			int sx = v->xpos[offs];
			const int sy = (j << 5) + ((at >> 2) & 0x1f);
			sx = (sx >> 1) | (tn & 0x80);
			sx = 2 * ((-32 - scroll - sx) & 0xff) + xadjust;
			const uint8_t *src = gfx + (0x7f - (tn & 0x7f)) * 512;
			const int base = 128 + (color_base - (at & 3)) * 8;
			for (int r = 0; r < 32; r++) {
				const int yy = sy + r;
				if (yy < 0 || yy >= VIS_H)
					continue;
				uint16_t *d = bm + yy * pitch;
				for (int c = 0; c < 32; c++) {
					const int xx = sx + c;
					const uint8_t px = src[r * 16 + (c >> 1)];
					if (xx >= 0 && xx < VIS_W && px != 7)
						d[xx] = (uint16_t)(base + px);
				}
			}
		}
	// the status columns (opaque characters, colour 0)
	for (int row = 0; row < 4; row++) {
		int sx = (row & 1) * 8;
		const uint8_t *source = v->status + (~row & 1) * 32;
		if (row <= 1) {
			source += 2 * 32;
			sx += 256 + 32 + 16;
		}
		for (int sy = 0; sy < 256; sy += 8) {
			const uint8_t *src = s_chars + (*source++) * 64;
			for (int y = 0; y < 8; y++) {
				if (sy + y >= VIS_H)
					break;
				uint16_t *d = bm + (sy + y) * pitch + sx;
				for (int x = 0; x < 8; x++)
					d[x] = src[y * 8 + x];
			}
		}
	}
}

static void vblank(void)
{
	rbx_video_wait_idle();
	*s_snap = t;
	rbx_video_frame_done();
	if (t.latch_bits & 0x40) {   // (NMI enabled: asserted, a rising edge when it was not)
		if (!t.nmi_line)
			z80_gen_nmi(&s_z);
		t.nmi_line = 1;
	}
	t.irq = 1;
	if (!t.snmi_line)
		z80_gen_nmi(&s_zs);
	t.snmi_line = 1;
}

static void mm_frame(void)
{
	const int room = (int)(sizeof(s_mix) / sizeof(s_mix[0]));
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE)
			vblank();
		const int mc = rbx_line_cycles(&t.frac, MAIN_CLOCK, FRAME_MHZ, LINES);
		const int sc = rbx_line_cycles(&t.sfrac, SND_CLOCK, FRAME_MHZ, LINES);
		for (int s = 0; s < SLICES; s++) {
			const int m = mc / SLICES + (s == SLICES - 1 ? mc % SLICES : 0);
			const int n = sc / SLICES + (s == SLICES - 1 ? sc % SLICES : 0);
			z80_run(&s_z, s_z.cyc + (unsigned long)m, &t.irq, 1);
			z80_run(&s_zs, s_zs.cyc + (unsigned long)n, &t.sirq, 1);
			ay8910_render(&t.ay[0], (uint32_t)n, s_mix + s_mix_n, room - s_mix_n);   // (AY at the sound CPU's clock)
			s_mix_n += ay8910_render(&t.ay[1], (uint32_t)n, s_mix + s_mix_n, room - s_mix_n);
		}
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void mm_reset(void)
{
	memset(&t, 0, offsetof(struct mm_state, ay));
	ay8910_reset(&t.ay[0]);
	ay8910_reset(&t.ay[1]);
	maps();
	cpus();
	s_mix_n = 0;
}

static void mm_exit(void)
{
	free(s_chars); s_chars = NULL;
	free(s_tiles); s_tiles = NULL;
	free(s_spr[0]); s_spr[0] = NULL;
	free(s_spr[1]); s_spr[1] = NULL;
	free(s_bg); s_bg = NULL;
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

static int bitat(const uint8_t *s, uint32_t b) { return (s[b >> 3] >> (7 - (b & 7))) & 1; }

static int mm_init(const rbx_game *g)
{
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap))) || !(s_bg = calloc(512 * 512, 2)) ||
	    !(s_chars = malloc(256 * 64)) || !(s_tiles = malloc(256 * 32)) || !(s_spr[0] = malloc(128 * 512)) ||
	    !(s_spr[1] = malloc(128 * 512))) {
		rbx_fail("%s: out of memory", g->set);
		mm_exit();
		return -1;
	}
	uint32_t cs, ls, ts, ss, ms, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *ch = rbx_region("chars", &cs), *ti = rbx_region("tiles", &ts), *sp = rbx_region("sprites", &ss);
	const uint8_t *mo = rbx_region("monochrome_sprites", &ms), *pr = rbx_region("proms", &ps);
	s_lut = rbx_region("tilelut", &ls);
	if (!s_rom || !s_srom || !ch || !ti || !sp || !mo || !pr || !s_lut || cs < 0x2000 || ts < 0x1000 || ss < 0x6000 ||
	    ms < 0x2000 || ps < 0x100 || ls < 0x1000) {
		rbx_fail("%s: ROM regions missing", g->set);
		mm_exit();
		return -1;
	}
	// char_layout: 8 x 8, planes 0, 8, half, half + 8 (the first the high bit), x bits 7..0, rows of 16 bits
	for (int n = 0; n < 256; n++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint32_t b = (uint32_t)(n * 128 + y * 16 + (7 - x));
				const uint32_t pl[4] = { 0, 8, 0x1000 * 8, 0x1000 * 8 + 8 };
				int v = 0;
				for (int p = 0; p < 4; p++)
					v = v << 1 | bitat(ch, b + pl[p]);
				s_chars[n * 64 + y * 8 + x] = (uint8_t)v;
			}
	// tile_layout: 4 x 8, planes 0, 4, 8, 12, x bits 0..3, rows of 16 bits
	for (int n = 0; n < 256; n++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 4; x++) {
				int v = 0;
				for (int p = 0; p < 4; p++)
					v = v << 1 | bitat(ti, (uint32_t)(n * 128 + y * 16 + p * 4 + x));
				s_tiles[n * 32 + y * 4 + x] = (uint8_t)v;
			}
	// sprite_layout1 / 2: 16 x 32, 128, planes at 0x4000, 0x2000, 0 bytes (2: all at 0), x bits 7..0 then 0x1000 on
	for (int k = 0; k < 2; k++) {
		const uint8_t *src = k ? mo : sp;
		const uint32_t pl[3] = { k ? 0u : 0x4000u * 8, k ? 0u : 0x2000u * 8, 0 };
		for (int n = 0; n < 128; n++)
			for (int y = 0; y < 32; y++)
				for (int x = 0; x < 16; x++) {
					const uint32_t b = (uint32_t)(n * 256 + y * 8) + (x < 8 ? (uint32_t)(7 - x) : 0x8000u + (uint32_t)(15 - x));
					int v = 0;
					for (int p = 0; p < 3; p++)
						v = v << 1 | bitat(src, b + pl[p]);
					s_spr[k][n * 512 + y * 16 + x] = (uint8_t)v;
				}
	}
	for (int i = 0; i < 256; i++) {
		const uint8_t c = pr[i];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int gg = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int bb = 0x52 * ((c >> 6) & 1) + 0xad * ((c >> 7) & 1);
		s_pal[i] = (uint32_t)(r << 16 | gg << 8 | bb);
	}
	static const char *const pn[5] = { "DSW1", "DSW2", "SYSTEM", "P1", "P2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(pn[i]);
	for (int i = 0; i < 2; i++)
		ay8910_init(&t.ay[i], AY8910_TYPE_AY8910, SND_CLOCK, AY8910_LEGACY_OUTPUT, 128, 4, 0);   // (0.5 each)
	if (rbx_audio_setup(ay8910_rate(&t.ay[0])) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		mm_exit();
		return -1;
	}
	mm_reset();
	return 0;
}

static int mm_state(void *ctx, int load)
{
	z80 z = s_z, zs = s_zs;
	int rc = 0;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "z80s", &zs, sizeof(zs));
	rc |= rbx_state_io(ctx, "mm", &t, (uint32_t)offsetof(struct mm_state, ay));
	rc |= rbx_state_io(ctx, "ay0", &t.ay[0], (uint32_t)AY8910_STATE_END);
	rc |= rbx_state_io(ctx, "ay1", &t.ay[1], (uint32_t)AY8910_STATE_END);
	if (!rc && load) {
		maps();
		z.read_byte = m_read; z.write_byte = m_write; z.port_in = m_in; z.port_out = m_out;
		z.read_map = (const uint8_t *const *)s_map; z.userdata = NULL;
		zs.read_byte = s_read; zs.write_byte = s_write; zs.port_in = s_in; zs.port_out = s_out;
		zs.read_map = (const uint8_t *const *)s_smap; zs.userdata = NULL;
		s_z = z;
		s_zs = zs;
	}
	return rc ? -1 : 0;
}

static int mm_save(void *ctx) { return mm_state(ctx, 0); }
static int mm_load(void *ctx) { return mm_state(ctx, 1); }
static int mm_supported(const char *machine) { return !strcmp(machine, "mnchmobl"); }

const rbx_driver rbx_drv_munchmo = { "Munch Mobile", mm_init, mm_exit, mm_reset, mm_frame, mm_save, mm_load,
                                     mm_supported, mm_render };
