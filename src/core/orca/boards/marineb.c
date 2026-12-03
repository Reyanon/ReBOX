/*  Orca's Marine Boy hardware (Marine Boy, Changes, Looper, Springer, Hoccer, Battle Cruiser M-12, Hopper Robo,
    Wanted). Ported from MAME 0.289 src/mame/orca/marineb.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari).
    A Z80 at 3 MHz (an NMI at vblank, Wanted / Battle Cruiser an IRQ, under a mask of the LS259 latch), a 32 x 32 tilemap
    of 8x8 2 bpp tiles (the left columns scrolled together, a palette bank), 16x16 and 32x32 2 bpp sprites, a PROM
    palette; one AY-3-8910 (Wanted, Battle Cruiser: two AY-3-8912).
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

enum { M_MARINEB, M_CHANGES, M_SPRINGER, M_HOCCER, M_WANTED, M_HOPPROBO, M_BCRUZM12, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "marineb", "changes", "springer", "hoccer", "wanted", "hopprobo", "bcruzm12" };

#define CPU_CLOCK 3000000
#define AY_CLOCK 1500000
#define FPS_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224

static int s_m, s_irq_mode, s_inv_flip, s_nay;   // (s_irq_mode: IRQ 0 instead of the NMI)
static uint8_t *s_rom;
static uint32_t s_rom_size;
static rbx_gfx s_gchar, s_gsmall, s_gbig;
static uint32_t s_pens[256];
static int s_port_p1, s_port_p2, s_port_dsw, s_port_sys;
static ay8910_t s_ay[2];
static z80 s_z80;
static int32_t s_mix[2048];
static int s_mix_n;

static struct marineb_state {
	uint8_t ram[0x800], vram[0x400], spr[0x40], cram[0x400];
	uint8_t column_scroll, palbank, flipx, flipy, irq_mask, nmi_line;
	int irq_line;
	uint64_t cpu_frac, ay_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x400], spr[0x40], cram[0x400];
	uint8_t column_scroll, palbank, flipx, flipy;
} *s_snap;

// ---- memory ----
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0xff;
	if (a < 0x8800)
		return b.ram[a - 0x8000];
	if (a < 0x8c00)
		return b.vram[a - 0x8800];
	if (a < 0x8c40)
		return b.spr[a - 0x8c00];
	if (a >= 0x9000 && a < 0x9400)
		return b.cram[a - 0x9000];
	switch (a) {
	case 0xa000: return (uint8_t)rbx_port_read(s_port_p2);
	case 0xa800: return (uint8_t)rbx_port_read(s_port_p1);
	case 0xb000: return (uint8_t)rbx_port_read(s_port_dsw);
	case 0xb800: return (uint8_t)rbx_port_read(s_port_sys);
	}
	return 0xff;
}

static void latch_w(int bit, int v)   // the LS259 (Springer, Battle Cruiser: the flips inverted)
{
	switch (bit) {
	case 0:
		b.irq_mask = (uint8_t)v;
		if (!v) {
			b.nmi_line = 0;
			b.irq_line = 0;
		}
		break;
	case 1: b.flipy = (uint8_t)(v ^ s_inv_flip); break;
	case 2: b.flipx = (uint8_t)(v ^ s_inv_flip); break;
	}
}

static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000)
		return;
	if (a < 0x8800)
		b.ram[a - 0x8000] = v;
	else if (a < 0x8c00)
		b.vram[a - 0x8800] = v;
	else if (a < 0x8c40)
		b.spr[a - 0x8c00] = v;
	else if (a >= 0x9000 && a < 0x9400)
		b.cram[a - 0x9000] = v;
	else if (a == 0x9800)
		b.column_scroll = v;
	else if (a == 0x9a00)
		b.palbank = (uint8_t)((b.palbank & 2) | (v & 1));
	else if (a == 0x9c00)
		b.palbank = (uint8_t)((b.palbank & 1) | ((v & 1) << 1));
	else if (a >= 0xa000 && a <= 0xa007)
		latch_w(a & 7, v & 1);
}

static uint8_t port_r(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void port_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_nay == 1) {
		if (p == 0x08 || p == 0x09)
			ay8910_write(&s_ay[0], p & 1, v);
	} else if (p <= 0x03)
		ay8910_write(&s_ay[p >> 1], p & 1, v);
}

// ---- video ----
static void draw_tiles(uint16_t *bm, int pitch)
{
	const int cols = s_m == M_MARINEB ? 24 : s_m == M_CHANGES ? 26 : 0;
	const int fx = s_snap->flipx, fy = s_snap->flipy;
	for (int y = 0; y < VIS_H; y++) {
		const int sy = VIS_Y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fx ? 255 - x : x;
			const int s = (lx >> 3) < cols ? s_snap->column_scroll : 0;
			const int ly = fy ? 255 - ((sy - s) & 255) : (sy + s) & 255;
			const int idx = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t col = s_snap->cram[idx];
			const uint32_t code = rbx_wrap((uint32_t)(s_snap->vram[idx] | ((col & 0xc0) << 2)), s_gchar.count);
			const int tfx = (col >> 4) & 1, tfy = (col >> 5) & 1;
			const int px = tfx ? 7 - (lx & 7) : (lx & 7), py = tfy ? 7 - (ly & 7) : (ly & 7);
			const int color = (col & 0x0f) | (s_snap->palbank << 4);
			d[x] = (uint16_t)(color * 4 + s_gchar.pix[code * 64 + py * 8 + px]);
		}
	}
}

static void spr(uint16_t *bm, int pitch, const rbx_gfx *g, uint32_t code, int color, int flipx, int flipy, int sx, int sy)
{
	if (!g->count)
		return;
	const int w = g->width;
	const uint8_t *t = g->pix + rbx_wrap(code, g->count) * (uint32_t)(w * w);
	for (int yy = 0; yy < w; yy++) {
		const int y = sy + yy - VIS_Y0;
		if (y < 0 || y >= VIS_H)
			continue;
		const uint8_t *r = t + (flipy ? w - 1 - yy : yy) * w;
		uint16_t *d = bm + y * pitch;
		for (int xx = 0; xx < w; xx++) {
			const int x = sx + xx;
			const uint8_t c = r[flipx ? w - 1 - xx : xx];
			if (x >= 0 && x < 256 && c)
				d[x] = (uint16_t)((color & 0x3f) * 4 + c);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	const uint8_t *v = s_snap->vram, *c = s_snap->cram;
	const int pb = 16 * s_snap->palbank;
	if (s_m == M_CHANGES) {
		for (int offs = 5; offs >= 0; offs--) {
			const int o = 0x1a + offs;
			const int code = v[o];
			int sx = v[o + 0x20], sy = c[o];
			const int col = (c[o + 0x20] & 0x0f) + pb;
			const int flipx = code & 2;
			int flipy = !(code & 1);
			if (!s_snap->flipy) { sy = 256 - 16 - sy; flipy = !flipy; }
			if (s_snap->flipx) sx++;
			spr(bm, pitch, &s_gsmall, (uint32_t)(code >> 2), col, flipx, flipy, sx, sy);
		}
		int code = v[0x3df], sx = v[0x3ff], sy = c[0x3df];
		const int col = c[0x3ff];
		const int flipx = code & 2;
		int flipy = !(code & 1);
		if (!s_snap->flipy) { sy = 256 - 32 - sy; flipy = !flipy; }
		if (s_snap->flipx) sx++;
		code >>= 4;
		spr(bm, pitch, &s_gbig, (uint32_t)code, col, flipx, flipy, sx, sy);
		spr(bm, pitch, &s_gbig, (uint32_t)code, col, flipx, flipy, sx - 256, sy);
		return;
	}
	if (s_m == M_HOCCER) {
		for (int offs = 7; offs >= 0; offs--) {
			const int o = 0x18 + offs;
			const int code = s_snap->spr[o];
			int sx = s_snap->spr[o + 0x20], sy = c[o];
			const int col = c[o + 0x20];
			int flipx = code & 2, flipy = !(code & 1);
			if (!s_snap->flipy) { sy = 256 - 16 - sy; flipy = !flipy; }
			if (s_snap->flipx) { sx = 256 - 16 - sx; flipx = !flipx; }
			spr(bm, pitch, &s_gsmall, (uint32_t)(code >> 2), col, flipx, flipy, sx, sy);
		}
		return;
	}
	// Marine Boy, Springer (and Wanted, Battle Cruiser), Hopper Robo
	const int springer = s_m == M_SPRINGER || s_m == M_WANTED || s_m == M_BCRUZM12;
	for (int offs = 0x0f; offs >= 0; offs--) {
		if (offs == 0 || offs == 2)
			continue;
		const int o = s_m == M_MARINEB ? (offs < 8 ? 0x18 + offs : 0x3d8 - 8 + offs) : 0x10 + offs;
		int code = v[o];
		int sx = springer ? 240 - v[o + 0x20] : v[o + 0x20], sy = c[o];
		const int col = (c[o + 0x20] & 0x0f) + pb;
		const int flipx = springer ? !(code & 2) : (code & 2);
		int flipy = !(code & 1);
		const rbx_gfx *g;
		if (offs < 4) {
			if (springer)
				sx -= 0x10;
			g = &s_gbig;
			code = (code >> 4) | ((code & 0x0c) << 2);
		} else {
			g = &s_gsmall;
			code >>= 2;
		}
		if (!s_snap->flipy) { sy = 256 - g->width - sy; flipy = !flipy; }
		if (s_m == M_MARINEB) {
			if (s_snap->flipx) sx++;
		} else if (!s_snap->flipx)
			sx--;
		spr(bm, pitch, g, (uint32_t)code, col, flipx, flipy, sx, sy);
	}
}

static void mb_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_tiles(bm, pitch);
	draw_sprites(bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	s_snap->column_scroll = b.column_scroll;
	s_snap->palbank = b.palbank;
	s_snap->flipx = b.flipx;
	s_snap->flipy = b.flipy;
	rbx_video_frame_done();
}

// ---- frame ----
static void mb_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {
			vblank_capture();
			if (b.irq_mask) {   // (the line asserted: the NMI on its edge, the IRQ held until masked)
				if (s_irq_mode)
					b.irq_line = 1;
				else if (!b.nmi_line) {
					b.nmi_line = 1;
					z80_gen_nmi(&s_z80);
				}
			}
		}
		z80_run(&s_z80, s_z80.cyc + (unsigned long)rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES), &b.irq_line, 0);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		const int room = 2048 - s_mix_n;
		int n = 0;
		for (int i = 0; i < s_nay; i++)
			n = ay8910_render(&s_ay[i], ac, s_mix + s_mix_n, room);
		s_mix_n += n;
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void mb_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = port_r;
	s_z80.port_out = port_w;
	for (int i = 0; i < s_nay; i++)
		ay8910_reset(&s_ay[i]);
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
// (Wanted and Battle Cruiser M-12 left out for now: their text tiles come out mirrored against MAME, cause not found)
static int mb_supported(const char *machine)
{
	const int m = machine_of(machine);
	return m >= 0 && m != M_WANTED && m != M_BCRUZM12;
}

static void mb_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gchar);
	rbx_gfx_free(&s_gsmall);
	rbx_gfx_free(&s_gbig);
	free(s_snap);
	s_snap = NULL;
}

static int decode(const uint8_t *tiles, uint32_t tsize, const uint8_t *sp, uint32_t ssize)
{
	static const uint32_t cx[8] = { 0, 1, 2, 3, 64, 65, 66, 67 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	const uint32_t pc[2] = { (uint32_t)(s_m == M_WANTED || s_m == M_BCRUZM12 ? 4 : 0), (uint32_t)(s_m == M_WANTED || s_m == M_BCRUZM12 ? 0 : 4) };
	const uint32_t nchar = (s_m == M_MARINEB || s_m == M_CHANGES || s_m == M_SPRINGER || s_m == M_HOCCER) ? 512 : 1024;
	const rbx_gfx_layout lc = { 8, 8, 2, pc, cx, cy, 128 };
	uint32_t n = nchar * 16 < tsize ? nchar * 16 : tsize;
	if (rbx_gfx_decode(&s_gchar, &lc, tiles, n))
		return -1;
	if (s_m == M_CHANGES || s_m == M_HOCCER) {   // changes_small / big_spritelayout
		static const uint32_t p[2] = { 0, 4 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 64, 65, 66, 67, 128, 129, 130, 131, 192, 193, 194, 195 };
		static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 256, 264, 272, 280, 288, 296, 304, 312 };
		const rbx_gfx_layout ls = { 16, 16, 2, p, sx, sy, 512 };
		if (rbx_gfx_decode(&s_gsmall, &ls, sp, ssize < 64 * 64 ? ssize : 64 * 64))
			return -1;
		if (s_m == M_CHANGES && ssize > 0x1000) {
			uint32_t bx[32], by[32];
			for (int i = 0; i < 16; i++) {
				bx[i] = sx[i];
				bx[16 + i] = 512 + sx[i];
				by[i] = sy[i];
				by[16 + i] = 1024 + sy[i];
			}
			const rbx_gfx_layout lb = { 32, 32, 2, p, bx, by, 2048 };
			const uint32_t bs = ssize - 0x1000 < 16 * 256 ? ssize - 0x1000 : 16 * 256;
			if (rbx_gfx_decode(&s_gbig, &lb, sp + 0x1000, bs))
				return -1;
		}
		return 0;
	}
	// marineb_small / big_spritelayout (the two planes 0x2000 bytes apart)
	static const uint32_t p[2] = { 0, 256 * 32 * 8 };
	static const uint32_t sx[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 };
	static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
	const rbx_gfx_layout ls = { 16, 16, 2, p, sx, sy, 256 };
	uint32_t bx[32], by[32];
	for (int i = 0; i < 16; i++) {
		bx[i] = sx[i];
		bx[16 + i] = 256 + sx[i];
		by[i] = sy[i];
		by[16 + i] = 512 + sy[i];
	}
	const rbx_gfx_layout lb = { 32, 32, 2, p, bx, by, 1024 };
	if (rbx_gfx_decode(&s_gsmall, &ls, sp, 64 * 32) || rbx_gfx_decode(&s_gbig, &lb, sp, 64 * 128))
		return -1;
	(void)ssize;
	return 0;
}

static int mb_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_irq_mode = s_m == M_WANTED || s_m == M_BCRUZM12;
	s_inv_flip = s_m == M_SPRINGER || s_m == M_BCRUZM12;
	s_nay = s_irq_mode ? 2 : 1;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint32_t tsize = 0, ssize = 0, psize = 0;
	const uint8_t *tiles = rbx_region("tiles", &tsize), *sp = rbx_region("sprites", &ssize), *prom = rbx_region("proms", &psize);
	if (!s_rom || !tiles || !sp || !prom || psize < 0x200) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++) {   // (two PROMs: red and a green bit; two green, two blue bits)
		const uint8_t a = prom[i], c = prom[i + 256];
		const int r = 0x21 * (a & 1) + 0x47 * ((a >> 1) & 1) + 0x97 * ((a >> 2) & 1);
		const int gg = 0x21 * ((a >> 3) & 1) + 0x47 * (c & 1) + 0x97 * ((c >> 1) & 1);
		const int bl = 0x47 * ((c >> 2) & 1) + 0x97 * ((c >> 3) & 1);
		s_pens[i] = (uint32_t)(r << 16 | gg << 8 | bl);
	}
	if (decode(tiles, tsize, sp, ssize)) {
		rbx_fail("%s: out of memory", g->set);
		mb_exit();
		return -1;
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_dsw = rbx_port_find("DSW");
	s_port_sys = rbx_port_find("SYSTEM");
	for (int i = 0; i < s_nay; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, s_nay == 1 ? 128 : 64, 4, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(256, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		mb_exit();
		return -1;
	}
	mb_reset();
	return 0;
}

static int mb_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "marineb", &b, (uint32_t)offsetof(struct marineb_state, state_end));
	for (int i = 0; i < s_nay; i++)
		rc |= rbx_state_io(ctx, i ? "ay1" : "ay0", &s_ay[i], ay8910_state_size());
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

static int mb_save(void *ctx) { return mb_state(ctx, 0); }
static int mb_load(void *ctx) { return mb_state(ctx, 1); }

const rbx_driver rbx_drv_marineb = { "Orca Marine Boy", mb_init, mb_exit, mb_reset, mb_frame, mb_save, mb_load,
                                     mb_supported, mb_render, NULL };
