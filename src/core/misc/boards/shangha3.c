/*  Sun Electronics Shanghai III hardware (Shanghai III, Hebereke no Popoon, Blocken). Ported from MAME 0.289
    src/mame/sunelectronics/shangha3.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    A 68000 at 16 MHz (IRQ 4 asserted at vblank, cleared by a write), the GA9201 blitter drawing 16 x 16 tiles (single
    sprites, zoomed, or from a tilemap in RAM) into a frame buffer that is never cleared, when the CPU writes its go
    register; the screen shows lines 16-239 of it (8 MHz pixels, 512 x 263). Shanghai III: a YM2149 (ports: the DIP
    switches) and an OKI M6295 on the 68000; Hebereke no Popoon / Blocken: a Z80 at 6 MHz with a YM3438 (its IRQ the
    Z80's NMI) and the OKI, a latch from the 68000 (IRQ 0 while pending). Pen 14 is a shadow on Shanghai III.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 16000000
#define LINE_CYCLES 1024          // (16 MHz / (8 MHz / 512))
#define Z80_LINE 384              // (6 MHz)
#define YM_LINE 512               // (8 MHz)
#define AY_LINE 96                // (1.5 MHz)
#define LINES 263
#define VBL_LINE 240
#define VIS_Y0 16
#define VIS_W 384
#define VIS_H 224
#define RAW_W 512
#define FRAME_MHZ 59411           // (8 MHz / (512 x 263))
#define OKI_CLOCK 1056000
#define AY_DIV 4

enum { M_SHANGHA3, M_HEBERPOP, M_BLOCKEN, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "shangha3", "heberpop", "blocken" };

struct s3_state {
	uint16_t ram[0x8000];        // 300000-30ffff (graphics and work RAM)
	uint16_t pal[0x800];         // palette RAM (RGBx_555)
	uint16_t gfxlist_addr;
	uint8_t flip, latch, latch_pending, ym_irq, oki_bank;
	uint32_t prot_count;
	int32_t oki_out;
	uint32_t oki_acc;
	int32_t line;
	uint8_t state_end;
};
static struct s3_state *s_p;
#define t (*s_p)

struct s3_snap {
	uint16_t pal[0x800];
	uint16_t pix[VIS_H * VIS_W];
};
static struct s3_snap *s_snap;

static int s_m;
static uint8_t *s_rom, *s_blit, *s_zrom, *s_oki_rom;
static uint32_t s_rom_size, s_blit_size, s_zrom_size, s_oki_size, s_elements;
static uint16_t *s_raw;           // the frame buffer: 512 x 263, pens 0..4095 (2048 up: shadowed)
static okim6295_t s_oki;
static ay8910_t s_ay;
static z80 s_z;
static uint8_t s_zram[0x800];
static const uint8_t *s_zmap[256];
static int s_port[4];             // INPUTS SYSTEM DSW1/DSW DSW2
static uint8_t s_drawmode[16];    // 0 source, 1 shadow, 2 none
static int32_t *s_mix;
static int s_mix_cap;

// ---- the blitter (GA9201)
static inline int gfx_pen(uint32_t code, int x, int y)
{
	// gfx_16x16x4_packed_lsb from the 16-bit big-endian region (swapped here to host words: byte ^ 1)
	const uint32_t b = (code * 128 + (uint32_t)y * 8 + (uint32_t)(x >> 1)) ^ 1;
	const uint8_t v = s_blit[b];
	return x & 1 ? v >> 4 : v & 15;
}

typedef struct { int x0, x1, y0, y1; } clip_t;

static inline void put_table(uint16_t *d, int pen, int color)
{
	const int e = s_drawmode[pen];
	if (e == 2)
		return;
	if (e == 0)
		*d = (uint16_t)(color + pen);
	else {   // (the shadow table: 0..127 -> + 128 on Shanghai III, the rest of the palette -> its shadowed half)
		const uint16_t v = *d;
		if (s_m == M_SHANGHA3 && v < 128)
			*d = (uint16_t)(v + 128);
		else if (v < 2048)
			*d = (uint16_t)(v + 2048);
	}
}

// MAME transpen / transtable (drawgfx_core): mode 0 pen 15 transparent, 1 the draw mode table
static void draw_tile(const clip_t *c, uint32_t code, uint32_t color, int flipx, int flipy, int sx, int sy, int table)
{
	code %= s_elements;
	color = (color % 128) * 16;
	int x0 = 0, x1 = 15, y0 = 0, y1 = 15;   // (the clip applied to the tile's rectangle once)
	if (sx < c->x0) x0 = c->x0 - sx;
	if (sx + 15 > c->x1) x1 = c->x1 - sx;
	if (sy < c->y0) y0 = c->y0 - sy;
	if (sy + 15 > c->y1) y1 = c->y1 - sy;
	if (x0 > x1 || y0 > y1)
		return;
	for (int y = y0; y <= y1; y++) {
		const int ry = flipy ? 15 - y : y;
		const uint8_t *src = s_blit + code * 128 + (uint32_t)ry * 8;
		uint8_t pen[16];   // (the row's pens in drawing order)
		for (int i = 0; i < 8; i++) {
			const uint8_t v = src[i ^ 1];
			pen[2 * i] = v & 15;
			pen[2 * i + 1] = v >> 4;
		}
		uint16_t *d = s_raw + (sy + y) * RAW_W + sx;
		for (int x = x0; x <= x1; x++) {
			const int p = pen[flipx ? 15 - x : x];
			if (table)
				put_table(d + x, p, (int)color);
			else if (p != 15)
				d[x] = (uint16_t)(color + (uint32_t)p);
		}
	}
}

// MAME zoom_transtable (drawgfxzoom_core)
static void draw_zoom(const clip_t *c, uint32_t code, uint32_t color, int flipx, int flipy, int destx, int desty,
                      uint32_t scalex, uint32_t scaley)
{
	if (scalex == 0x10000 && scaley == 0x10000) {
		draw_tile(c, code, color, flipx, flipy, destx, desty, 1);
		return;
	}
	if (c->x0 > c->x1 || c->y0 > c->y1)
		return;
	code %= s_elements;
	color = (color % 128) * 16;
	const uint32_t dstwidth = (scalex * 16 + 0x8000) >> 16;
	const uint32_t dstheight = (scaley * 16 + 0x8000) >> 16;
	if (dstwidth < 1 || dstheight < 1)
		return;
	int32_t dx = (int32_t)((16 << 16) / dstwidth);
	int32_t dy = (int32_t)((16 << 16) / dstheight);
	int32_t destendx = destx + (int32_t)dstwidth - 1;
	if (destx > c->x1 || destendx < c->x0)
		return;
	int32_t srcx = 0;
	if (destx < c->x0) {
		srcx = (c->x0 - destx) * dx;
		destx = c->x0;
	}
	if (destendx > c->x1)
		destendx = c->x1;
	int32_t destendy = desty + (int32_t)dstheight - 1;
	if (desty > c->y1 || destendy < c->y0)
		return;
	int32_t srcy = 0;
	if (desty < c->y0) {
		srcy = (c->y0 - desty) * dy;
		desty = c->y0;
	}
	if (destendy > c->y1)
		destendy = c->y1;
	if (flipx) {
		srcx = (int32_t)(dstwidth - 1) * dx - srcx;
		dx = -dx;
	}
	if (flipy) {
		srcy = (int32_t)(dstheight - 1) * dy - srcy;
		dy = -dy;
	}
	for (int y = desty; y <= destendy; y++, srcy += dy) {
		uint16_t *d = s_raw + y * RAW_W;
		int32_t cx = srcx;
		for (int x = destx; x <= destendx; x++, cx += dx)
			put_table(d + x, gfx_pen(code, cx >> 16, srcy >> 16), (int)color);
	}
}

// the list drawn into rows by0..by1 only (each pixel by the same operations in the same order as one pass over all rows)
static void blitter_rows(int by0, int by1)
{
	const uint16_t *ram = t.ram;
	for (int offs = t.gfxlist_addr << 3; offs < 0x8000; offs += 16) {
		int code = ram[offs + 1];
		const int color = ram[offs + 5] & 0x7f;
		int flipx = ram[offs + 4] & 1;
		int flipy = ram[offs + 4] & 2;
		int sx = (ram[offs + 2] & 0x1ff0) >> 4;
		if (sx >= 0x180) sx -= 0x200;
		int sy = (ram[offs + 3] & 0x1ff0) >> 4;
		if (sy >= 0x100) sy -= 0x200;
		const int sizex = ram[offs + 6];
		const int sizey = ram[offs + 7];
		const int zoomx = ram[offs + 10];
		const int zoomy = ram[offs + 13];
		if (t.flip) {
			sx = 383 - sx - sizex;
			sy = 255 - sy - sizey;
			flipx = !flipx;
			flipy = !flipy;
		}
		if (!((sizex || sizey) && sizex < 512 && sizey < 256 && zoomx < 0x1f0 && zoomy < 0x1f0))
			continue;
		clip_t c = { sx, sx + sizex, sy, sy + sizey };
		if (c.x0 < 0) c.x0 = 0;
		if (c.x1 > RAW_W - 1) c.x1 = RAW_W - 1;
		if (c.y0 < 0) c.y0 = 0;
		if (c.y1 > LINES - 1) c.y1 = LINES - 1;
		if (c.y0 < by0) c.y0 = by0;
		if (c.y1 > by1) c.y1 = by1;
		if (ram[offs + 4] & 0x08) {   // tilemap
			const int condensed = ram[offs + 4] & 0x04;
			int srcx = ram[offs + 8] / 16;
			int srcy = ram[offs + 9] / 16;
			const int dispx = srcx & 0x0f;
			const int dispy = srcy & 0x0f;
			int h = (sizey + 15) / 16 + 1;
			int w = (sizex + 15) / 16 + 1;
			if (condensed) {
				h *= 2;
				w *= 2;
				srcx /= 8;
				srcy /= 8;
			} else {
				srcx /= 16;
				srcy /= 16;
			}
			if (c.x0 > c.x1 || c.y0 > c.y1)
				continue;
			for (int y = 0; y < h; y++)
				for (int x = 0; x < w; x++) {
					int dx, dy, tile;
					if (condensed) {
						const int addr = ((y + srcy) & 0x1f) | (((x + srcx) & 0xff) << 5);
						tile = ram[addr];
						dx = 8 * x * (0x200 - zoomx) / 0x100 - dispx;
						dy = 8 * y * (0x200 - zoomy) / 0x100 - dispy;
					} else {
						const int addr = ((y + srcy) & 0x0f) | (((x + srcx) & 0xff) << 4) | (((y + srcy) & 0x10) << 8);
						tile = ram[addr];
						dx = 16 * x * (0x200 - zoomx) / 0x100 - dispx;
						dy = 16 * y * (0x200 - zoomy) / 0x100 - dispy;
					}
					dx = flipx ? sx + sizex - 15 - dx : sx + dx;
					dy = flipy ? sy + sizey - 15 - dy : sy + dy;
					draw_tile(&c, (uint32_t)((tile & 0x0fff) | (code & 0xf000)), (uint32_t)((tile >> 12) | (color & 0x70)),
					          flipx, flipy, dx, dy, 0);
				}
		} else if (zoomx <= 1 && zoomy <= 1)
			draw_zoom(&c, (uint32_t)code, (uint32_t)color, flipx, flipy, sx, sy, 0x1000000, 0x1000000);
		else {
			const int w = (sizex + 15) / 16;
			for (int x = 0; x < w; x++) {
				draw_zoom(&c, (uint32_t)code, (uint32_t)color, flipx, flipy, sx + 16 * x, sy,
				          (uint32_t)(0x200 - zoomx) * 0x100, (uint32_t)(0x200 - zoomy) * 0x100);
				if ((code & 0x000f) == 0x0f)
					code = (code + 0x100) & 0xfff0;
				else
					code++;
			}
		}
	}
}

// a pass over the list redraws up to the whole screen many times (Blocken: 70 screen-sized tilemaps and 330 sprites, a
// few times a second; 50 ms on the Vita): the rows in two bands, the upper on the second worker (CPU3 on the Vita),
// the lower here. The worker reads the RAM and writes its rows of s_raw only while the emulation thread waits for it
#define BAND_SPLIT 136
static int s_band_job;
static volatile int s_band_req;   // (the job drains what is asked: aux_sync may run it again)
static void band_job(void)
{
	if (__atomic_load_n(&s_band_req, __ATOMIC_ACQUIRE)) {
		blitter_rows(0, BAND_SPLIT - 1);
		__atomic_store_n(&s_band_req, 0, __ATOMIC_RELEASE);
	}
}
static void blitter_go(void)
{
	if (!s_band_job) {
		blitter_rows(0, LINES - 1);
		return;
	}
	__atomic_store_n(&s_band_req, 1, __ATOMIC_RELEASE);
	rbx_aux2_kick();
	blitter_rows(BAND_SPLIT, LINES - 1);
	rbx_aux2_sync();
}

// ---- sound
static uint8_t oki_banked(void *user, uint32_t a)   // (Blocken: 0x20000-0x3ffff banked in 0x20000 steps)
{
	(void)user;
	uint32_t o = a < 0x20000 ? a : (uint32_t)t.oki_bank * 0x20000 + (a - 0x20000);
	return o < s_oki_size ? s_oki_rom[o] : 0;
}

static void oki_set_bank(void)
{
	if (s_m == M_HEBERPOP)
		s_oki.bank = (uint32_t)t.oki_bank * 0x40000;
}

static void coinctrl_w(uint8_t v)
{
	if (s_m == M_HEBERPOP) {
		t.oki_bank = (v >> 3) & 1;
		oki_set_bank();
	} else if (s_m == M_BLOCKEN)
		t.oki_bank = (v >> 4) & 3;
}

// ---- main CPU
static int vblank(void) { return t.line >= VBL_LINE || t.line < VIS_Y0; }

static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x800000 && a < 0xb80000 && s_m != M_SHANGHA3) {
		const uint32_t o = a - 0x800000;
		return o + 1 < s_blit_size ? m68k_word(s_blit, o) : 0xffff;
	}
	if (s_m == M_SHANGHA3) {
		switch (a) {
		case 0x200000: return (uint16_t)rbx_port_read(s_port[0]);
		case 0x200002: return (uint16_t)((rbx_port_read(s_port[1]) & ~0x80u) | (vblank() ? 0x80 : 0));
		case 0x20001e: return ay8910_data_r(&s_ay);
		case 0x20004e: {
			static const uint16_t result[] = { 0x0, 0x1, 0x3, 0x7, 0xf, 0xe, 0xc, 0x8, 0x0 };
			return result[t.prot_count++ % 9];
		}
		case 0x20006e: return oki_read(&s_oki);
		}
		return 0;
	}
	const uint32_t io = s_m == M_HEBERPOP ? 0x200000 : 0x100000;
	if (a == io) return (uint16_t)((rbx_port_read(s_port[0]) & ~0x8080u) | (vblank() ? 0x8080 : 0));
	if (a == io + 2) return (uint16_t)rbx_port_read(s_port[1]);
	if (a == io + 4) return (uint16_t)rbx_port_read(s_port[2]);
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}
static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x340000 && a < 0x340002) {
		if (mask & 0xff)
			t.flip = (uint8_t)(v & 0x80);
		return;
	}
	if (a == 0x360000) {
		t.gfxlist_addr = (uint16_t)((t.gfxlist_addr & ~mask) | (v & mask));
		return;
	}
	if (s_m == M_SHANGHA3) {
		switch (a) {
		case 0x200008: blitter_go(); break;
		case 0x20000a: m68k_bus_set_line(4, 0); break;
		case 0x20000c: if (mask & 0xff00) coinctrl_w((uint8_t)(v >> 8)); break;
		case 0x20002e: if (mask & 0xff) ay8910_data_w(&s_ay, (uint8_t)v); break;
		case 0x20003e: if (mask & 0xff) ay8910_address_w(&s_ay, (uint8_t)v); break;
		case 0x20006e: if (mask & 0xff) oki_write(&s_oki, (uint8_t)v); break;
		}
		return;
	}
	const uint32_t io = s_m == M_HEBERPOP ? 0x200000 : 0x100000;
	if (a == io + 8)
		blitter_go();
	else if (a == io + 0xa)
		m68k_bus_set_line(4, 0);
	else if (a == io + 0xc) {
		if (mask & 0xff) coinctrl_w((uint8_t)v);
	} else if (a == io + 0xe) {
		if (mask & 0xff) {
			t.latch = (uint8_t)v;
			t.latch_pending = 1;
		}
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- sound CPU (Hebereke no Popoon, Blocken)
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0xf800)
		return s_zram[a & 0x7ff];
	return a < s_zrom_size ? s_zrom[a] : 0xff;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf800)
		s_zram[a & 0x7ff] = v;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port < 4)
		return rbx_ym_read(0, port & 3);
	if (port == 0x80)
		return oki_read(&s_oki);
	if (port == 0xc0) {
		t.latch_pending = 0;
		return t.latch;
	}
	return 0xff;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port < 4)
		rbx_ym_write(0, port & 3, v);
	else if (port == 0x80)
		oki_write(&s_oki, v);
}
static void ym_irq(int state)
{
	if (state && !t.ym_irq)
		z80_gen_nmi(&s_z);
	t.ym_irq = (uint8_t)(state != 0);
}

static void z_setup(z80 *z)
{
	z->read_byte = z_read;
	z->write_byte = z_write;
	z->port_in = z_in;
	z->port_out = z_out;
	z->read_map = s_zmap;
	z->userdata = NULL;
}

// ---- video
static void capture(void)
{
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	for (int y = 0; y < VIS_H; y++)
		memcpy(s_snap->pix + y * VIS_W, s_raw + (y + VIS_Y0) * RAW_W, VIS_W * 2);
}

static inline int pal5(int v) { return v << 3 | v >> 2; }

static void s3_render(void)
{
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 0x800; i++) {
		const unsigned p = s_snap->pal[i];
		const int r = pal5((p >> 11) & 31), g = pal5((p >> 6) & 31), b = pal5((p >> 1) & 31);
		pal[i] = (uint32_t)(r << 16 | g << 8 | b);
		// (the shadow group: contrast 0.6)
		const int rs = (int)((float)r * 0.6f), gs = (int)((float)g * 0.6f), bs = (int)((float)b * 0.6f);
		pal[i + 0x800] = (uint32_t)(rs << 16 | gs << 8 | bs);
	}
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + (size_t)y * (size_t)rbx_video.pitch, s_snap->pix + y * VIS_W, VIS_W * 2);
}

// ---- the frame
static void s3_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		t.line = line;
		if (line == VBL_LINE) {
			rbx_video_wait_idle();
			capture();
			rbx_video_frame_done();
			m68k_bus_set_line(4, 1);
		}
		m68k_execute(LINE_CYCLES);
		int got;
		if (s_m == M_SHANGHA3)
			got = ay8910_render(&s_ay, AY_LINE, s_mix + n, s_mix_cap - n);
		else {
			int irq = t.latch_pending;
			z80_run(&s_z, s_z.cyc + Z80_LINE, &irq, 0);
			got = rbx_ym_advance(0, YM_LINE, s_mix + n, s_mix_cap - n);
		}
		// (the OKI at its 8 kHz, held between its samples)
		const uint32_t out_rate = s_m == M_SHANGHA3 ? ay8910_rate(&s_ay) : rbx_ym_rate(0);
		for (int i = 0; i < got; i++) {
			t.oki_acc += s_oki.rate;
			while (t.oki_acc >= out_rate) {
				t.oki_acc -= out_rate;
				t.oki_out = oki_sample(&s_oki);
			}
			s_mix[n + i] += t.oki_out;
		}
		n += got;
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

// ---- machine
static void s3_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(struct s3_state, state_end));
	memset(s_raw, 0, RAW_W * LINES * 2);
	memset(s_zram, 0, sizeof(s_zram));
	oki_reset(&s_oki);
	oki_set_bank();
	if (s_m == M_SHANGHA3)
		ay8910_reset(&s_ay);
	else {
		rbx_ym_reset(0);
		z80_init(&s_z);
		z_setup(&s_z);
		s_z.int_data = 0xff;   // (init_heberpop: IM 0, RST 38h)
	}
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void s3_exit(void)
{
	rbx_video_wait_idle();
	if (s_band_job)
		rbx_aux2_set_job(NULL);
	s_band_job = 0;
	m68k_set_mame_timing(0);
	if (s_m != M_SHANGHA3)
		rbx_ym_exit(0);
	free(s_mix); s_mix = NULL;
	free(s_raw); s_raw = NULL;
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

static int s3_cfg(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return i;
	return -1;
}

static uint8_t ay_porta(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[2]); }
static uint8_t ay_portb(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[3]); }

static int s3_init(const rbx_game *g)
{
	s_m = s3_cfg(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: not supported", g->set);
		return -1;
	}
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap))) ||
	    !(s_raw = calloc(RAW_W * LINES, 2))) {
		rbx_fail("%s: out of memory", g->set);
		s3_exit();
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_blit = rbx_region("blitter", &s_blit_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	s_zrom = s_m == M_SHANGHA3 ? NULL : rbx_region("audiocpu", &s_zrom_size);
	if (!s_rom || !s_blit || !s_oki_rom || (s_m != M_SHANGHA3 && !s_zrom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		s3_exit();
		return -1;
	}
	s_elements = s_blit_size / 128;
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_bus_swap16(s_blit, s_blit_size);
	for (int i = 0; i < 16; i++)
		s_drawmode[i] = 0;
	s_drawmode[14] = s_m == M_SHANGHA3 ? 1 : 0;
	s_drawmode[15] = 2;
	static const char *const pn3[4] = { "INPUTS", "SYSTEM", "DSW1", "DSW2" };
	static const char *const pn[4] = { "INPUTS", "SYSTEM", "DSW", "DSW" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(s_m == M_SHANGHA3 ? pn3[i] : pn[i]);

	oki_init(&s_oki, OKI_CLOCK, 1, s_oki_rom, s_oki_size, 256);
	if (s_m == M_BLOCKEN) {
		s_oki.read = oki_banked;
		s_oki.user = NULL;
	}
	uint32_t rate;
	if (s_m == M_SHANGHA3) {
		ay8910_init(&s_ay, AY8910_TYPE_YM2149, 1500000, AY8910_LEGACY_OUTPUT, 77, AY_DIV, 0);   // (0.30)
		s_ay.port_a_read = ay_porta;
		s_ay.port_b_read = ay_portb;
		rate = ay8910_rate(&s_ay);
	} else {
		memset(s_zmap, 0, sizeof(s_zmap));
		for (int p = 0; p < 0xf8 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
			s_zmap[p] = s_zrom + p * 256;
		for (int p = 0xf8; p < 0x100; p++)
			s_zmap[p] = s_zram + (p - 0xf8) * 256;
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM3438;
		yc.clock = 8000000;
		yc.gain[0] = yc.gain[1] = 102;   // (0.40 each)
		yc.irq = ym_irq;
		if (rbx_ym_init(0, &yc)) {
			rbx_fail("%s: out of memory", g->set);
			s3_exit();
			return -1;
		}
		rate = rbx_ym_rate(0);
	}
	s_mix_cap = (int)(rate / 50) + 512;
	if (!(s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t))) || rbx_audio_setup(rate) ||
	    rbx_video_setup(VIS_W, VIS_H, 0x1000)) {
		rbx_fail("%s: out of memory", g->set);
		s3_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);   // (MAME's 68000: MULU / MULS / DIVU / DIVS by their operands)
	m68k_bus_reset_map();
	const uint32_t rom_map = s_m == M_SHANGHA3 ? 0x80000 : 0x100000;   // (shangha3u's second half unmapped)
	m68k_bus_map(0x000000, rom_map - 1, s_rom, s_rom_size < rom_map ? s_rom_size : rom_map, 1, 0);
	if (s_m == M_BLOCKEN)
		m68k_bus_map(0x200000, 0x200fff, t.pal, sizeof(t.pal), 1, 1);
	else
		m68k_bus_map(0x100000, 0x100fff, t.pal, sizeof(t.pal), 1, 1);
	m68k_bus_map(0x300000, 0x30ffff, t.ram, sizeof(t.ram), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	s_band_job = !getenv("RBX_S3_ONEBAND");
	if (s_band_job) {
		rbx_aux2_set_job(band_job);
		rbx_aux2_set_alone(1);
	}
	s3_reset();
	return 0;
}

static int s3_state_io(void *ctx, int load)
{
	rbx_video_wait_idle();
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "s3", &t, (uint32_t)offsetof(struct s3_state, state_end));
	rc |= rbx_state_io(ctx, "s3_raw", s_raw, RAW_W * LINES * 2);
	rc |= rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	if (s_m == M_SHANGHA3)
		rc |= rbx_state_io(ctx, "ay", &s_ay, (uint32_t)AY8910_STATE_END);
	else {
		z80 z = s_z;
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		rc |= rbx_state_io(ctx, "zram", s_zram, sizeof(s_zram));
		rc |= rbx_ym_state(0, ctx, load);
		if (!rc && load) {
			z_setup(&z);
			s_z = z;
		}
	}
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		oki_set_bank();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int s3_save(void *ctx) { return s3_state_io(ctx, 0); }
static int s3_load(void *ctx) { return s3_state_io(ctx, 1); }
static int s3_supported(const char *machine) { return s3_cfg(machine) >= 0; }

const rbx_driver rbx_drv_shangha3 = { "Sun Electronics Shanghai III", s3_init, s3_exit, s3_reset, s3_frame, s3_save,
                                      s3_load, s3_supported, s3_render, NULL };
