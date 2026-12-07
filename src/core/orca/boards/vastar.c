/*  Vastar / Planet Probe, ported from MAME src/mame/orca/vastar.cpp and orca/vastar_viddev.cpp (BSD-3-Clause,
    copyright-holders: Allard van der Bas). Two Z80s at 3.072 MHz: the main one (an NMI each vblank when its LS259's
    bit 0 allows it; bit 2 holds the second in reset) and the second (IRQ 0 at 242 Hz, the inputs, an AY-3-8910 whose
    ports read the DIP switches), sharing 2 KB. Video (ORCA OVG-46C): two 32 x 32 background tilemaps of 2-bit tiles
    scrolled by column, a 32 x 32 text tilemap and two banks of 8 sprites (16 x 16 or 16 x 32), their order chosen by
    the mixer register 0xc000; colours from three 4-bit PROMs. Dog Fight (prototype; the OVG-40c video board of
    zodiack.c) is not supported.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 3072000   // (18.432 MHz / 6)
#define FRAME_MHZ 60580
// MAME's scheduler, in attoseconds from the frame's start (the vblank): the Z80s' cycle (and its divshift / divisor),
// the frame (60.58 Hz, 256 lines), scanline 0's timer 16 lines after the vblank, the second CPU's 242 Hz IRQ, the sound
// manager's 50 Hz update, the quantum (set_maximum_quantum 600 Hz). The CPUs run a timeslice each in turn up to the
// next timer or quantum's end, as MAME (vastar's attract mode picks its enemies off their shared RAM's timing)
#define AS_CYC 325520833333LL
#define AS_DIV 1271565755ULL
#define AS_FRAME 16507098052162430LL
#define AS_SL0 1031693628260144LL
#define AS_IRQ 4132231404958677LL
#define AS_SND 20000000000000000LL
#define AS_QUANT 1666666666666666LL
#define AS_NEVER 0x7fffffffffffffffLL
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224

struct vs_state {
	uint8_t bg1[0x1000];     // 0x8000 (mirror 0xa000)
	uint8_t bg0[0x1000];     // 0x9000 (mirror 0xb000)
	uint8_t fg[0xc00];       // 0xc400
	uint8_t share[0x800];    // main 0xf000, second 0x4000
	uint8_t prio, latch;     // 0xc000; the LS259 (bit 0 NMI enable, 1 flip, 2 the second CPU runs)
	uint8_t sub_reset, sync_reset;   // (the second CPU held in reset; the value a synchronised write sets)
	int32_t irq, sirq;
	int64_t base, mt, st;            // the scheduler's time and the CPUs' (attoseconds from the frame's start)
	int64_t nsl0, nirq, nsnd, nsync; // the timers' next expiry
	uint64_t subcyc, aydone;         // the second CPU's cycles (AY at half its clock)
	ay8910_t ay;
	uint8_t state_end;
};
static struct vs_state *s_p;
#define t (*s_p)

static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static uint8_t *s_fgt, *s_bgt[2], *s_spr, *s_sprw;   // decoded: a byte a pixel
static uint32_t s_pal[256];
static uint8_t *s_map[256], *s_smap[256];
static z80 s_z, s_zs;
static int s_port[5];   // P1 P2 SYSTEM DSW1 DSW2
static int32_t s_mix[4096];
static int s_mix_n;
static struct { uint8_t bg[2][0x1000]; uint8_t fg[0xc00]; uint8_t prio, flip; } *s_snap;   // (bg[0] = bg0 at 0x9000)

// ---- main CPU ----
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_map[a >> 8];
	if (p)
		return p[a & 0xff];
	return 0;
}
static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0xc000) {
		if (a & 0x1000)
			t.bg0[a & 0xfff] = v;
		else
			t.bg1[a & 0xfff] = v;
	} else if (a == 0xc000)
		t.prio = v;
	else if (a >= 0xc400 && a < 0xd000)
		t.fg[a - 0xc400] = v;
	else if (a >= 0xf000 && a < 0xf800)
		t.share[a & 0x7ff] = v;
}
static uint8_t m_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0; }
static void cpus_sub(void);
static unsigned long s_run_start;   // (the main CPU's cycle at its timeslice's start)
static void m_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	port &= 0x0f;
	if (port >= 8)
		return;
	const uint8_t old = t.latch;
	t.latch = (uint8_t)((t.latch & ~(1 << port)) | ((v & 1) << port));
	if ((t.latch ^ old) & 4) {   // (bit 2 low: the second CPU's reset, set_input_line synchronised: a timer now that
		// ends the main CPU's timeslice; the second catches up, then the line changes)
		t.sync_reset = (uint8_t)!(t.latch & 4);
		t.nsync = t.mt + (int64_t)(s_z.cyc - s_run_start) * AS_CYC;
		z80_break = 1;
	}
}

// ---- second CPU ----
static uint8_t s_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_smap[a >> 8];
	if (p)
		return p[a & 0xff];
	switch (a) {
	case 0x8000: return (uint8_t)rbx_port_read(s_port[1]);
	case 0x8040: return (uint8_t)rbx_port_read(s_port[0]);
	case 0x8080: return (uint8_t)rbx_port_read(s_port[2]);
	}
	return 0;
}
static void s_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4800)
		t.share[a & 0x7ff] = v;
}
static uint8_t s_in(z80 *z, uint8_t port)
{
	(void)z;
	if ((port & 0x0f) == 2)
		return ay8910_data_r(&t.ay);
	return 0;
}
static void s_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	port &= 0x0f;
	if (port < 2)
		ay8910_write(&t.ay, port, v);
}
static uint8_t ay_dsw1(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[3]); }
static uint8_t ay_dsw2(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port[4]); }

static void maps(void)
{
	memset(s_map, 0, sizeof(s_map));
	memset(s_smap, 0, sizeof(s_smap));
	for (int p = 0; p < 0x80 && (uint32_t)p * 256 + 256 <= s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	for (int p = 0; p < 0x10; p++) {
		s_map[0x80 + p] = s_map[0xa0 + p] = t.bg1 + p * 256;
		s_map[0x90 + p] = s_map[0xb0 + p] = t.bg0 + p * 256;
	}
	for (int p = 0; p < 0x0c; p++)
		s_map[0xc4 + p] = t.fg + p * 256;
	for (int p = 0; p < 8; p++)
		s_map[0xf0 + p] = s_smap[0x40 + p] = t.share + p * 256;
	for (int p = 0; p < 0x20 && (uint32_t)p * 256 + 256 <= s_srom_size; p++)
		s_smap[p] = s_srom + p * 256;
}
static void cpus_sub(void)
{
	z80_init(&s_zs);
	s_zs.read_byte = s_read;
	s_zs.write_byte = s_write;
	s_zs.port_in = s_in;
	s_zs.port_out = s_out;
	s_zs.read_map = (const uint8_t *const *)s_smap;
}
static void cpus(void)
{
	z80_init(&s_z);
	s_z.read_byte = m_read;
	s_z.write_byte = m_write;
	s_z.port_in = m_in;
	s_z.port_out = m_out;
	s_z.read_map = (const uint8_t *const *)s_map;
	cpus_sub();
}

// ---- video ----
// a background (which 0: bg0 at 0x9000, tiles of bgtiles1; 1: bg1 at 0x8000, bgtiles0), scrolled by column; the
// text layer (which 2) not scrolled. Flipped, the 256 x 256 picture turns round
static void draw_tmap(int which, int opaque)
{
	const uint8_t *ram = which == 2 ? s_snap->fg : s_snap->bg[which];
	const uint8_t *gfx = which == 2 ? s_fgt : s_bgt[which];
	const uint8_t *scroll = s_snap->fg + (which ? 0x3e0 : 0x3c0);
	const int ocode = 0x800, oattr = which == 2 ? 0x400 : 0, ocol = which == 2 ? 0 : 0xc00;
	const int flip = s_snap->flip;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++) {   // (a tile column at a time: 8 pixels share the scroll, the code and the row)
		uint16_t *d = bm + y * pitch;
		const int sy = flip ? 255 - (y + VIS_Y0) : y + VIS_Y0;
		for (int x = 0; x < VIS_W; x += 8) {
			const int col = (flip ? 255 - x : x) >> 3;
			const int my = which == 2 ? sy : (sy + scroll[col]) & 255;
			const int idx = (my >> 3) * 32 + col;
			const int code = ram[idx + ocode] | (ram[idx + oattr] << 8);
			const int ry = (code & 0x800) ? 7 - (my & 7) : (my & 7);
			const uint8_t *row = gfx + (code & 0x1ff) * 64 + ry * 8;
			const uint16_t pb = (uint16_t)((ram[idx + ocol] & 0x3f) * 4);
			const int rev = ((code & 0x400) != 0) ^ flip;   // (pixel i of the 8 is row[i], or row[7 - i])
			uint16_t *dd = d + x;
			if (opaque) {
				if (rev)
					for (int i = 0; i < 8; i++) dd[i] = (uint16_t)(pb + row[7 - i]);
				else
					for (int i = 0; i < 8; i++) dd[i] = (uint16_t)(pb + row[i]);
			} else {
				for (int i = 0; i < 8; i++) {
					const uint8_t px = row[rev ? 7 - i : i];
					if (px)
						dd[i] = (uint16_t)(pb + px);
				}
			}
		}
	}
}
#define draw_bg(w, o) draw_tmap(w, o)
#define draw_fg(o) draw_tmap(2, o)
static void spr_put(const uint8_t *src, int h, int color, int flipx, int flipy, int sx, int sy)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int r = 0; r < h; r++) {
		const int yy = sy + r - VIS_Y0;
		if (yy < 0 || yy >= VIS_H)
			continue;
		const uint8_t *s = src + (flipy ? h - 1 - r : r) * 16;
		uint16_t *d = bm + yy * pitch;
		for (int c = 0; c < 16; c++) {
			const int xx = sx + c;
			const uint8_t px = s[flipx ? 15 - c : c];
			if (px && xx >= 0 && xx < VIS_W)
				d[xx] = (uint16_t)(color * 4 + px);
		}
	}
}
static void draw_sprites(int rambase, int tilebase)
{
	const uint8_t *sr = s_snap->fg + rambase;
	for (int offs = 0; offs < 0x10; offs += 2) {
		const int cx = sr[0x800 + offs], at = sr[0x400 + offs];
		const int code = ((cx & 0xfc) >> 2) + ((at & 1) << 6) + tilebase;
		const int sx = sr[0x800 + offs + 1];
		int sy = sr[offs];
		const int color = sr[offs + 1] & 0x3f;
		const int flipy = (cx & 1) ^ s_snap->flip, flipx = ((cx >> 1) & 1) ^ s_snap->flip;
		if (at & 0x08) {   // (double height)
			if (!s_snap->flip)
				sy = 224 - sy;
			const uint8_t *src = s_sprw + ((code / 2) & 0x7f) * 512;
			spr_put(src, 32, color, flipx, flipy, sx, sy);
			spr_put(src, 32, color, flipx, flipy, sx, sy + 256);
			spr_put(src, 32, color, flipx, flipy, sx - 256, sy);
			spr_put(src, 32, color, flipx, flipy, sx - 256, sy + 256);
		} else {
			if (!s_snap->flip)
				sy = 240 - sy;
			const uint8_t *src = s_spr + (code & 0xff) * 256;
			spr_put(src, 16, color, flipx, flipy, sx, sy);
			spr_put(src, 16, color, flipx, flipy, sx - 256, sy);
		}
	}
}
static void vs_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	switch (s_snap->prio) {
	case 0:
		draw_bg(0, 1);
		draw_sprites(0x30, 0x80);
		draw_sprites(0x10, 0x00);
		draw_bg(1, 0);
		draw_fg(0);
		break;
	case 1:   // (Planet Probe)
		draw_bg(0, 1);
		draw_bg(1, 0);
		draw_sprites(0x30, 0x80);
		draw_sprites(0x10, 0x00);
		draw_fg(0);
		break;
	case 2:
		draw_bg(0, 1);
		draw_sprites(0x30, 0x80);
		draw_sprites(0x10, 0x00);
		draw_bg(0, 0);
		draw_bg(1, 0);
		draw_fg(0);
		break;
	case 3:
		draw_bg(0, 1);
		draw_bg(1, 0);
		draw_fg(0);
		draw_sprites(0x30, 0x80);
		draw_sprites(0x10, 0x00);
		break;
	case 4:
		draw_fg(1);
		draw_sprites(0x30, 0x80);
		draw_sprites(0x10, 0x00);
		draw_bg(0, 0);
		draw_bg(1, 0);
		break;
	default:   // (MAME draws nothing: the bitmap keeps what it had)
		break;
	}
}

static void vblank(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bg[0], t.bg0, sizeof(t.bg0));
	memcpy(s_snap->bg[1], t.bg1, sizeof(t.bg1));
	memcpy(s_snap->fg, t.fg, sizeof(t.fg));
	s_snap->prio = t.prio;
	s_snap->flip = (t.latch >> 1) & 1;
	rbx_video_frame_done();
	if (t.latch & 1)
		z80_gen_nmi(&s_z);
}

static void render_ay(void)
{
	const int room = (int)(sizeof(s_mix) / sizeof(s_mix[0]));
	const uint64_t due = t.subcyc >> 1;
	if (due > t.aydone) {
		s_mix_n += ay8910_render(&t.ay, (uint32_t)(due - t.aydone), s_mix + s_mix_n, room - s_mix_n);
		t.aydone = due;
	}
}

// one timeslice up to target (MAME device_scheduler::timeslice)
static void timeslice(int64_t target)
{
	int64_t delta = target - t.mt;
	if (delta >= AS_CYC) {
		const unsigned long n = (unsigned long)(((uint64_t)delta >> 8) / AS_DIV);
		s_run_start = s_z.cyc;
		z80_run(&s_z, s_run_start + n, &t.irq, 1);
		z80_break = 0;
		t.mt += (int64_t)(s_z.cyc - s_run_start) * AS_CYC;   // (the last instruction's overrun counted, as MAME)
		if (t.mt < target)
			target = t.mt > t.base ? t.mt : t.base;
	}
	delta = target - t.st;
	if (delta >= AS_CYC) {
		const unsigned long n = (unsigned long)(((uint64_t)delta >> 8) / AS_DIV);
		const unsigned long c0 = s_zs.cyc;
		if (t.sub_reset)   // (suspended, eating its cycles)
			s_zs.cyc = c0 + n;
		else
			z80_run(&s_zs, c0 + n, &t.sirq, 1);
		const unsigned long ran = s_zs.cyc - c0;
		t.st += (int64_t)ran * AS_CYC;
		t.subcyc += ran;
	}
	t.base = target;
	render_ay();
}

static void vs_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int done = 0;
	while (!done) {
		int64_t nt = AS_FRAME;
		if (t.nsl0 < nt) nt = t.nsl0;
		if (t.nirq < nt) nt = t.nirq;
		if (t.nsnd < nt) nt = t.nsnd;
		while (t.base < nt && t.base < t.nsync) {
			const int64_t target = t.base + AS_QUANT < nt ? t.base + AS_QUANT : nt;
			timeslice(target);
		}
		// the timers due, in their order
		for (;;) {
			int64_t e = done ? AS_NEVER : AS_FRAME;
			int w = 0;
			if (t.nsync < e) { e = t.nsync; w = 1; }
			if (t.nsl0 < e) { e = t.nsl0; w = 2; }
			if (t.nirq < e) { e = t.nirq; w = 3; }
			if (t.nsnd < e) { e = t.nsnd; w = 4; }
			if (e > t.base)
				break;
			switch (w) {
			case 0: vblank(); done = 1; break;
			case 1:
				t.nsync = AS_NEVER;
				if (t.sync_reset != t.sub_reset) {
					t.sub_reset = t.sync_reset;
					if (!t.sub_reset) {   // (released: the device reset, its periodic IRQ timer started again)
						const unsigned long c = s_zs.cyc;
						cpus_sub();
						s_zs.cyc = c;
						t.nirq = t.base + AS_IRQ;
					}
				}
				break;
			case 2: t.nsl0 += AS_FRAME; break;
			case 3: t.sirq = 1; t.nirq += AS_IRQ; break;   // (irq0_line_hold)
			case 4: t.nsnd += AS_SND; break;
			}
		}
	}
	// the next frame's times from its start
	t.base -= AS_FRAME;
	t.mt -= AS_FRAME;
	t.st -= AS_FRAME;
	t.nsl0 -= AS_FRAME;
	t.nirq -= AS_FRAME;
	t.nsnd -= AS_FRAME;
	if (t.nsync != AS_NEVER)
		t.nsync -= AS_FRAME;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void vs_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(struct vs_state, ay));
	t.sub_reset = t.sync_reset = 1;   // (the LS259 cleared: the second CPU held)
	// the machine starts at scanline 0, 16 lines after a vblank (the first vblank 240 lines on, as MAME's snapshots)
	t.base = t.mt = t.st = AS_SL0;
	t.nsl0 = AS_SL0 + AS_FRAME;
	t.nirq = AS_SL0 + AS_IRQ;
	t.nsnd = AS_SL0 + AS_SND;
	t.nsync = AS_NEVER;
	ay8910_reset(&t.ay);
	maps();
	cpus();
	s_mix_n = 0;
	memset(s_mix, 0, sizeof(s_mix));
}

static void vs_exit(void)
{
	free(s_fgt); s_fgt = NULL;
	free(s_bgt[0]); s_bgt[0] = NULL;
	free(s_bgt[1]); s_bgt[1] = NULL;
	free(s_spr); s_spr = NULL;
	free(s_sprw); s_sprw = NULL;
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

// charlayout: 8 x 8, 2 planes at bits 0 and 4 of a byte (plane 0 the high bit), x 0..3 then 8 bytes on, 16 bytes a tile
static void decode_chars(uint8_t *dst, const uint8_t *src, uint32_t n)
{
	for (uint32_t c = 0; c < n; c++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				const uint8_t b = src[c * 16 + (uint32_t)((x >> 2) * 8 + y)];
				const int bit = 3 - (x & 3);
				dst[c * 64 + (uint32_t)(y * 8 + x)] = (uint8_t)(((b >> (bit + 4)) & 1) << 1 | ((b >> bit) & 1));
			}
}
// spritelayout(dw): 16 x 16 (32), the 4-pixel groups 8 bytes apart, rows 8 .. 15 32 bytes on (16 .. 31: 64, 96)
static void decode_sprites(uint8_t *dst, const uint8_t *src, uint32_t n, int h)
{
	const uint32_t size = (uint32_t)h * 4;
	for (uint32_t c = 0; c < n; c++)
		for (int y = 0; y < h; y++)
			for (int x = 0; x < 16; x++) {
				const uint8_t b = src[c * size + (uint32_t)((y >> 3) * 32 + (x >> 2) * 8 + (y & 7))];
				const int bit = 3 - (x & 3);
				dst[c * (uint32_t)(h * 16) + (uint32_t)(y * 16 + x)] =
					(uint8_t)(((b >> (bit + 4)) & 1) << 1 | ((b >> bit) & 1));
			}
}

static int vs_init(const rbx_game *g)
{
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap))) || !(s_fgt = malloc(512 * 64)) ||
	    !(s_bgt[0] = malloc(512 * 64)) || !(s_bgt[1] = malloc(512 * 64)) || !(s_spr = malloc(256 * 256)) ||
	    !(s_sprw = malloc(128 * 512))) {
		rbx_fail("%s: out of memory", g->set);
		vs_exit();
		return -1;
	}
	uint32_t fs, ss, b0s, b1s, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	const uint8_t *fg = rbx_region("fgtiles", &fs), *spr = rbx_region("sprites", &ss);
	const uint8_t *b0 = rbx_region("bgtiles0", &b0s), *b1 = rbx_region("bgtiles1", &b1s);
	const uint8_t *pr = rbx_region("vasvid:proms", &ps);
	if (!s_rom || !s_srom || !fg || !spr || !b0 || !b1 || !pr || fs < 0x2000 || ss < 0x4000 || b0s < 0x2000 ||
	    b1s < 0x2000 || ps < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		vs_exit();
		return -1;
	}
	decode_chars(s_fgt, fg, 512);
	decode_chars(s_bgt[0], b1, 512);   // (bg0's tiles: gfx 4, bgtiles1)
	decode_chars(s_bgt[1], b0, 512);   // (bg1's: gfx 3, bgtiles0)
	decode_sprites(s_spr, spr, 256, 16);
	decode_sprites(s_sprw, spr, 128, 32);
	for (int i = 0; i < 256; i++) {   // (RGB_444_PROMS)
		int c[3];
		for (int k = 0; k < 3; k++) {
			const uint8_t v = pr[i + k * 256];
			c[k] = 0x0e * (v & 1) + 0x1f * ((v >> 1) & 1) + 0x43 * ((v >> 2) & 1) + 0x8f * ((v >> 3) & 1);
		}
		s_pal[i] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
	}
	static const char *const pn[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(pn[i]);
	ay8910_init(&t.ay, AY8910_TYPE_AY8910, CPU_CLOCK / 2, AY8910_LEGACY_OUTPUT, 128, 4, 0);   // (0.50)
	t.ay.port_a_read = ay_dsw1;
	t.ay.port_b_read = ay_dsw2;
	if (rbx_audio_setup(ay8910_rate(&t.ay)) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		vs_exit();
		return -1;
	}
	vs_reset();
	return 0;
}

static int vs_state(void *ctx, int load)
{
	z80 z = s_z, zs = s_zs;
	int rc = 0;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "z80s", &zs, sizeof(zs));
	rc |= rbx_state_io(ctx, "vs", &t, (uint32_t)offsetof(struct vs_state, ay));
	rc |= rbx_state_io(ctx, "ay", &t.ay, (uint32_t)AY8910_STATE_END);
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

static int vs_save(void *ctx) { return vs_state(ctx, 0); }
static int vs_load(void *ctx) { return vs_state(ctx, 1); }
static int vs_supported(const char *machine) { return !strcmp(machine, "vastar"); }

const rbx_driver rbx_drv_vastar = { "Vastar", vs_init, vs_exit, vs_reset, vs_frame, vs_save, vs_load,
                                    vs_supported, vs_render };
