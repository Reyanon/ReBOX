/*  SemiCom 68020 boards (Baryon, Cute Fighter, Rolling Crush, Gaia - The Last Choice of Earth, Dream World). Ported
    from MAME 0.289 src/mame/misc/dreamwld.cpp (BSD-3-Clause, copyright-holders: David Haywood).
    A 68EC020 at 16 MHz (IRQ 4 held at vblank), an 87C52 MCU at 16 MHz handing the game a data table through its ports
    (the main CPU waits 50 us at each request), two 1024 x 1024 (or 2048 x 512) layers of 16x16x4 tiles with line
    scroll, 512 sprites (1-8 x 1-8 tiles through a code lookup ROM, buffered at vblank), 4096 xRGB555 colours.
    One or two OKI M6295 at 1 MHz (each with a banked upper 64 KB). 308 x 224 at 57.793 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../sound/okim6295.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { M_BARYON, M_DREAMWLD, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "baryon", "dreamwld" };

#define CPU_CLOCK 16000000
#define FRAME_MHZ 57793
#define VIS_W 308
#define VIS_H 224
#define SPIN 800              // (spin_until_time 50 us: main CPU cycles)
#define OKI_DIV 2112          // (main CPU cycles a sample: 16 MHz / (1 MHz / 132))

static int s_m;
static uint8_t *s_rom, *s_mcu_rom, *s_spr_rom, *s_tile_rom, *s_lut, *s_oki_rom[2];
static uint32_t s_rom_size, s_spr_count, s_tile_count, s_lut_size, s_oki_size[2];
static int s_port_in, s_port_dsw;
static okim6295_t s_oki[2];
static mcs51_t s_mcu;
static int16_t *s_snd;
static int s_snd_cap;

static struct dw_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x20000 / 2];
	uint16_t spr[0x2000 / 2];
	uint16_t sprbuf[0x2000 / 2];
	uint16_t pal[0x2000 / 2];
	uint16_t vram[2][0x2000 / 2];
	uint16_t line[0x400 / 2];
	uint16_t vregs[0x1c00 / 2];
	uint8_t okibank[2];
	uint8_t p1, p2, latch, spinning;
	uint64_t t68, tmcu, spin_end, frame_end, frame_frac;
	uint64_t snd_t;          // samples made so far (sample n at n * OKI_DIV cycles)
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t vram[2][0x2000 / 2];
	uint16_t line[0x400 / 2];
	uint16_t pal[0x2000 / 2];
	uint16_t spr[0x1000 / 2];
	uint32_t vregs[6];
} *s_snap;

static int s_in_run;
static uint64_t now(void) { return b.t68 + (s_in_run ? (uint64_t)m68k_cycles_run() : 0); }

// ---- sound: the OKIs caught up to the main CPU's time at each access ----
static uint8_t oki_banked(void *user, uint32_t a)
{
	const int i = (int)(intptr_t)user;
	a &= 0x3ffff;
	if (a >= 0x30000)
		a = 0x30000 + (uint32_t)b.okibank[i] * 0x10000 + (a - 0x30000);
	return a < s_oki_size[i] ? s_oki_rom[i][a] : 0;
}

static int s_snd_n;
static void snd_update(uint64_t t)
{
	const uint64_t want = t / OKI_DIV;
	while (b.snd_t < want) {
		int32_t v = oki_sample(&s_oki[0]);
		if (s_m == M_DREAMWLD)
			v += oki_sample(&s_oki[1]);
		if (s_snd_n < s_snd_cap)
			s_snd[s_snd_n++] = (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
		b.snd_t++;
	}
}

// ---- the MCU ----
static uint8_t mcu_in(void *user, int port)
{
	(void)user;
	return port == 2 ? b.p2 : 0xff;
}

static void mcu_out(void *user, int port, uint8_t d)
{
	(void)user;
	if (port == 1)
		b.p1 = d;
	else if (port == 2) {
		if ((d & 2) && !(b.p2 & 2))   // (bit 1 raised after a byte is put on port 1)
			b.latch = b.p1;
		b.p2 = d;
	}
}

static void spin(void)   // (MAME spin_until_time(50 us): the main CPU stops for 50 us, the MCU runs on)
{
	b.spinning = 1;
	b.spin_end = now() + SPIN;
	m68k_end_timeslice();
}

// ---- the I/O at 0xc00000 (32-bit) ----
static uint32_t io_r(uint32_t a)   // a dword
{
	switch (a & 0x3c) {
	case 0x00: return rbx_port_read(s_port_in);
	case 0x04: {
		const uint32_t d = rbx_port_read(s_port_dsw) & 0xffff;
		return d << 16 | d;
	}
	case 0x18:
		snd_update(now());
		return (uint32_t)oki_read(&s_oki[0]) << 24 | 0x00ffffff;
	case 0x28:
		if (s_m == M_DREAMWLD) {
			snd_update(now());
			return (uint32_t)oki_read(&s_oki[1]) << 24 | 0x00ffffff;
		}
		break;
	case 0x30: {
		b.p2 &= 0xf7;   // (bit 3 cleared: data taken)
		const uint32_t d = (uint32_t)b.latch << 24;
		spin();
		return d;
	}
	}
	return 0xffffffffu;
}

static void io_w(uint32_t a, uint32_t v, uint32_t mask)
{
	switch (a & 0x3c) {
	case 0x0c:
		if (mask & 0xff) {
			snd_update(now());
			b.okibank[0] = v & 3;
		}
		break;
	case 0x18:
		if (mask & 0xff000000u) {
			snd_update(now());
			oki_write(&s_oki[0], (uint8_t)(v >> 24));
		}
		break;
	case 0x28:
		if (s_m == M_DREAMWLD && (mask & 0xff000000u)) {
			snd_update(now());
			oki_write(&s_oki[1], (uint8_t)(v >> 24));
		}
		break;
	case 0x2c:
		if (s_m == M_DREAMWLD && (mask & 0xff)) {
			snd_update(now());
			b.okibank[1] = v & 3;
		}
		break;
	case 0x20:
		b.p2 &= 0xfb;   // (bit 2 cleared: data asked for)
		spin();
		break;
	}
}

static int is_io(uint32_t a) { return (a & 0xffffc0) == 0xc00000; }

static uint32_t r32(uint32_t a)
{
	a &= 0xffffff;
	if (is_io(a)) {
		if (!(a & 3))
			return io_r(a);
		const uint32_t s = (a & 3) * 8;   // (misaligned: two dwords' bytes)
		return io_r(a & ~3u) << s | (io_r((a & ~3u) + 4) >> (32 - s));
	}
	return 0xffffffffu;
}
static uint16_t r16(uint32_t a)
{
	a &= 0xffffff;
	if (is_io(a)) {
		const uint32_t d = io_r(a & ~3u);
		return (uint16_t)((a & 2) ? d : d >> 16);
	}
	return 0xffff;
}
static uint8_t r8(uint32_t a)
{
	a &= 0xffffff;
	if (is_io(a))
		return (uint8_t)(io_r(a & ~3u) >> ((3 - (a & 3)) * 8));
	return 0xff;
}
static void w32(uint32_t a, uint32_t v)
{
	a &= 0xffffff;
	if (is_io(a) && !(a & 3))
		io_w(a, v, 0xffffffffu);
}
static void w16(uint32_t a, uint16_t v)
{
	a &= 0xffffff;
	if (is_io(a)) {
		const int sh = (a & 2) ? 0 : 16;
		io_w(a & ~3u, (uint32_t)v << sh, 0xffffu << sh);
	}
}
static void w8(uint32_t a, uint8_t v)
{
	a &= 0xffffff;
	if (is_io(a)) {
		const int sh = (3 - (a & 3)) * 8;
		io_w(a & ~3u, (uint32_t)v << sh, 0xffu << sh);
	}
}

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.read32 = r32;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus.write32 = w32;
	m68k_bus_map(0x000000, 0x1fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x400000, 0x401fff, b.spr, sizeof(b.spr), 1, 1);
	m68k_bus_map(0x600000, 0x601fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x800000, 0x801fff, b.vram[0], sizeof(b.vram[0]), 1, 1);
	m68k_bus_map(0x802000, 0x803fff, b.vram[1], sizeof(b.vram[1]), 1, 1);
	m68k_bus_map(0x804000, 0x8043ff, b.line, sizeof(b.line), 1, 1);
	m68k_bus_map(0x804400, 0x805fff, b.vregs, sizeof(b.vregs), 1, 1);
	m68k_bus_map(0xfe0000, 0xffffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- video ----
static void draw_layer(int l, uint16_t *bm, int pitch)
{
	const uint32_t *vr = s_snap->vregs;
	const uint32_t scrolly = vr[l * 2] + 32, scrollx = vr[l * 2 + 1] + (l ? 2 : 0), ctrl = vr[4 + l];
	const int bank = (ctrl >> 6) & 1, size = (ctrl >> 10) & 1;
	const int wmask = size ? 2047 : 1023, hmask = size ? 511 : 1023, cols = size ? 128 : 64;
	const int lines = (ctrl & 0x300) != 0, trs = (ctrl & 0x200) >> 7;
	const uint16_t *vram = s_snap->vram[l], *lb = s_snap->line + l * 0x100;
	const int opaque = l == 0;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (int)((uint32_t)y + scrolly) & hmask;
		uint32_t sx = scrollx;
		if (lines)
			sx += lb[((y + 32) & 0xff) >> trs];
		const uint16_t *row = vram + (ty >> 4) * cols;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W;) {
			const int tx = (int)((uint32_t)x + sx) & wmask;
			const uint16_t t = row[tx >> 4];
			const uint32_t code = rbx_wrap((uint32_t)(t & 0x1fff) | (uint32_t)bank << 13, s_tile_count);
			const uint16_t cb = (uint16_t)(0x800 + ((l * 0x40) + (t >> 13)) * 16);
			const uint8_t *p = s_tile_rom + code * 128 + (ty & 15) * 8;
			int n = 16 - (tx & 15);
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0, px = tx & 15; i < n; i++, px++) {
				const uint8_t pix = (uint8_t)((px & 1) ? p[px >> 1] & 15 : p[px >> 1] >> 4);
				if (pix || opaque)
					d[x + i] = (uint16_t)(cb + pix);
			}
			x += n;
		}
	}
}

static void draw_tile(uint32_t code, uint16_t cb, int flipx, int flipy, int sx, int sy, uint16_t *bm, int pitch)
{
	if (sx <= -16 || sx >= VIS_W || sy <= -16 || sy >= VIS_H)
		return;
	const uint8_t *src = s_spr_rom + rbx_wrap(code, s_spr_count) * 128;
	for (int yy = 0; yy < 16; yy++) {
		const int y = sy + yy;
		if (y < 0 || y >= VIS_H)
			continue;
		const uint8_t *p = src + (flipy ? 15 - yy : yy) * 8;
		uint16_t *d = bm + y * pitch;
		for (int xx = 0; xx < 16; xx++) {
			const int x = sx + xx;
			if (x < 0 || x >= VIS_W)
				continue;
			const int px = flipx ? 15 - xx : xx;
			const uint8_t pix = (uint8_t)((px & 1) ? p[px >> 1] & 15 : p[px >> 1] >> 4);
			if (pix)
				d[x] = (uint16_t)(cb + pix);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	const uint16_t *s = s_snap->spr;
	for (int i = 0; i < 0x1000 / 8; i++, s += 4) {
		const uint32_t s0 = (uint32_t)s[0] << 16 | s[1], s1 = (uint32_t)s[2] << 16 | s[3];
		int xpos = (int)(s0 & 0x1ff), ypos = (int)((s0 >> 16) & 0x1ff);
		int xsize = (int)((s0 >> 9) & 7), ysize = (int)((s0 >> 25) & 7);
		uint32_t tileno = s1 & 0x1ffff;
		const uint16_t cb = (uint16_t)(((s1 >> 24) & 0x3f) * 16);
		const int xflip = (s1 >> 30) & 1, yflip = (s1 >> 31) & 1;
		int xinc = 16, yinc = 16;
		xpos = (xpos + 4) & 0x1ff;
		if (xflip) {
			xinc = -16;
			xpos += 16 * xsize;
		}
		if (yflip) {
			yinc = -16;
			ypos += 16 * ysize;
		}
		ysize++;
		xsize++;
		xpos -= 16;
		for (int yct = 0; yct < ysize; yct++)
			for (int xct = 0; xct < xsize; xct++) {
				const uint32_t li = (tileno & 0x1ffff) * 2;
				const uint32_t code = li + 1 < s_lut_size ? (uint32_t)(s_lut[li] | s_lut[li + 1] << 8) : 0;   // (MAME as_u16: host order)
				const int x = xpos + xct * xinc, y = ypos + yct * yinc;
				draw_tile(code, cb, xflip, yflip, x, y, bm, pitch);
				draw_tile(code, cb, xflip, yflip, x - 0x200, y, bm, pitch);
				draw_tile(code, cb, xflip, yflip, x - 0x200, y - 0x200, bm, pitch);
				draw_tile(code, cb, xflip, yflip, x, y - 0x200, bm, pitch);
				tileno++;
			}
	}
}

static void dw_render(void)
{
	for (int i = 0; i < 0x1000; i++) {   // xRGB555
		const uint32_t c = s_snap->pal[i];
		const uint32_t r = (c >> 10) & 31, g = (c >> 5) & 31, bl = c & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	draw_layer(0, bm, pitch);
	draw_layer(1, bm, pitch);
	draw_sprites(bm, pitch);
}

static void vblank(void)   // (MAME: the screen drawn, then the sprite buffer copied, IRQ 4 held)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->line, b.line, sizeof(b.line));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->spr, b.sprbuf, sizeof(s_snap->spr));
	for (int i = 0; i < 6; i++)
		s_snap->vregs[i] = (uint32_t)b.vregs[i * 2] << 16 | b.vregs[i * 2 + 1];
	rbx_video_frame_done();
	memcpy(b.sprbuf, b.spr, sizeof(b.spr));
	m68k_bus_hold_irq(4);
}

// ---- frame: the main CPU and the MCU as MAME's scheduler runs them (the main CPU first to each event, the MCU after
// it to where it stopped; the 50 us spins are events) ----
static void run_to(uint64_t end)
{
	while (b.t68 < end || b.tmcu + 12 <= end) {
		uint64_t tgt = end;
		if (b.spinning && b.spin_end < tgt)
			tgt = b.spin_end;
		if (!b.spinning) {
			if (b.t68 < tgt) {
				s_in_run = 1;
				const int ran = m68k_execute((int)(tgt - b.t68));
				s_in_run = 0;
				b.t68 += (uint64_t)ran;
				if (b.spinning && b.t68 < tgt)
					tgt = b.t68;
			}
		} else if (b.t68 < tgt)
			b.t68 = tgt;   // (spinning: cycles eaten)
		if (b.tmcu + 12 <= tgt) {
			const int n = (int)((tgt - b.tmcu) / 12);
			b.tmcu += (uint64_t)mcs51_execute(&s_mcu, n) * 12;
		}
		if (b.spinning && b.spin_end <= tgt)
			b.spinning = 0;
		if (tgt >= end && b.t68 >= end)
			break;
	}
}

static void dw_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// the frame ends at vblank (line 224 of 256; the first frame from line 0)
	const uint32_t first = b.frame_end == 0 && b.frame_frac == 0;
	b.frame_end += (uint64_t)rbx_line_cycles(&b.frame_frac, first ? CPU_CLOCK / 256 * 224 : CPU_CLOCK, FRAME_MHZ, 1);
	run_to(b.frame_end);
	snd_update(b.frame_end);
	for (int i = 0; i < s_snd_n; i++)
		rbx_audio_put(s_snd[i]);
	s_snd_n = 0;
	vblank();
}

static void dw_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	mcs51_reset(&s_mcu);
	oki_reset(&s_oki[0]);
	oki_reset(&s_oki[1]);
	s_snd_n = 0;
	s_in_run = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return i;
	return -1;
}
static int dw_supported(const char *machine) { return machine_of(machine) >= 0; }

static void dw_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	free(s_snap);
	s_snap = NULL;
	free(s_snd);
	s_snd = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int dw_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct dw_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t mcu_size = 0, spr_size = 0, tile_size = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_mcu_rom = rbx_region("mcu", &mcu_size);
	s_spr_rom = rbx_region("gfx1", &spr_size);
	s_tile_rom = rbx_region("gfx2", &tile_size);
	s_lut = rbx_region("spritelut", &s_lut_size);
	s_oki_rom[0] = rbx_region("oki1", &s_oki_size[0]);
	s_oki_rom[1] = s_m == M_DREAMWLD ? rbx_region("oki2", &s_oki_size[1]) : NULL;
	if (!s_rom || !s_mcu_rom || !s_spr_rom || !s_tile_rom || !s_lut || !s_oki_rom[0] ||
	    (s_m == M_DREAMWLD && !s_oki_rom[1])) {
		rbx_fail("%s: ROM regions missing", g->set);
		dw_exit();
		return -1;
	}
	s_spr_count = spr_size / 128;
	s_tile_count = tile_size / 128;
	m68k_bus_swap16(s_rom, s_rom_size);
	s_port_in = rbx_port_find("INPUTS");
	s_port_dsw = rbx_port_find("DSW");
	memset(s_oki, 0, sizeof(s_oki));
	for (int i = 0; i < 2; i++) {
		oki_init(&s_oki[i], 1000000, 0, s_oki_rom[i] ? s_oki_rom[i] : s_oki_rom[0], s_oki_size[i] ? s_oki_size[i] : 1, 256);
		s_oki[i].read = oki_banked;
		s_oki[i].user = (void *)(intptr_t)i;
	}
	s_snd_cap = 1000000 / 132 / 50 + 64;
	s_snd = (int16_t *)calloc((size_t)s_snd_cap, sizeof(int16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snd || !s_snap || rbx_audio_setup(1000000 / 132) || rbx_video_setup(VIS_W, VIS_H, 0x1000)) {
		rbx_fail("%s: out of memory", g->set);
		dw_exit();
		return -1;
	}
	mcs51_init(&s_mcu, s_mcu_rom, mcu_size);
	s_mcu.is_8052 = 1;
	s_mcu.port_in = mcu_in;
	s_mcu.port_out = mcu_out;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_set_mame_timing(1 | 4);   // (MAME 68020 times: no shift count clocks; baryon's boot checksum loop)
	dw_reset();
	return 0;
}

static int dw_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "dreamwld", &b, (uint32_t)offsetof(struct dw_state, state_end));
	rc |= rbx_state_io(ctx, "mcu", &s_mcu.st, sizeof(s_mcu.st));
	rc |= rbx_state_io(ctx, "mcu2", &s_mcu.st2, sizeof(s_mcu.st2));
	rc |= rbx_state_io(ctx, "oki", &s_oki[0], (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_state_io(ctx, "oki2", &s_oki[1], (uint32_t)offsetof(okim6295_t, rom));
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int dw_save(void *ctx) { return dw_state(ctx, 0); }
static int dw_load(void *ctx) { return dw_state(ctx, 1); }

const rbx_driver rbx_drv_dreamwld = { "SemiCom 68020", dw_init, dw_exit, dw_reset, dw_frame, dw_save, dw_load,
                                      dw_supported, dw_render, NULL };
