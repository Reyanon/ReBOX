/*  Sega Dottori Kun (Head On's mini game, a cabinet test board) and Dottori-Man Jr.
    Ported from MAME 0.289 src/mame/sega/dotrikun.cpp (BSD-3-Clause, copyright-holders: Takahiro Nogi, hap).
    One Z80 at 4 MHz, a 128 x 96 bitmap of 1 bit a pixel (shown 128 x 192: each row twice), two 3-bit colours (dots /
    back) from one register. The screen is 256 x 256 pixel clocks of 4 MHz; during the active part of a visible line
    (128 clocks) the CPU runs at 3/4 speed (the VRAM fetches stall it). IRQ 0 for 128 clocks from line 191, x 192.
    No sound hardware.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 128
#define VIS_H 192
#define LINES 256
#define FRAME_MHZ 61035          // (4 MHz / (256 x 256))
#define ACTIVE_CYC 96            // (the 128 active clocks at 3/4 speed)
#define REST_CYC 128

static uint8_t *s_rom;
static uint32_t s_rom_size;
static int s_port;
static z80 s_cpu;
static const uint8_t *s_map[256];

static struct {
	uint8_t vram[0x600], ram[0x200];
	uint8_t color;
	int irq;
	uint64_t tq;             // (the CPU's target cycle)
	uint64_t line_cyc;       // (the visible line's start, CPU cycles)
	int line, drawn;         // (the line being drawn, -1: none; its pixels drawn)
	uint8_t latch;           // (the VRAM byte fetched every 8 pixels)
	uint8_t state_end;
} b;

static uint8_t *s_fb;     // (the lines as the beam drew them: 128 x 192, calloc)
static uint8_t *s_snap;

// ---- the beam (MAME update_now at the VRAM and colour writes: the line drawn up to the beam's x) ----
static void update_to(int x)
{
	if (b.line < 0 || x <= b.drawn)
		return;
	if (x > VIS_W)
		x = VIS_W;
	const uint8_t *v = b.vram + (b.line >> 1) * 16;
	uint8_t *d = s_fb + b.line * VIS_W;
	const uint8_t fg = b.color & 7, bg = b.color >> 3;
	for (int i = b.drawn; i < x; i++) {
		if ((i & 7) == 0)
			b.latch = v[i >> 3];
		d[i] = (b.latch >> (~i & 7) & 1) ? fg : bg;
	}
	b.drawn = x;
}
static void update_now(void)
{
	if (b.line >= 0)
		update_to((int)((s_cpu.cyc - (unsigned long)b.line_cyc) * 4 / 3));
}

static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x8000 && a < 0x8600) return b.vram[a - 0x8000];
	if (a >= 0x8600 && a < 0x8800) return b.ram[a - 0x8600];
	return 0xff;
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8600) {
		update_now();
		b.vram[a - 0x8000] = v;
	} else if (a >= 0x8600 && a < 0x8800)
		b.ram[a - 0x8600] = v;
}
static uint8_t io_r(z80 *z, uint8_t p)
{
	(void)z; (void)p;
	return s_port >= 0 ? (uint8_t)rbx_port_read(s_port) : 0xff;
}
static void io_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z; (void)p;
	update_now();
	b.color = v & 0x3f;
}

static void dk_render(void)
{
	static const uint32_t rgb[8] = { 0x000000, 0xff0000, 0x00ff00, 0xffff00, 0x0000ff, 0xff00ff, 0x00ffff, 0xffffff };
	memcpy(rbx_video.palette, rgb, sizeof(rgb));
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *s = s_snap + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

static void cpu_setup(z80 *z)
{
	z->read_byte = cpu_r;
	z->write_byte = cpu_w;
	z->port_in = io_r;
	z->port_out = io_w;
	z->userdata = NULL;
	z->read_map = s_map;
}

static void run(unsigned long n)
{
	b.tq += n;
	if ((long)(s_cpu.cyc - (unsigned long)b.tq) < 0)
		z80_run(&s_cpu, (unsigned long)b.tq, &b.irq, 0);
}

static void dk_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (MAME's frame ends at the VBLANK start, line 192: the capture is there, within the loop's frame)
	for (int y = 0; y < LINES; y++) {
		if (y < VIS_H) {
			b.line = y;
			b.drawn = 0;
			b.line_cyc = b.tq;
			if (y == 0 && b.irq) {   // (the rest of the IRQ pulse: 128 clocks from line 191, x 192)
				run(48);
				b.irq = 0;
				run(ACTIVE_CYC - 48);
			} else
				run(ACTIVE_CYC);
			update_to(VIS_W);
			b.line = -1;
			if (y == VIS_H - 1) {
				run(64);
				b.irq = 1;
				s_cpu.int_data = 0xff;
				run(REST_CYC - 64);
				// (the frame's end: VBLANK)
				rbx_video_wait_idle();
				memcpy(s_snap, s_fb, VIS_W * VIS_H);
				rbx_video_frame_done();
			} else
				run(REST_CYC);
		} else
			run(REST_CYC + REST_CYC);
	}
}

static void dk_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	b.line = -1;
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	s_cpu.int_data = 0xff;
}

static int dk_supported(const char *machine) { return !strcmp(machine, "dotrikun"); }

static void dk_exit(void)
{
	rbx_video_wait_idle();
	free(s_fb);
	s_fb = NULL;
	free(s_snap);
	s_snap = NULL;
}

static int dk_init(const rbx_game *g)
{
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_fb = calloc(1, VIS_W * VIS_H);
	s_snap = calloc(1, VIS_W * VIS_H);
	if (!s_fb || !s_snap || rbx_audio_setup(48000) || rbx_video_setup(VIS_W, VIS_H, 8)) {
		rbx_fail("%s: out of memory", g->set);
		dk_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0x40; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map[p] = s_rom + p * 256;
	s_port = rbx_port_find("INPUTS");
	dk_reset();
	return 0;
}

static int dk_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "dotrikun", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
	}
	return rc ? -1 : 0;
}

static int dk_save(void *ctx) { return dk_state_io(ctx, 0); }
static int dk_load(void *ctx) { return dk_state_io(ctx, 1); }

const rbx_driver rbx_drv_dotrikun = { "Sega Dottori Kun", dk_init, dk_exit, dk_reset, dk_frame, dk_save, dk_load,
                                      dk_supported, dk_render, NULL };
