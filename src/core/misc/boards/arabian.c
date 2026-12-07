/*  Sun Electronics Arabian hardware: Arabian (and the Atari licence).
    Ported from MAME 0.289 src/mame/sunelectronics/arabian.cpp (license: BSD-3-Clause; copyright-holders: Dan Boris).
    A Z80 at 3 MHz (the vblank IRQ, HOLD), an AY-3-8910 at 1.5 MHz whose ports drive the video colour control and
    the custom MB8841 MCU's IRQ / reset lines; the MCU (2 MHz) reads the controls and writes them to the shared RAM.
    MAME runs them in 1/6000 s slices (maximum quantum), as here. The screen: a 256 x 256 byte bitmap of two 4 bpp
    planes (A: the moving objects, over B: the playfield), written directly 4 pixels at a time or by a DMA blitter
    from the graphics ROM; the colour (a 8192-entry palette from the plane bits and the AY port A) computed as MAME's
    resistor logic. 256 x 234 at 60 Hz, drawn at the vblank.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mb88xx/mb88xx.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3000000u
#define FRAME_CYC (CPU_HZ / 60)
#define QUANTUM 500                       // (1/6000 s)
#define MCU_DIV 9                         // Z80 cycles a MCU cycle (2 MHz / 6 against 3 MHz)
#define AY_DIV 4
#define VIS_Y0 11
#define VIS_H 234

static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint8_t *s_bitmap, *s_snap;        // 256 x 256 (calloc)
static uint8_t *s_gfx;                    // the graphics converted to a byte a pixel (0x10000, calloc)
static int s_port[8];
static z80 s_cpu;
static mb88 s_mcu;
static ay8910_t s_ay;
static int32_t s_mix[1024];

static struct arabian_state {
	uint8_t cram[0x800];                  // the custom CPU's RAM (shared)
	uint8_t blitter[8];
	uint8_t video_control, flip, snap_vc, snap_flip;
	uint8_t mcu_o, mcu_p, mcu_r[4];
	uint8_t mcu_reset;                    // (the /SRES line held)
	int irq;
	unsigned long t;                      // Z80 cycles since the reset
	unsigned long mcu_t;                  // MCU cycles run
	unsigned long cbase;                  // (the Z80 cycle count at the reset)
	uint8_t state_end;
} b;

// ---- the video ----
static void blit_area(uint8_t plane, uint16_t src, uint8_t x, uint8_t y, uint8_t sx, uint8_t sy)
{
	uint32_t o = (uint32_t)src * 4;
	for (int i = 0; i <= sx; i++, x = (uint8_t)(x + 4))
		for (int j = 0; j <= sy; j++) {
			const uint8_t p1 = s_gfx[o++ & 0xffff], p2 = s_gfx[o++ & 0xffff], p3 = s_gfx[o++ & 0xffff],
			              p4 = s_gfx[o++ & 0xffff];
			uint8_t *base = &s_bitmap[((y + j) & 0xff) * 256 + x];
			if (plane & 0x01) {
				if (p4 != 8) base[0] = (uint8_t)((base[0] & 0x0f) | (p4 << 4));
				if (p3 != 8) base[1] = (uint8_t)((base[1] & 0x0f) | (p3 << 4));
				if (p2 != 8) base[2] = (uint8_t)((base[2] & 0x0f) | (p2 << 4));
				if (p1 != 8) base[3] = (uint8_t)((base[3] & 0x0f) | (p1 << 4));
			}
			if (plane & 0x04) {
				if (p4 != 8) base[0] = (uint8_t)((base[0] & 0xf0) | p4);
				if (p3 != 8) base[1] = (uint8_t)((base[1] & 0xf0) | p3);
				if (p2 != 8) base[2] = (uint8_t)((base[2] & 0xf0) | p2);
				if (p1 != 8) base[3] = (uint8_t)((base[3] & 0xf0) | p1);
			}
		}
}

static void blitter_w(int o, uint8_t v)
{
	b.blitter[o] = v;
	if (o == 6)
		blit_area(b.blitter[0], (uint16_t)(b.blitter[1] | b.blitter[2] << 8), (uint8_t)(b.blitter[4] << 2),
		          b.blitter[3], b.blitter[6], b.blitter[5]);
}

static void videoram_w(uint16_t offset, uint8_t d)
{
	uint8_t *base = &s_bitmap[(offset & 0xff) * 256 + (uint8_t)((offset >> 8) << 2)];
	const uint8_t pl = b.blitter[0];
	static const uint8_t mk[4] = { 0x03, 0x0c, 0x30, 0xc0 };   // (plane bits 3, 2, 1, 0)
	for (int k = 0; k < 4; k++) {
		if (!(pl & (8 >> k)))
			continue;
		for (int p = 0; p < 4; p++) {
			const int v = ((d >> (4 + p)) & 1) << 1 | ((d >> p) & 1);
			base[p] = (uint8_t)((base[p] & ~mk[k]) | (v << (2 * k)));
		}
	}
}

static uint32_t color(int i)
{
	const int ena = (i >> 12) & 1, enb = (i >> 11) & 1;
	const int abhf = (~i >> 10) & 1, aghf = (~i >> 9) & 1, arhf = (~i >> 8) & 1;
	const int az = (i >> 7) & 1, ar = (i >> 6) & 1, ag = (i >> 5) & 1, ab = (i >> 4) & 1;
	const int bz = (i >> 3) & 1, br = (i >> 2) & 1, bg = (i >> 1) & 1, bb = i & 1;
	const int planea = (az | ar | ag | ab) & ena;
	const int rhi = planea ? ar : enb ? bz : 0;
	const int rlo = planea ? ((!arhf & az) ? 0 : ar) : enb ? br : 0;
	const int ghi = planea ? ag : enb ? bb : 0;
	const int glo = planea ? ((!aghf & az) ? 0 : ag) : enb ? bg : 0;
	const int bhi = ab, bbase = (!abhf & az) ? 0 : ab;
	// (MAME: (int)(153 * 192 / 255 + 0.5) = 115, 102 -> 77, 156 -> 117, 99 -> 75)
	const int r = rhi * 115 + rlo * 77 + ((rhi | rlo) ? 63 : 0);
	const int g = ghi * 117 + glo * 75 + ((ghi | glo) ? 63 : 0);
	const int bl = bhi * 192 + bbase * 63;
	return (uint32_t)(r << 16 | g << 8 | bl);
}

static void ar_render(void)
{
	const int base = (b.snap_vc >> 3) << 8;
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = color(base | i);
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int sy = y + VIS_Y0;
		if (!b.snap_flip) {
			const uint8_t *s = s_snap + sy * 256;
			for (int x = 0; x < 256; x++)
				d[x] = s[x];
		} else {
			const uint8_t *s = s_snap + (255 - sy) * 256;
			for (int x = 0; x < 256; x++)
				d[x] = s[255 - x];
		}
	}
}

// ---- the Z80 ----
static uint8_t port_r(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if ((a & 0xfe00) == 0xc000)
		return port_r(0);
	if ((a & 0xfe00) == 0xc200)
		return port_r(1);
	if ((a & 0xf000) == 0xd000)
		return b.cram[a & 0x7ff];
	if ((a & 0xf000) == 0xe000)
		return b.blitter[a & 7];
	return 0xff;
}
static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0xc000)
		videoram_w((uint16_t)(a & 0x3fff), v);
	else if ((a & 0xf000) == 0xd000)
		b.cram[a & 0x7ff] = v;
	else if ((a & 0xf000) == 0xe000)
		blitter_w(a & 7, v);
}
static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)p;
	const uint16_t a = z->mem_ptr;
	if ((a & 0xfe00) == 0xc800)
		ay8910_address_w(&s_ay, v);
	else if ((a & 0xfe00) == 0xca00)
		ay8910_data_w(&s_ay, v);
}

// ---- the AY ports ----
static void ay_pa_w(void *u, uint8_t v) { (void)u; b.video_control = v; }
static void ay_pb_w(void *u, uint8_t v)
{
	(void)u;
	mb88_set_irq(&s_mcu, (v & 0x20) ? 0 : 1);
	const uint8_t rs = (v & 0x10) ? 0 : 1;
	if (rs != b.mcu_reset) {
		b.mcu_reset = rs;
		mb88_reset(&s_mcu);
	}
}

// ---- the MCU ----
static uint8_t mcu_k(void *u)
{
	(void)u;
	uint8_t v = 0xf;
	if (~b.mcu_r[0] & 1)
		v = b.cram[((b.mcu_p & 7) << 8) | b.mcu_o];
	else {
		const uint8_t sel = (uint8_t)(((b.mcu_r[2] << 4) | b.mcu_r[1]) & 0x3f);
		for (int i = 0; i < 6; i++)
			if (~sel & (1 << i)) {
				v = port_r(2 + i);
				break;
			}
	}
	return v & 0x0f;
}
static void mcu_o(void *u, uint8_t v, uint8_t mask) { (void)u; (void)mask; b.mcu_o = v; }
static void mcu_p(void *u, uint8_t v) { (void)u; b.mcu_p = v & 0x0f; }
static uint8_t mcu_rr(void *u, int n)
{
	(void)u;
	return (uint8_t)(b.mcu_r[n & 3] | (n == 0 ? 4 : 0));
}
static void mcu_rw(void *u, int n, uint8_t v)
{
	(void)u;
	if (n == 0) {
		if (~v & 2)
			b.cram[((b.mcu_p & 7) << 8) | b.mcu_o] = (uint8_t)(0xf0 | b.mcu_r[3]);
		b.flip = v & 8;
	}
	b.mcu_r[n & 3] = v & 0x0f;
}

static void ar_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	const unsigned long fend = b.t + FRAME_CYC;
	while (b.t < fend) {
		unsigned long end = b.t + QUANTUM;
		if (end > fend)
			end = fend;
		z80_run(&s_cpu, b.cbase + end, &b.irq, 1);
		const unsigned long mt = end / MCU_DIV;
		if (b.mcu_reset)
			b.mcu_t = mt;
		else if (b.mcu_t < mt)
			b.mcu_t += (unsigned long)mb88_execute(&s_mcu, (int)(mt - b.mcu_t));
		const int n = ay8910_render(&s_ay, (uint32_t)(end - b.t) / 2, s_mix, 1024);
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);   // (ay8910_render adds to the buffer)
		b.t = end;
	}
	rbx_video_wait_idle();
	memcpy(s_snap, s_bitmap, 0x10000);
	b.snap_vc = b.video_control;
	b.snap_flip = b.flip;
	rbx_video_frame_done();
	b.irq = 1;   // (irq0_line_hold)
}

static void cpu_setup(void)
{
	s_cpu.read_byte = mem_r;
	s_cpu.write_byte = mem_w;
	s_cpu.port_in = io_in;
	s_cpu.port_out = io_out;
	s_cpu.userdata = NULL;
	s_cpu.op_rom = NULL;
	s_cpu.read_map = NULL;
}

static void mcu_setup(void)
{
	s_mcu.read_k = mcu_k;
	s_mcu.write_o = mcu_o;
	s_mcu.write_p = mcu_p;
	s_mcu.read_r = mcu_rr;
	s_mcu.write_r = mcu_rw;
	s_mcu.userdata = NULL;
}

static void ar_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_bitmap, 0, 0x10000);
	memset(s_snap, 0, 0x10000);
	z80_init(&s_cpu);
	cpu_setup();
	s_cpu.int_data = 0xff;
	b.cbase = s_cpu.cyc;
	const uint8_t *rom = s_mcu.rom;
	const uint32_t rs = s_mcu.rom_size;
	mb88_init(&s_mcu, MB88_MB8841);
	s_mcu.rom = rom;
	s_mcu.rom_size = rs;
	mcu_setup();
	mb88_reset(&s_mcu);
	ay8910_reset(&s_ay);
}

static int ar_supported(const char *machine) { return !strcmp(machine, "arabian"); }

static void ar_exit(void)
{
	rbx_video_wait_idle();
	free(s_bitmap);
	free(s_snap);
	free(s_gfx);
	s_bitmap = s_snap = s_gfx = NULL;
}

static int ar_init(const rbx_game *g)
{
	uint32_t gs = 0, ms = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *gfx = rbx_region("gfx1", &gs);
	const uint8_t *mrom = rbx_region("mcu", &ms);
	if (!s_rom || !gfx || gs < 0x8000 || !mrom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const char *const tags[8] = { "IN0", "DSW1", "COM0", "COM1", "COM2", "COM3", "COM4", "COM5" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(tags[i]);
	s_bitmap = calloc(1, 0x10000);
	s_snap = calloc(1, 0x10000);
	s_gfx = calloc(1, 0x10000);
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, CPU_HZ / 2, AY8910_LEGACY_OUTPUT, 128, AY_DIV, 0);   // (route 0.50)
	s_ay.port_a_write = ay_pa_w;
	s_ay.port_b_write = ay_pb_w;
	if (!s_bitmap || !s_snap || !s_gfx || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(256, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		ar_exit();
		return -1;
	}
	// (MAME video_start: the two halves' bits to a pixel a byte)
	for (int offs = 0; offs < 0x4000; offs++) {
		int v1 = gfx[offs], v2 = gfx[offs + 0x4000];
		for (int k = 0; k < 4; k++) {
			s_gfx[offs * 4 + 3 - k] = (uint8_t)((v1 & 0x01) | ((v1 & 0x10) >> 3) | ((v2 & 0x01) << 2) | ((v2 & 0x10) >> 1));
			v1 >>= 1;
			v2 >>= 1;
		}
	}
	mb88_init(&s_mcu, MB88_MB8841);
	s_mcu.rom = mrom;
	s_mcu.rom_size = ms;
	ar_reset();
	return 0;
}

static int ar_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "arabian", &b, (uint32_t)offsetof(struct arabian_state, state_end));
	rc |= rbx_state_io(ctx, "bitmap", s_bitmap, 0x10000);
	rc |= rbx_state_io(ctx, "snap", s_snap, 0x10000);
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	rc |= rbx_state_io(ctx, "mcu", (uint8_t *)&s_mcu + MB88_STATE_OFFSET, (uint32_t)MB88_STATE_SIZE);
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "cpu", &c, sizeof(c));
	if (!rc && load) {
		s_cpu = c;
		cpu_setup();
	}
	return rc ? -1 : 0;
}

static int ar_save(void *ctx) { return ar_state_io(ctx, 0); }
static int ar_load(void *ctx) { return ar_state_io(ctx, 1); }

const rbx_driver rbx_drv_arabian = { "Sun Electronics Arabian", ar_init, ar_exit, ar_reset, ar_frame, ar_save,
                                     ar_load, ar_supported, ar_render, NULL };
