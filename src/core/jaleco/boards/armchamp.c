/*  Jaleco / Yuvo Arm Champs (Nasco X100 boardset). Ported from MAME 0.289 src/mame/jaleco/armchamp.cpp (BSD-3-Clause,
    copyright-holders: Phil Bennett).
    A Z80 at 6 MHz (IRQ 0 held at the vblank, NMI from the ADPCM feed), two 8255s (inputs, ROM / tile / palette banks,
    the arm's encoder), a YM2149 (the DIP switches on its ports) and an MSM5205 fed a byte at a time. One 64x32 tilemap
    of 8x8 tiles scrolled up 16 lines; a tile bank change redraws the lines up to the beam first (MAME update_partial,
    its rule that lines already drawn this frame are not drawn again kept).
    MAME: not working (the arm control is not understood).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5205.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK 6000000
#define AY_CLOCK 1500000
#define MSM_CLOCK 375000
#define LINES 256
#define VIS_Y0 16
#define VIS_Y1 207
#define VIS_H (VIS_Y1 - VIS_Y0 + 1)
#define FPS_MHZ 60000

typedef struct {
	z80 z;
	int irq;
} zcpu;

static uint8_t *s_rom, *s_gfx;
static uint32_t s_rom_size, s_gfx_size, s_ntiles;
static int s_port_dswin, s_port_dswout, s_port_in0, s_port_in1;
static char s_nv_path[256];
static ay8910_t s_ay;
static msm5205_t s_msm;
static i8255_t s_ppi[2];
static int32_t *s_mix;
static int s_mix_cap;
static uint16_t *s_fb;   // the tilemap drawn so far this frame (pens), 256 x 256

static struct armchamp_state {
	zcpu cpu;
	uint8_t nvram[0x800];
	uint8_t vram[0x1000];
	uint8_t palram[0x200];
	uint8_t io1, io2, io4, tile_latch, adpcm_byte, vclk_toggle;
	int32_t line;                // (the line running: MAME vpos)
	int32_t last_partial;        // MAME m_last_partial_scan
	int32_t arm;
	uint64_t cpu_frac, ay_frac, msm_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint16_t fb[VIS_H][256];
	uint8_t palram[0x200];
} *s_snap;

// ---- video ----
static void draw_lines(int y0, int y1)   // the tilemap (scan rows, scrolly -16) on screen lines y0..y1
{
	for (int y = y0; y <= y1; y++) {
		const int ty = (y - 16) & 255;
		const int row = ty >> 3, py = ty & 7;
		uint16_t *d = s_fb + y * 256;
		for (int col = 0; col < 32; col++) {
			const int idx = row * 64 + col;
			const uint8_t upper = b.vram[idx * 2 + 1];
			uint32_t code = (uint32_t)((upper & 7) << 8 | b.vram[idx * 2]);
			const uint16_t color = (uint16_t)((upper >> 4) & 15) << 4;
			if (upper & 8)
				code += (uint32_t)((b.io1 >> 3) & 15) * 0x800;
			const uint8_t *g = s_gfx + (code % s_ntiles) * 32 + py * 4;
			for (int x = 0; x < 4; x++) {
				d[col * 8 + x * 2] = (uint16_t)(color | (g[x] >> 4));
				d[col * 8 + x * 2 + 1] = (uint16_t)(color | (g[x] & 15));
			}
		}
	}
}

static void update_partial(int scanline)   // screen_device::update_partial
{
	if (scanline < b.last_partial)
		return;
	const int y0 = b.last_partial > VIS_Y0 ? b.last_partial : VIS_Y0;
	const int y1 = scanline < VIS_Y1 ? scanline : VIS_Y1;
	if (y0 <= y1)
		draw_lines(y0, y1);
	b.last_partial = scanline + 1;
}

static void frame_update(void)   // at the vblank: the rest of the screen, then the frame shown
{
	update_partial(VIS_Y1);
	rbx_video_wait_idle();
	memcpy(s_snap->fb, s_fb + VIS_Y0 * 256, sizeof(s_snap->fb));
	memcpy(s_snap->palram, b.palram, sizeof(b.palram));
	rbx_video_frame_done();
	b.last_partial = 0;
}

static void ac_render(void)
{
	for (int i = 0; i < 0x100; i++) {   // xRGB_555, little-endian words
		const int v = s_snap->palram[i * 2] | s_snap->palram[i * 2 + 1] << 8;
		const int r = (v >> 10) & 31, g = (v >> 5) & 31, bl = v & 31;
		rbx_video.palette[i] = (uint32_t)(((r << 3) | (r >> 2)) << 16 | ((g << 3) | (g >> 2)) << 8 | ((bl << 3) | (bl >> 2)));
	}
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->fb[y], 256 * sizeof(uint16_t));
}

// ---- the 8255s' ports ----
static uint8_t ppi0_pa(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_in0); }
static void io1_w(void *u, uint8_t data)
{
	(void)u;
	// .... ..xx ROM bank, .... .x.. palette / VRAM, .xxx x... tile ROM bank, x... .... speech ROM banking
	if ((b.io1 ^ data) & 0x78)
		update_partial(b.line);
	b.io1 = data;
}
static void io2_w(void *u, uint8_t data)
{
	(void)u;
	msm5205_reset_w(&s_msm, (data & 0x80) ? 0 : 1);
	b.io2 = data;
}
static void io4_w(void *u, uint8_t data) { (void)u; b.io4 = data; }
static uint8_t arm_r(void *u) { (void)u; return (uint8_t)(b.arm & 0xff); }
static uint8_t ppi1_pc(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_in1); }
static uint8_t ay_pa(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_dswin); }
static uint8_t ay_pb(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_dswout); }

static void msm_vck(void)   // msm5205_vck
{
	if (b.io2 & 0x80) {
		if (!b.vclk_toggle)
			msm5205_data_w(&s_msm, b.adpcm_byte >> 4);
		else {
			msm5205_data_w(&s_msm, b.adpcm_byte & 15);
			b.cpu.z.nmi_pending = 1;
		}
		b.vclk_toggle ^= 1;
	}
}

// ---- the Z80's buses ----
static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x6800 && a < 0x7000)
		return b.nvram[a & 0x7ff];
	if (a >= 0x8000) {   // the ROM bank: bitswap<3>(io1, 7, 1, 0)
		const uint32_t bank = (uint32_t)(((b.io1 >> 5) & 4) | (b.io1 & 3));
		const uint32_t o = 0x10000 + bank * 0x8000 + (a & 0x7fff);
		return o < s_rom_size ? s_rom[o] : 0;
	}
	return 0;
}
static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6800 && a < 0x7000)
		b.nvram[a & 0x7ff] = v;
	else if (a >= 0x7000 && a < 0x8000) {   // vram_w
		const uint32_t off = a & 0xfff;
		if (b.io1 & 4)
			b.palram[off & 0x1ff] = v;
		else if (off & 1)
			b.tile_latch = v;
		else {
			b.vram[off] = v;
			b.vram[off + 1] = b.tile_latch;
		}
	}
}
static uint8_t io_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x00: case 0x01: case 0x02: case 0x03: return i8255_read(&s_ppi[0], p & 3);
	case 0x04: case 0x05: case 0x06: case 0x07: return i8255_read(&s_ppi[1], p & 3);
	case 0x09: return ay8910_data_r(&s_ay);
	}
	return 0;
}
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x00: case 0x01: case 0x02: case 0x03: i8255_write(&s_ppi[0], p & 3, v); break;
	case 0x04: case 0x05: case 0x06: case 0x07: i8255_write(&s_ppi[1], p & 3, v); break;
	case 0x0a: ay8910_data_w(&s_ay, v); break;      // data_address_w: offset 0 data
	case 0x0b: ay8910_address_w(&s_ay, v); break;   // offset 1 address
	case 0x0c: b.adpcm_byte = v; break;
	}
}

static void cpu_run(int cycles)
{
	zcpu *c = &b.cpu;
	const unsigned long end = c->z.cyc + (unsigned long)cycles;
	while ((long)(c->z.cyc - end) < 0) {
		c->z.int_pending = c->irq ? 1 : 0;
		z80_step(&c->z);
		if (c->irq && !c->z.int_pending)
			c->irq = 0;
	}
}

static void cpu_hook(void)
{
	b.cpu.z.read_byte = rd;
	b.cpu.z.write_byte = wr;
	b.cpu.z.port_in = io_in;
	b.cpu.z.port_out = io_out;
	b.cpu.z.userdata = NULL;
}

// ---- frame ----
static void ac_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	{	// ARM: IPT_AD_STICK_X 0..255, key delta 2, no centring
		const int v = b.arm + rbx_analog_dpad(1, RBX_IPT_AD_STICK_X, 2);
		b.arm = v < 0 ? 0 : v > 0xff ? 0xff : v;
	}
	int n = 0;
	for (int line = 0; line < LINES; line++) {
		b.line = line;
		if (line == VIS_Y1 + 1) {   // the vblank (no vblank time): the screen, then IRQ 0
			frame_update();
			b.cpu.irq = 1;
		}
		cpu_run(rbx_line_cycles(&b.cpu_frac, CLOCK, FPS_MHZ, LINES));
		msm5205_advance(&s_msm, (uint32_t)rbx_line_cycles(&b.msm_frac, MSM_CLOCK, FPS_MHZ, LINES));
		const uint32_t ayc = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		const int k = ay8910_render(&s_ay, ayc, s_mix + n, s_mix_cap - n);
		const int32_t adpcm = msm5205_output(&s_msm);   // (route 1.0)
		for (int i = 0; i < k; i++)
			s_mix[n + i] += adpcm;
		n += k;
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_cap);
}

static void ac_reset(void)
{
	rbx_video_wait_idle();
	uint8_t nv[0x800];
	memcpy(nv, b.nvram, sizeof(nv));
	memset(&b, 0, sizeof(b));
	memcpy(b.nvram, nv, sizeof(nv));
	b.arm = 0x40;
	z80_init(&b.cpu.z);
	cpu_hook();
	b.cpu.z.int_data = 0xff;
	ay8910_reset(&s_ay);
	msm5205_reset(&s_msm);
	for (int i = 0; i < 2; i++)
		i8255_reset(&s_ppi[i]);
	memset(s_fb, 0, 256 * 256 * sizeof(uint16_t));
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_cap);
}

static int ac_supported(const char *machine) { return !strcmp(machine, "armchamp"); }

static void ac_exit(void)
{
	rbx_video_wait_idle();
	if (s_nv_path[0] && s_bp) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(b.nvram, 1, sizeof(b.nvram), f);
			fclose(f);
		}
	}
	s_nv_path[0] = 0;
	free(s_snap);
	s_snap = NULL;
	free(s_fb);
	s_fb = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int ac_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct armchamp_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx1", &s_gfx_size);
	if (!s_rom || !s_gfx || s_gfx_size < 32) {
		rbx_fail("%s: ROM regions missing", g->set);
		ac_exit();
		return -1;
	}
	s_ntiles = s_gfx_size / 32;
	s_port_dswin = rbx_port_find("DSW-IN");
	s_port_dswout = rbx_port_find("DSW-OUT");
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	memset(s_ppi, 0, sizeof(s_ppi));
	for (int i = 0; i < 2; i++)
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0xff;
	s_ppi[0].in_pa = ppi0_pa;
	s_ppi[0].out_pb = io1_w;
	s_ppi[0].out_pc = io2_w;
	s_ppi[0].tri_pc = 0;   // (tri_pc_callback set_constant(0))
	s_ppi[1].out_pa = io4_w;
	s_ppi[1].in_pb = arm_r;
	s_ppi[1].in_pc = ppi1_pc;
	// sound: YM2149 12 MHz / 8 (0.1), MSM5205 12 MHz / 32 S48 4-bit (1.0)
	ay8910_init(&s_ay, AY8910_TYPE_YM2149, AY_CLOCK, AY8910_LEGACY_OUTPUT, 26, 4, 0);
	s_ay.port_a_read = ay_pa;
	s_ay.port_b_read = ay_pb;
	msm5205_init(&s_msm, MSM_CLOCK, MSM5205_S48_4B, msm_vck);
	s_mix_cap = (int)(ay8910_rate(&s_ay) / 50) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_fb = (uint16_t *)calloc(256 * 256, sizeof(uint16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_fb || !s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(256, VIS_H, 0x100)) {
		rbx_fail("%s: out of memory", g->set);
		ac_exit();
		return -1;
	}
	memset(b.nvram, 0, sizeof(b.nvram));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(b.nvram, 1, sizeof(b.nvram), f) != sizeof(b.nvram))
					memset(b.nvram, 0, sizeof(b.nvram));
				fclose(f);
			}
		}
	}
	ac_reset();
	return 0;
}

static int ac_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "armchamp", &b, (uint32_t)offsetof(struct armchamp_state, state_end));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	for (int i = 0; i < 2; i++)
		rc |= rbx_state_io(ctx, i ? "ppi1" : "ppi0", (uint8_t *)&s_ppi[i] + I8255_STATE_OFFSET, I8255_STATE_SIZE);
	rc |= rbx_state_io(ctx, "fb", s_fb, 256 * 256 * sizeof(uint16_t));
	if (!rc && load)
		cpu_hook();
	return rc ? -1 : 0;
}
static int ac_save(void *ctx) { return ac_state(ctx, 0); }
static int ac_load(void *ctx) { return ac_state(ctx, 1); }

const rbx_driver rbx_drv_armchamp = { "Jaleco Arm Champs", ac_init, ac_exit, ac_reset, ac_frame, ac_save, ac_load,
                                      ac_supported, ac_render, NULL };
