/*  Enter-Tech Tugboat / Noah's Ark / The Berenstain Bears in Bigpaw's Cave (Moppet Video, improved El Grande hardware).
    Ported from MAME 0.289 src/mame/misc/tugboat.cpp (BSD-3-Clause, copyright-holders: Ryan Holtz).
    A 6502 at 10 MHz / 8, two 6821 PIAs (the inputs through a select latch, the DIPs; PIA 1's IRQ B to both NMI and
    IRQ, its CB1 the vblank), an AY-3-8912 (0.5), two 32 x 32 tile layers of 8x8 1bpp / 3bpp planar tiles whose
    origins are the two HD46505s' start address registers (latched at the vblank start; at its end on noahsark),
    layer 1 fine x scroll and layer 2 fine y scroll clocked by the PIA outputs, the score column as MAME's kludge.
    240 x 232 of 320 x 264 at 5 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../machine/pia6821.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 1250000      // 10 MHz / 8
#define LINES 264
#define LINE_CYCLES 80         // 320 dots at 5 MHz = 80 CPU clocks
#define VIS_X0 8
#define VIS_Y0 8
#define VIS_W 240
#define VIS_H 232
#define VBSTART 240
#define AY_GAIN 128            // (0.5)
#define AY_DIV 4

static struct {
	uint8_t ram[0x100];
	uint8_t vram[0x1000];
	uint8_t regs[2][0x20], reglatch[2];
	uint16_t start[2];
	uint8_t control[2], fine_x, fine_y;
	uint8_t pad[2];
	int64_t cycles;
} S;

static m6502_t s_cpu;
static pia6821_t s_pia[2];
static ay8910_t s_ay;
static const uint8_t *s_rom, *s_gfx[4];
static uint32_t s_gfx_size[4];
static uint8_t *s_tiles[4];      // decoded 8x8 tiles, one byte per pixel
static int s_ntiles[4];
static uint32_t s_pal[256];
static int s_noahsark;
static int s_port_in[4], s_port_dsw;
static int32_t *s_mix;
static int s_mix_cap;
static uint16_t *s_fb;           // 256 x 256 (the tilemaps' pixels, the visible area cut from it)

// ---- I/O ----
static uint8_t input_r(void *ctx)
{
	(void)ctx;
	uint8_t d = 0xff;
	for (int i = 0; i < 4; i++)
		if (((S.control[1] >> (i ^ 7)) & 1) && s_port_in[i] >= 0)
			d &= (uint8_t)rbx_port_read(s_port_in[i]);
	return d;
}

static uint8_t dsw_r(void *ctx)
{
	(void)ctx;
	return s_port_dsw >= 0 ? (uint8_t)rbx_port_read(s_port_dsw) : 0xff;
}

static void control0_w(void *ctx, uint8_t data)
{
	(void)ctx;
	data = (uint8_t)~(data | (uint8_t)~s_pia[0].ddr_b);
	if (data & ~S.control[0] & 0x40)   // d6: clock layer 1 fine x scroll
		S.fine_x = (uint8_t)((S.fine_x + 1) & 7);
	if (data & 0x80)                   // d7: clear it
		S.fine_x = 0;
	S.control[0] = data;
}

static void control1_w(void *ctx, uint8_t data)
{
	(void)ctx;
	data = (uint8_t)~(data | (uint8_t)~s_pia[1].ddr_b);
	if (data & ~S.control[1] & 4)      // d2: clock layer 2 fine y scroll
		S.fine_y = (uint8_t)((S.fine_y + 1) & 7);
	if (data & 1)                      // d0: clear it
		S.fine_y = 0;
	S.control[1] = data;               // d4-d7: input select
}

static void pia1_irqb(void *ctx, int state)
{
	(void)ctx;
	m6502_set_nmi(&s_cpu, state);
	m6502_set_irq(&s_cpu, state);
}

static void vblank_w(void)
{
	for (int i = 0; i < 2; i++)   // latch the display start address
		S.start[i] = (uint16_t)(S.regs[i][0x0c] << 8 | S.regs[i][0x0d]);
}

static uint8_t mem_r(void *ctx, uint16_t a)
{
	(void)ctx;
	a &= 0x7fff;
	if ((a & 0xfffc) == 0x11e4)
		return pia6821_read(&s_pia[0], a & 3);
	if ((a & 0xfffc) == 0x11e8)
		return pia6821_read(&s_pia[1], a & 3);
	return 0;
}

static void mem_w(void *ctx, uint16_t a, uint8_t d)
{
	(void)ctx;
	a &= 0x7fff;
	if ((a & 0xfffe) == 0x1060)
		ay8910_write(&s_ay, a & 1, d);
	else if ((a & 0xfffe) == 0x10a0 || (a & 0xfffe) == 0x10c0) {   // hd46505_w<0> (0x10a0-1) / <1> (0x10c0-1)
		int n = (a & 0xfffe) == 0x10c0;
		if (a & 1)
			S.regs[n][S.reglatch[n]] = d;
		else
			S.reglatch[n] = d & 0x1f;
	} else if ((a & 0xfffc) == 0x11e4)
		pia6821_write(&s_pia[0], a & 3, d);
	else if ((a & 0xfffc) == 0x11e8)
		pia6821_write(&s_pia[1], a & 3, d);
	else if ((a & 0xfff0) == 0x18e0)   // score_w: to vram layer 1 column 29
		S.vram[0x91d + 32 * ((a & 0xf) ^ 8)] = (uint8_t)(~d & 0xf);
}

static void build_pages(void)
{
	for (int p = 0; p < 256; p++) {
		int m = p & 0x7f;
		s_cpu.rpage[p] = NULL;
		s_cpu.wpage[p] = NULL;
		if (m < 0x02) {
			s_cpu.rpage[p] = S.ram;
			s_cpu.wpage[p] = S.ram;
		} else if (m >= 0x20 && m < 0x30) {
			s_cpu.rpage[p] = S.vram + (m - 0x20) * 0x100;
			s_cpu.wpage[p] = S.vram + (m - 0x20) * 0x100;
		} else if (m >= 0x40)
			s_cpu.rpage[p] = s_rom + m * 0x100;
	}
}

// ---- video ----
static int decode(int i, int bpp)
{
	const uint8_t *g = s_gfx[i];
	uint32_t size = s_gfx_size[i];
	int n = (int)(size / (8u * (uint32_t)bpp));
	s_tiles[i] = (uint8_t *)malloc((size_t)n * 64);
	if (!s_tiles[i])
		return -1;
	s_ntiles[i] = n;
	uint32_t frac = size / (uint32_t)bpp;
	for (int t = 0; t < n; t++)
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				int v = 0;
				for (int b = 0; b < bpp; b++)   // planes: RGN_FRAC(2,3), (1,3), (0,3) for 3bpp, MSB first
					v = v << 1 | ((g[(uint32_t)(bpp - 1 - b) * frac + (uint32_t)t * 8 + (uint32_t)y] >> (7 - x)) & 1);
				s_tiles[i][t * 64 + y * 8 + x] = (uint8_t)v;
			}
	return 0;
}

static void draw_tilemap(int layer)
{
	uint16_t addr = (uint16_t)(layer * 0x800 + (S.start[layer] & 0x3ff));
	for (int y = 0; y < 32; y++)
		for (int x = 0; x < 32; x++) {
			int attr = S.vram[addr | 0x400];
			int code = ((attr & 1) << 8) | S.vram[addr];
			int color = (attr & 0x3c) >> 2;
			int rgn = layer * 2 + ((attr & 2) >> 1);
			int fx = 0, fy = 0, transpen = -1;
			if (layer == 1) {
				transpen = rgn == 2 ? 1 : 7;   // (depth - 1)
				if (x != 29)                   // the score panel column doesn't scroll
					fy = S.fine_y;
			} else
				fx = S.fine_x;
			addr = (uint16_t)((addr & 0x800) | ((addr + 1) & 0x3ff));
			if (code >= s_ntiles[rgn])
				code %= s_ntiles[rgn] ? s_ntiles[rgn] : 1;
			const uint8_t *t = s_tiles[rgn] + code * 64;
			const int base = (layer ? 0x00 : 0x80) + color * 8;
			const int sx = 8 * x + fx, sy = 8 * y - fy;
			for (int py = 0; py < 8; py++) {
				int yy = sy + py;
				if (yy < 0 || yy >= 256)
					continue;
				uint16_t *row = s_fb + yy * 256;
				for (int px = 0; px < 8; px++) {
					int xx = sx + px, v = t[py * 8 + px];
					if (xx >= 256 || v == transpen)
						continue;
					row[xx] = (uint16_t)((base + v) & 0xff);
				}
			}
		}
}

static void render(void)
{
	draw_tilemap(0);
	draw_tilemap(1);
	rbx_video_wait_idle();
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + (size_t)y * rbx_video.pitch, s_fb + (y + VIS_Y0) * 256 + VIS_X0, VIS_W * 2);
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = s_pal[i];
	rbx_video_frame_done();
}

// ---- machine ----
static void tb_exit(void);

static int tb_init(const rbx_game *g)
{
	uint32_t rs, ps;
	memset(&S, 0, sizeof(S));
	s_noahsark = !strcmp(g->machine, "noahsark");
	s_rom = rbx_region("maincpu", &rs);
	const uint8_t *prom = rbx_region("proms", &ps);
	static const char *const names[4] = { "gfx1", "gfx2", "gfx3", "gfx4" };
	for (int i = 0; i < 4; i++)
		s_gfx[i] = rbx_region(names[i], &s_gfx_size[i]);
	if (!s_rom || rs < 0x8000 || !prom || ps < 0x100 || !s_gfx[0] || !s_gfx[1] || !s_gfx[2] || !s_gfx[3]) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++) {   // tugboat_palette: four 1k resistors, bit 3 the brightness
		uint32_t brt = (prom[i] & 8) ? 0xff : 0x80;
		s_pal[i] = ((prom[i] & 1) ? brt << 16 : 0) | ((prom[i] & 2) ? brt << 8 : 0) | ((prom[i] & 4) ? brt : 0);
	}
	s_fb = (uint16_t *)calloc(256 * 256, sizeof(uint16_t));
	if (!s_fb || decode(0, 1) || decode(1, 3) || decode(2, 1) || decode(3, 3)) {
		rbx_fail("%s: out of memory", g->set);
		tb_exit();
		return -1;
	}
	static const char *const in[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++)
		s_port_in[i] = rbx_port_find(in[i]);
	s_port_dsw = rbx_port_find("DSW");

	ay8910_init(&s_ay, AY8910_TYPE_AY8910, CPU_CLOCK, AY8910_LEGACY_OUTPUT, AY_GAIN, AY_DIV, 0);
	uint32_t rate = ay8910_rate(&s_ay);
	s_mix_cap = (int)(rate / 200) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		tb_exit();
		return -1;
	}
	rbx_audio.frame_mhz = (uint32_t)(5000000ull * 1000u / (320u * LINES));

	pia6821_config(&s_pia[0]);
	s_pia[0].in_a_cb = input_r;
	s_pia[0].out_b_cb = control0_w;
	pia6821_config(&s_pia[1]);
	s_pia[1].in_a_cb = dsw_r;
	s_pia[1].out_b_cb = control1_w;
	s_pia[1].irqb_cb = pia1_irqb;

	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = mem_r;
	s_cpu.write = mem_w;
	build_pages();
	return 0;
}

static void tb_exit(void)
{
	for (int i = 0; i < 4; i++) {
		free(s_tiles[i]);
		s_tiles[i] = NULL;
		s_ntiles[i] = 0;
	}
	free(s_fb);
	s_fb = NULL;
	free(s_mix);
	s_mix = NULL;
	s_mix_cap = 0;
}

static void tb_reset(void)
{
	memset(&S, 0, sizeof(S));
	pia6821_reset(&s_pia[0]);
	pia6821_reset(&s_pia[1]);
	ay8910_reset(&s_ay);
	m6502_reset(&s_cpu);
	S.cycles = s_cpu.cycles;
	memset(s_fb, 0, 256 * 256 * sizeof(uint16_t));
}

static void tb_frame(void)
{
	for (int line = 0; line < LINES; line++) {
		if (line == VBSTART) {   // the screen update, then the vblank callbacks (MAME vblank_begin)
			render();
			pia6821_cb1_w(&s_pia[1], 1);
			if (!s_noahsark)
				vblank_w();
		} else if (line == VIS_Y0) {   // the vblank end
			pia6821_cb1_w(&s_pia[1], 0);
			if (s_noahsark)
				vblank_w();   // (noahsark: vblank_w inverted)
		}
		S.cycles += LINE_CYCLES;
		m6502_run_until(&s_cpu, S.cycles);
		int n = ay8910_render(&s_ay, LINE_CYCLES, s_mix, s_mix_cap);
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)(n > 0 ? n : 0));
	}
}

static int tb_state(void *ctx, int load)
{
	if (rbx_state_io(ctx, "tbS", &S, sizeof(S)) || rbx_state_io(ctx, "tbcpu", &s_cpu, offsetof(m6502_t, rpage)) ||
		rbx_state_io(ctx, "tbpia0", &s_pia[0], PIA6821_STATE_SIZE) ||
		rbx_state_io(ctx, "tbpia1", &s_pia[1], PIA6821_STATE_SIZE) ||
		rbx_state_io(ctx, "tbay", &s_ay, ay8910_state_size()))
		return -1;
	(void)load;
	return 0;
}
static int tb_save(void *ctx) { return tb_state(ctx, 0); }
static int tb_load(void *ctx) { return tb_state(ctx, 1); }
static int tb_supported(const char *machine) { return !strcmp(machine, "tugboat") || !strcmp(machine, "noahsark"); }

const rbx_driver rbx_drv_tugboat = { "Enter-Tech Tugboat", tb_init, tb_exit, tb_reset, tb_frame, tb_save, tb_load,
                                     tb_supported, NULL, NULL };
