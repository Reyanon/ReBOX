/*  Nichibutsu Seicross hardware (Frisky Tom, Radical Radial, Seicross, Sector Zone). Ported from MAME 0.289
    src/mame/nichibutsu/seicross.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    Z80 at 3.072 MHz (IRQ at vblank while AY port B bit 0 is set) and an NSC8105 MCU (a 6802 with scrambled opcodes;
    M6802 in friskytb / sectrzont) at 3.072 MHz / 4 sharing 2 KB of RAM and the main ROM; it reads the DIP switches
    (or keeps the settings in a battery RAM: the Frisky Tom sets), drives a 4-bit DAC and starts on the rising edge of
    AY port B bit 2. Every MCU access above 0x8000 takes one cycle more (MAME's read / write taps). A 32x32 layer of
    2 bpp 8x8 tiles with a scroll per column, 32 16x16 2 bpp sprites in two banks (drawn again 256 pixels left).
    Sound: AY-3-8910 at 1.536 MHz (0.25) + the DAC (0.12). Screen: 6.144 MHz pixel clock, 384 x 264, 256x224 visible.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cheat_cpu.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/m6800/m6800.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 3072000
#define MCU_CLOCK 768000         // (3.072 MHz, the 6802 divides by 4)
#define AY_CLOCK 1536000         // (2 per MCU cycle)
#define FRAME_MHZ 60606          // (6.144 MHz / (384 x 264))
#define LINES 264
#define VIS_W 256
#define VIS_H 224
#define VIS_Y 16
#define VBLANK_LINE 240
#define NPENS 64
#define MIX_CAP 4096

// ---- configuration ----
static uint8_t *s_rom, *s_prom;
static uint32_t s_rom_size;
static rbx_gfx s_gch, s_gspr;
static uint32_t s_pal[NPENS];
static int s_in0, s_in1, s_test, s_dsw[3], s_debug;
static int s_nvram;   // (the Frisky Tom sets: a battery RAM at 0x1000 in place of the DIP switches)
static z80 s_cpu;
static m6800_t s_mcu;
static ay8910_t s_ay;
static const uint8_t *s_map[256];
static int32_t s_mix[MIX_CAP];
static int s_mix_n;
static int32_t s_dac_level[16];

// ---- state ----
static struct {
	uint8_t ram[0x800];           // (shared: main 7800-7fff, MCU f800-ffff)
	uint8_t vram[0x400], cram[0x400], scroll[0x20], spr0[0x60], spr1[0x20];
	uint8_t iram[0x80];           // (the 6802's internal RAM)
	uint8_t nvram[0x100];
	uint8_t portb, irq_mask, mcu_halt, dac;
	int irq;
	unsigned long cpu_end;
	int64_t mcu_end, snd_pos;
	uint64_t cpu_frac, mcu_frac;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t vram[0x400], cram[0x400], scroll[0x20], spr0[0x60], spr1[0x20];
	uint8_t flip;
} *s_snap;

// ---- sound ----
static void snd_update(int64_t to)   // (MCU cycles)
{
	if (to <= t->snd_pos)
		return;
	const uint32_t clocks = (uint32_t)(to - t->snd_pos) * 2;
	t->snd_pos = to;
	int32_t *out = s_mix + s_mix_n;
	const int k = ay8910_render(&s_ay, clocks, out, MIX_CAP - s_mix_n);
	const int32_t d = s_dac_level[t->dac];
	for (int i = 0; i < k; i++)
		out[i] += d;
	s_mix_n += k;
}

// ---- the main CPU ----
static uint8_t cpu_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x7800) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x8000) return t->ram[a - 0x7800];
	if (a >= 0x8820 && a < 0x8880) return t->spr0[a - 0x8820];
	if (a >= 0x9000 && a < 0x9400) return t->vram[a - 0x9000];
	if (a >= 0x9800 && a < 0x9820) return t->scroll[a - 0x9800];
	if (a >= 0x9c00 && a < 0xa000) return t->cram[a - 0x9c00];
	if (a == 0xa000) return (uint8_t)rbx_port_read(s_in0);
	if (a == 0xa800) return (uint8_t)rbx_port_read(s_in1);
	if (a == 0xb000) return (uint8_t)rbx_port_read(s_test);
	return 0;
}
static void cpu_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x7800 && a < 0x8000) t->ram[a - 0x7800] = v;
	else if (a >= 0x8820 && a < 0x8880) t->spr0[a - 0x8820] = v;
	else if (a >= 0x9000 && a < 0x9400) t->vram[a - 0x9000] = v;
	else if (a >= 0x9800 && a < 0x9820) t->scroll[a - 0x9800] = v;
	else if (a >= 0x9880 && a < 0x98a0) t->spr1[a - 0x9880] = v;
	else if (a >= 0x9c00 && a < 0xa000) {   // colorram_w: a pair of rows
		const uint32_t o = (a - 0x9c00u) & 0x3df;
		t->cram[o] = v;
		t->cram[o + 0x20] = v;
	}
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	return (p & 0xf7) == 0x04 ? ay8910_data_r(&s_ay) : 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if ((p & 0xf6) == 0x00)
		ay8910_write(&s_ay, p & 1, v);
}

// ---- the MCU ----
static uint8_t mcu_read(void *u, uint16_t a)
{
	if (a >= 0x8000) {
		((m6800_t *)u)->cycles++;   // (mcu_mr_r)
		if (a < 0xf800) return (uint32_t)(a - 0x8000) < s_rom_size ? s_rom[a - 0x8000] : 0;
		return t->ram[a - 0xf800];
	}
	if (a < 0x80) return t->iram[a];
	if (s_nvram) {
		if (a >= 0x1000 && a < 0x1100) return t->nvram[a - 0x1000];
	} else {
		if (a == 0x1003) return (uint8_t)rbx_port_read(s_dsw[0]);
		if (a == 0x1005) return (uint8_t)rbx_port_read(s_dsw[1]);
		if (a == 0x1006) return (uint8_t)rbx_port_read(s_dsw[2]);
	}
	return 0;
}
static void mcu_write(void *u, uint16_t a, uint8_t v)
{
	if (a >= 0x8000) {
		((m6800_t *)u)->cycles++;   // (mcu_mr_w)
		if (a >= 0xf800)
			t->ram[a - 0xf800] = v;
		return;
	}
	if (a < 0x80)
		t->iram[a] = v;
	else if (a == 0x2000) {   // dac_w
		snd_update(s_mcu.cycles);
		t->dac = v >> 4;
	} else if (s_nvram && a >= 0x1000 && a < 0x1100)
		t->nvram[a - 0x1000] = v;
}
static void mcu_setup(void)
{
	m6800_init(&s_mcu);
	s_mcu.read = mcu_read;
	s_mcu.write = mcu_write;
	s_mcu.ctx = &s_mcu;
	s_mcu.nsc8105 = 1;
}

// ---- AY port B ----
static uint8_t portb_r(void *u)
{
	(void)u;
	return (uint8_t)((t->portb & 0x0f) | (s_debug >= 0 ? rbx_port_read(s_debug) & 0xf0 : 0));
}
static void portb_w(void *u, uint8_t data)
{
	(void)u;
	if (!(s_ay.regs[7] & 0x80))   // (set to input: MAME calls with mem_mask 0)
		return;
	t->irq_mask = data & 1;
	if (!(t->portb & 4) && (data & 4)) {   // the MCU's reset, then it runs
		const int64_t cyc = s_mcu.cycles;
		const uint8_t nsc = s_mcu.nsc8105;
		m6800_reset(&s_mcu);
		s_mcu.nsc8105 = nsc;
		s_mcu.cycles = cyc;
		t->mcu_halt = 0;
	}
	t->portb = data;
}

// ---- video ----
static void make_palette(void)
{
	for (int i = 0; i < NPENS; i++) {
		const uint8_t c = s_prom[i];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int b = 0x52 * ((c >> 6) & 1) + 0xad * ((c >> 7) & 1);
		s_pal[i] = (uint32_t)(r << 16 | g << 8 | b);
	}
}

static inline void put(int x, int y, uint16_t pen, int flip)   // (x, y in the 256x256 frame)
{
	if (flip) {
		x = 255 - x;
		y = 255 - y;
	}
	y -= VIS_Y;
	if ((unsigned)x < VIS_W && (unsigned)y < VIS_H)
		rbx_video.bitmap[y * rbx_video.pitch + x] = pen;
}

static void draw_sprite(int code, int color, int fx, int fy, int sx, int sy, int flip)
{
	const uint8_t *g = s_gspr.pix + rbx_wrap((uint32_t)code, s_gspr.count) * 256;
	for (int y = 0; y < 16; y++) {
		const uint8_t *row = g + (fy ? 15 - y : y) * 16;
		for (int x = 0; x < 16; x++) {
			const uint8_t c = row[fx ? 15 - x : x];
			if (c)
				put(sx + x, sy + y, (uint16_t)(color * 4 + c), flip);
		}
	}
}

static void sc_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	const int flip = s_snap->flip;
	for (int y = VIS_Y; y < VIS_Y + VIS_H; y++) {
		const int fy0 = flip ? 255 - y : y;
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y) * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int fx0 = flip ? 255 - x : x;
			const int col = fx0 >> 3;
			const int ty = (fy0 + s_snap->scroll[col]) & 0xff;
			const int idx = (ty >> 3) * 32 + col;
			const uint8_t cr = s_snap->cram[idx];
			const int code = s_snap->vram[idx] + ((cr & 0x10) << 4);
			const int ry = (cr & 0x80) ? 7 - (ty & 7) : (ty & 7);
			const int rx = (cr & 0x40) ? 7 - (fx0 & 7) : (fx0 & 7);
			const uint8_t c = s_gch.pix[rbx_wrap((uint32_t)code, s_gch.count) * 64 + ry * 8 + rx];
			d[x] = c ? (uint16_t)((cr & 0x0f) * 4 + c) : 0;
		}
	}
	for (int bank = 0; bank < 2; bank++) {
		const uint8_t *sr = bank ? s_snap->spr1 : s_snap->spr0;
		const int n = bank ? 0x20 : 0x60;
		for (int offs = n - 4; offs >= 0; offs -= 4) {
			const uint8_t *data = sr + offs;
			const int code = (data[0] & 0x3f) | ((data[1] & 0x10) << 2) | (bank ? 0 : 0x80);
			const int color = data[1] & 0x0f;
			const int fx = (data[0] >> 6) & 1, fy = (data[0] >> 7) & 1;
			const int sx = data[3], sy = 240 - data[2];
			draw_sprite(code, color, fx, fy, sx, sy, flip);
			draw_sprite(code, color, fx, fy, sx - 256, sy, flip);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	memcpy(s_snap->cram, t->cram, sizeof(t->cram));
	memcpy(s_snap->scroll, t->scroll, sizeof(t->scroll));
	memcpy(s_snap->spr0, t->spr0, sizeof(t->spr0));
	memcpy(s_snap->spr1, t->spr1, sizeof(t->spr1));
	s_snap->flip = (t->portb >> 1) & 1;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(void)
{
	z80_init(&s_cpu);
	s_cpu.read_byte = cpu_read;
	s_cpu.write_byte = cpu_write;
	s_cpu.port_in = z_in;
	s_cpu.port_out = z_out;
	s_cpu.read_map = s_map;
	s_cpu.int_data = 0xff;
}

static void sc_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	if (s_nvram) {   // nvram_init
		static const uint8_t init[32] = {
			0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1,
			0, 1, 0, 1, 0, 1, 0, 3, 0, 1, 0, 0, 0, 0, 0, 0,
		};
		memcpy(t->nvram, init, sizeof(init));
	}
	z_setup();
	const uint8_t nsc = s_mcu.nsc8105;
	mcu_setup();
	s_mcu.nsc8105 = nsc;
	m6800_reset(&s_mcu);
	t->mcu_halt = 1;   // (machine_reset: halted until port B bit 2 rises)
	ay8910_reset(&s_ay);
	s_mix_n = 0;
}

static void sc_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gch);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int sc_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!t || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		sc_exit();
		return -1;
	}
	uint32_t ps, gs;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_prom = rbx_region("proms", &ps);
	const uint8_t *gr = rbx_region("gfx", &gs);
	if (!s_rom || !s_prom || ps < NPENS || !gr || gs < 0x4000) {
		rbx_fail("%s: ROM regions missing", g->set);
		sc_exit();
		return -1;
	}
	static const uint32_t pl[2] = { 0, 4 };
	static const uint32_t xc[8] = { 0, 1, 2, 3, 8, 9, 10, 11 };
	static uint32_t yc[8], xs[16], ys[16];
	for (int i = 0; i < 8; i++)
		yc[i] = (uint32_t)i * 16;
	for (int i = 0; i < 16; i++) {
		xs[i] = (uint32_t)((i & 3) + ((i & 4) ? 8 : 0) + ((i & 8) ? 128 : 0));
		ys[i] = (uint32_t)((i & 7) * 16 + ((i & 8) ? 256 : 0));
	}
	const rbx_gfx_layout lc = { 8, 8, 2, pl, xc, yc, 16 * 8 }, ls = { 16, 16, 2, pl, xs, ys, 64 * 8 };
	if (rbx_gfx_decode(&s_gch, &lc, gr, 0x2000) || rbx_gfx_decode(&s_gspr, &ls, gr, 0x4000)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		sc_exit();
		return -1;
	}
	make_palette();
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 64, 4, 0);   // (0.25; 48 kHz)
	s_ay.port_b_read = portb_r;
	s_ay.port_b_write = portb_w;
	for (int v = 0; v < 16; v++)   // DAC_4BIT_R2R 0.12: -1 + 2 * v / 16
		s_dac_level[v] = (int32_t)((-1.0 + v / 8.0) * 0.12 * 32767.0);
	if (rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		sc_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0x78 && p * 256 + 256 <= s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	s_in0 = rbx_port_find("IN0");
	s_in1 = rbx_port_find("IN1");
	s_test = rbx_port_find("TEST");
	s_dsw[0] = rbx_port_find("DSW1");
	s_dsw[1] = rbx_port_find("DSW2");
	s_dsw[2] = rbx_port_find("DSW3");
	s_debug = rbx_port_find("DEBUG");
	s_nvram = !strcmp(g->machine, "nvram") || !strcmp(g->machine, "friskytb");
	rbx_cheat_prefer_cpu(&s_cpu);   // cheats target the main Z80, not the MCU, which is set up first
	mcu_setup();
	s_mcu.nsc8105 = strcmp(g->machine, "friskytb") && strcmp(g->machine, "sectznt");   // (those two: an M6802)
	sc_reset();
	return 0;
}

static void sc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();
			if (t->irq_mask)
				t->irq = 1;   // (HOLD_LINE)
		}
		t->cpu_end += (unsigned long)rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		while ((long)(s_cpu.cyc - t->cpu_end) < 0)
			z80_run(&s_cpu, t->cpu_end, &t->irq, 1);
		t->mcu_end += rbx_line_cycles(&t->mcu_frac, MCU_CLOCK, FRAME_MHZ, LINES);
		if (t->mcu_halt)
			s_mcu.cycles = t->mcu_end;
		else
			m6800_run_until(&s_mcu, t->mcu_end);
		snd_update(t->mcu_end);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static int sc_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "seicross", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "sc_cpu", &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = cpu_read;
		c.write_byte = cpu_write;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = s_map;
		c.op_rom = NULL;
		s_cpu = c;
	}
	rc |= rbx_state_io(ctx, "sc_mcu", &s_mcu, M6800_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sc_ay", &s_ay, ay8910_state_size());
	return rc ? -1 : 0;
}

static int sc_save(void *ctx) { return sc_state(ctx, 0); }
static int sc_load(void *ctx) { return sc_state(ctx, 1); }
static int sc_supported(const char *machine)
{
	return !strcmp(machine, "no_nvram") || !strcmp(machine, "nvram") || !strcmp(machine, "friskytb") ||
	       !strcmp(machine, "sectznt");
}

const rbx_driver rbx_drv_seicross = { "Nichibutsu Seicross", sc_init, sc_exit, sc_reset, sc_frame, sc_save, sc_load,
                                      sc_supported, sc_render, NULL };
