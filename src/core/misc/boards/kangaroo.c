/*  Sun Electronics Kangaroo hardware: Funky Fish, Kangaroo (and its Atari / Loewen licences, the bootleg).
    Ported from MAME 0.289 src/mame/sunelectronics/kangaroo.cpp (BSD-3-Clause, copyright-holders: Ville Laitinen,
    Aaron Giles).
    Two Z80s at 2.5 MHz (both the vblank IRQ, HOLD; a sound latch), an AY-3-8910 at 1.25 MHz, Kangaroo's MB8841
    protection MCU at 2.5 MHz (its R3 bit 3 holds the main CPU's NMI; MAME's perfect quantum: here the CPUs a MCU
    cycle at a time). The screen: two 4 bpp bitmap layers of 256 x 256 written 4 pixels at a time through a plane
    mask, a DMA blitter from the graphics ROM, layer A scrolled, 8 colours (BGR 3-bit); each layer pixel two screen
    pixels (the second masked). 512 x 240 of 640 x 260 at 10 MHz, drawn a line at a time (MAME VIDEO_UPDATE_SCANLINE).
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

#define CPU_HZ 2500000u
#define LINES 260
#define LINE_CYC 160                      // 640 pixels at 10 MHz, the CPUs at a quarter
#define VBSTART 248
#define VIS_Y0 8
#define VIS_W 512
#define VIS_H 240
#define FPS_MHZ 60096                     // 10 MHz / (640 x 260)
#define MCU_DIV 6                         // (Z80 cycles a MCU cycle: 6 clocks of the same 2.5 MHz)
#define AY_DIV 4

enum { M_FNKYFISH, M_KANGAROO, M_KANGAROOB };
static int s_m;
static uint8_t *s_rom, *s_snd, *s_blit, *s_prot;
static uint32_t s_rom_size, s_snd_size, s_blit_size, s_prot_size;
static uint32_t *s_vram;                  // 256 x 64 words: 4 pixels of both layers (calloc)
static uint16_t *s_fb, *s_snap;           // the lines drawn so far / the frame for render (calloc)
static int s_port[4];
static z80 s_main, s_sub;
static mb88 s_mcu;
static ay8910_t s_ay;
static int32_t s_mix[1024];

static struct kangaroo_state {
	uint8_t ram[0x400], sram[0x400];
	uint8_t vctl[16];                     // the video control registers (0xe800-0xe80a)
	uint8_t snd_latch;
	uint8_t main_data, mcu_r[4];
	uint16_t protrom_address;
	int main_irq, sub_irq;
	int nmi_line;                         // (the MCU's R3 bit 3)
	unsigned long t;                      // the frame's time base (Z80 cycles)
	long mcu_t;                           // the MCU's cycles run (its time, in its cycles)
	uint8_t state_end;
} b;

// ---- the video RAM ----
static void vram_write(uint16_t offset, uint8_t data, uint8_t mask)
{
	uint32_t exp = 0;
	if (data & 0x01) exp |= 0x00000055;
	if (data & 0x10) exp |= 0x000000aa;
	if (data & 0x02) exp |= 0x00005500;
	if (data & 0x20) exp |= 0x0000aa00;
	if (data & 0x04) exp |= 0x00550000;
	if (data & 0x40) exp |= 0x00aa0000;
	if (data & 0x08) exp |= 0x55000000;
	if (data & 0x80) exp |= 0xaa000000;
	uint32_t lm = 0;
	if (mask & 0x08) lm |= 0x30303030;
	if (mask & 0x04) lm |= 0xc0c0c0c0;
	if (mask & 0x02) lm |= 0x03030303;
	if (mask & 0x01) lm |= 0x0c0c0c0c;
	s_vram[offset & 0x3fff] = (s_vram[offset & 0x3fff] & ~lm) | (exp & lm);
}

static void blitter_execute(void)
{
	const uint32_t half = s_blit_size / 2;
	uint16_t src = (uint16_t)(b.vctl[0] + 256 * b.vctl[1]);
	uint16_t dst = (uint16_t)(b.vctl[2] + 256 * b.vctl[3]);
	const uint8_t height = b.vctl[5], width = b.vctl[4];
	uint8_t mask = b.vctl[8];
	if (mask & 0x0c) mask |= 0x0c;
	if (mask & 0x03) mask |= 0x03;
	for (int y = 0; y <= height; y++, dst += 256)
		for (int x = 0; x <= width; x++) {
			const uint16_t ed = (uint16_t)((dst + x) & 0x3fff);
			const uint32_t es = src++ & (half - 1);
			vram_write(ed, s_blit[es], mask & 0x05);
			vram_write(ed, s_blit[half + es], mask & 0x0a);
		}
}

// one screen line (MAME's y, 8 - 247) with the current registers
static void draw_line(int y)
{
	uint16_t *d = s_fb + (y - VIS_Y0) * VIS_W;
	const uint8_t sy = b.vctl[6], sx = b.vctl[7];
	const uint8_t maska = (b.vctl[10] & 0x28) >> 3, maskb = b.vctl[10] & 0x07;
	const uint8_t xora = (b.vctl[9] & 0x20) ? 0xff : 0, xorb = (b.vctl[9] & 0x10) ? 0xff : 0;
	const int enaa = b.vctl[9] & 0x08, enab = b.vctl[9] & 0x04;
	const int pria = ~b.vctl[9] & 0x02, prib = ~b.vctl[9] & 0x01;
	const uint8_t eya = (uint8_t)(sy + (y ^ xora)), eyb = (uint8_t)(y ^ xorb);
	for (int x = 0; x < 256; x++) {
		const uint8_t exa = (uint8_t)(sx + (x ^ xora)), exb = (uint8_t)(x ^ xorb);
		uint8_t pa = (s_vram[eya + ((exa >> 2) << 8)] >> ((exa & 3) * 8)) & 0x0f;
		uint8_t pb = (s_vram[eyb + ((exb >> 2) << 8)] >> ((exb & 3) * 8 + 4)) & 0x0f;
		const int sa = enaa && (pria || pb == 0), sb = enab && (prib || pa == 0);
		uint8_t f = 0;
		if (sa) f |= pa;
		if (sb) f |= pb;
		d[2 * x] = f & 7;
		f = 0;
		if (sa) {
			if (!(pa & 0x08)) pa &= maska;
			f |= pa;
		}
		if (sb) {
			if (!(pb & 0x08)) pb &= maskb;
			f |= pb;
		}
		d[2 * x + 1] = f & 7;
	}
}

static void kg_render(void)
{
	for (int c = 0; c < 8; c++)   // (MAME 3bit_bgr: blue the low bit)
		rbx_video.palette[c] = ((c & 4) ? 0xff0000u : 0) | ((c & 2) ? 0x00ff00u : 0) | ((c & 1) ? 0x0000ffu : 0);
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap + y * VIS_W, VIS_W * sizeof(uint16_t));
}

// ---- the main CPU ----
static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0xc000 && a < 0xe000) {   // (the blitter ROM's bank: 0 when the plane mask has bits 0 / 2)
		const uint32_t o = ((b.vctl[8] & 0x05) ? 0 : 0x2000) + (a - 0xc000);
		return o < s_blit_size ? s_blit[o] : 0;
	}
	if (a >= 0xe000 && a < 0xe400)
		return b.ram[a & 0x3ff];
	switch (a & 0xff00) {
	case 0xe400: case 0xe500: case 0xe600: case 0xe700: return port_r(s_port[3]);
	case 0xec00: return port_r(s_port[0]);
	case 0xed00: return port_r(s_port[1]);
	case 0xee00: return port_r(s_port[2]);
	case 0xef00: if (s_m == M_KANGAROO) return b.mcu_r[0]; break;
	}
	return 0;
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0xc000) {
		vram_write((uint16_t)(a & 0x3fff), v, b.vctl[8]);
	} else if (a >= 0xc000 && a < 0xe000) {
		if (s_m == M_KANGAROOB)
			z80_gen_nmi(&s_main);   // (kangaroob_nmi_w: an NMI pulse)
	} else if (a >= 0xe000 && a < 0xe400) {
		b.ram[a & 0x3ff] = v;
	} else if ((a & 0xfc00) == 0xe800 && (a & 0x0f) <= 0x0a) {
		const int o = a & 0x0f;
		b.vctl[o] = v;
		if (o == 5)
			blitter_execute();
	} else if ((a & 0xff00) == 0xec00) {
		b.snd_latch = v;
	} else if ((a & 0xff00) == 0xef00 && s_m == M_KANGAROO) {
		b.main_data = v;
	}
}
static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU (the same map for memory and I/O) ----
static uint8_t snd_rd(uint16_t a)
{
	if (a < 0x1000)
		return a < s_snd_size ? s_snd[a] : 0;
	if ((a & 0xf000) == 0x4000)
		return b.sram[a & 0x3ff];
	if ((a & 0xf000) == 0x6000)
		return b.snd_latch;
	return 0xff;
}
static void snd_wr(uint16_t a, uint8_t v)
{
	if ((a & 0xf000) == 0x4000)
		b.sram[a & 0x3ff] = v;
	else if ((a & 0xf000) == 0x7000)
		ay8910_data_w(&s_ay, v);
	else if ((a & 0xf000) == 0x8000)
		ay8910_address_w(&s_ay, v);
}
static uint8_t sub_r(void *u, uint16_t a) { (void)u; return snd_rd(a); }
static void sub_w(void *u, uint16_t a, uint8_t v) { (void)u; snd_wr(a, v); }
static uint8_t sub_in(z80 *z, uint8_t p) { (void)p; return snd_rd(z->mem_ptr); }
static void sub_out(z80 *z, uint8_t p, uint8_t v) { (void)p; snd_wr(z->mem_ptr, v); }

// ---- the protection MCU ----
static uint8_t mcu_k(void *u)
{
	(void)u;
	uint8_t d = 0xf;
	if (b.mcu_r[2] & 1)
		d &= b.main_data;
	if (~b.mcu_r[3] & 1)
		d &= s_prot[b.protrom_address % s_prot_size];
	return d;
}
static void mcu_o(void *u, uint8_t v, uint8_t mask)
{
	(void)u;
	(void)mask;
	b.protrom_address = (uint16_t)((b.protrom_address & 0x100) | v);
}
static uint8_t mcu_rr(void *u, int n) { (void)u; return b.mcu_r[n & 3]; }
static void mcu_rw(void *u, int n, uint8_t v)
{
	(void)u;
	b.mcu_r[n & 3] = v;
	b.protrom_address = (uint16_t)((b.protrom_address & 0xff) | ((b.mcu_r[3] >> 1) & 1) << 8);
	const int nmi = (b.mcu_r[3] >> 3) & 1;
	if (nmi && !b.nmi_line)
		z80_gen_nmi(&s_main);   // (NMI: the line's rising edge)
	b.nmi_line = nmi;
}

// ---- the frame: from the vblank's start (MAME's time 0) ----
static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap, s_fb, (size_t)VIS_W * VIS_H * sizeof(uint16_t));
	rbx_video_frame_done();
}

static void kg_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int l = 0; l < LINES; l++) {
		const int y = (VBSTART + l) % LINES;
		if (y >= VIS_Y0 && y < VBSTART)
			draw_line(y);   // (MAME's scanline update at the line's start)
		const unsigned long end = b.t + LINE_CYC;
		if (s_m == M_KANGAROO) {   // (MAME's perfect quantum: the main CPU and the MCU a MCU cycle at a time)
			unsigned long t = b.t;
			while (t < end) {
				t += MCU_DIV;
				if (t > end)
					t = end;
				z80_run(&s_main, t, &b.main_irq, 1);
				const long mt = (long)(t / MCU_DIV);
				if (b.mcu_t < mt)
					b.mcu_t += mb88_execute(&s_mcu, (int)(mt - b.mcu_t));
			}
		} else
			z80_run(&s_main, end, &b.main_irq, 1);
		z80_run(&s_sub, end, &b.sub_irq, 1);
		b.t = end;
		const int n = ay8910_render(&s_ay, LINE_CYC / 2, s_mix, 1024);
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	}
	vblank_capture();
	b.main_irq = 1;   // (irq0_line_hold, both Z80s)
	b.sub_irq = 1;
}

static void cpu_setup(void)
{
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = io_in;
	s_main.port_out = io_out;
	s_main.userdata = NULL;
	s_main.op_rom = NULL;
	s_main.read_map = NULL;
	s_sub.read_byte = sub_r;
	s_sub.write_byte = sub_w;
	s_sub.port_in = sub_in;
	s_sub.port_out = sub_out;
	s_sub.userdata = NULL;
	s_sub.op_rom = NULL;
	s_sub.read_map = NULL;
}

static void mcu_setup(void)
{
	s_mcu.read_k = mcu_k;
	s_mcu.write_o = mcu_o;
	s_mcu.read_r = mcu_rr;
	s_mcu.write_r = mcu_rw;
	s_mcu.userdata = NULL;
}

static void kg_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_vram, 0, 0x4000 * sizeof(uint32_t));
	memset(s_fb, 0, (size_t)VIS_W * VIS_H * sizeof(uint16_t));
	z80_init(&s_main);
	z80_init(&s_sub);
	cpu_setup();
	s_main.int_data = 0xff;
	s_sub.int_data = 0xff;
	b.t = s_main.cyc;
	ay8910_reset(&s_ay);
	if (s_m == M_KANGAROO) {
		const uint8_t *rom = s_mcu.rom;
		const uint32_t rs = s_mcu.rom_size;
		mb88_init(&s_mcu, MB88_MB8841);
		s_mcu.rom = rom;
		s_mcu.rom_size = rs;
		mcu_setup();
		mb88_reset(&s_mcu);
	}
}

static int kg_supported(const char *machine)
{
	return !strcmp(machine, "fnkyfish") || !strcmp(machine, "kangaroo") || !strcmp(machine, "kangaroob");
}

static void kg_exit(void)
{
	rbx_video_wait_idle();
	free(s_vram);
	free(s_fb);
	free(s_snap);
	s_vram = NULL;
	s_fb = s_snap = NULL;
}

static int kg_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "kangaroo") ? M_KANGAROO : !strcmp(g->machine, "kangaroob") ? M_KANGAROOB : M_FNKYFISH;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_snd = rbx_region("audiocpu", &s_snd_size);
	s_blit = rbx_region("blitter", &s_blit_size);
	uint32_t ms = 0;
	const uint8_t *mrom = s_m == M_KANGAROO ? rbx_region("mcu", &ms) : NULL;
	s_prot = s_m == M_KANGAROO ? rbx_region("prot", &s_prot_size) : NULL;
	if (!s_rom || !s_snd || !s_blit || s_blit_size < 0x4000 ||
	    (s_m == M_KANGAROO && (!mrom || !s_prot || !s_prot_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const char *const tags[4] = { "IN0", "IN1", "IN2", "DSW0" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(tags[i]);
	if (s_m == M_KANGAROO) {
		mb88_init(&s_mcu, MB88_MB8841);
		s_mcu.rom = mrom;
		s_mcu.rom_size = ms;
	}
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, CPU_HZ / 2, AY8910_LEGACY_OUTPUT, 128, AY_DIV, 0);   // (route 0.50)
	s_vram = calloc(0x4000, sizeof(uint32_t));
	s_fb = calloc((size_t)VIS_W * VIS_H, sizeof(uint16_t));
	s_snap = calloc((size_t)VIS_W * VIS_H, sizeof(uint16_t));
	if (!s_vram || !s_fb || !s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS_W, VIS_H, 8)) {
		rbx_fail("%s: out of memory", g->set);
		kg_exit();
		return -1;
	}
	kg_reset();
	return 0;
}

static int kg_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "kangaroo", &b, (uint32_t)offsetof(struct kangaroo_state, state_end));
	rc |= rbx_state_io(ctx, "vram", s_vram, 0x4000 * sizeof(uint32_t));
	rc |= rbx_state_io(ctx, "fb", s_fb, (uint32_t)(VIS_W * VIS_H * sizeof(uint16_t)));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	if (s_m == M_KANGAROO)
		rc |= rbx_state_io(ctx, "mcu", (uint8_t *)&s_mcu + MB88_STATE_OFFSET, (uint32_t)MB88_STATE_SIZE);
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		s_main = m;
		s_sub = s;
		cpu_setup();
	}
	return rc ? -1 : 0;
}

static int kg_save(void *ctx) { return kg_state_io(ctx, 0); }
static int kg_load(void *ctx) { return kg_state_io(ctx, 1); }

const rbx_driver rbx_drv_kangaroo = { "Sun Electronics Kangaroo", kg_init, kg_exit, kg_reset, kg_frame, kg_save,
                                      kg_load, kg_supported, kg_render, NULL };
