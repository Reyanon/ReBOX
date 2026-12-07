/*  Early Z80 colour bitmap games: Konami's Kamikaze / Astro Invader (and bootlegs), Space King 2, Shoei's Space
    Intruder.
    Ported from MAME 0.289 src/mame/stern/astinvad.cpp (BSD-3-Clause, copyright-holders: Aaron Giles, Lee Taylor).
    A Z80 at 2 MHz; a 256 x 256 1 bpp bitmap (LSB first), coloured a 8 x 8 cell from a PROM (Space Intruder: a colour
    latch stored with each video RAM byte). Kamikaze / Space King 2: two 8255s (inputs; the sound and flip latches),
    the IRQ asserted 30 us at lines 128 and 0; Space Intruder: the vblank IRQ (HOLD), the coin on the NMI. Sound:
    MAME's samples (samples/invaders.zip, silent without, as MAME). 4.9152 MHz, 320 x 256 (Space Intruder: 256 x 256
    at 60 Hz).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../sound/samples.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 2000000u
#define LINES 256
#define SND_RATE 48000
#define NSAMP 10
#define NCH 6

enum { M_KAMIKAZE, M_SPCKING2, M_SPACEINT };
enum { SND_UFO, SND_SHOT, SND_BASEHIT, SND_INVADERHIT, SND_FLEET1, SND_FLEET2, SND_FLEET3, SND_FLEET4, SND_UFOHIT,
       SND_BONUS };
static int s_m;
static uint8_t *s_rom, *s_prom;
static uint32_t s_rom_size, s_prom_size;
static int s_in0, s_in1, s_in2, s_cab;
static int s_vis_y0, s_vis_h, s_vbl_start;   // (the visible lines, the line the frame starts at: the vblank's start)
static uint32_t s_line_q, s_fps_mhz;
static z80 s_cpu;
static i8255_t s_ppi[2];
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];

static struct ai_state {
	uint8_t ram[0x400], vram[0x2000], cram[0x2000];
	uint8_t sound_state[2], flip, red, player, color_latch, coin, mute;
	int irq;
	unsigned long irq_off;                 // (the cycle the IRQ is released at, 0: none)
	uint32_t smp_pos[NCH];
	uint8_t smp_on[NCH], smp_id[NCH], smp_loop[NCH];
	uint64_t snd_frac, tq;
	unsigned long fstart;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x2000], cram[0x2000];
	uint8_t flip, red, player;
} *s_snap;

// ---- the sound (the samples board) ----
static void smp_start(int ch, int id, int loop)
{
	b.smp_on[ch] = 1;
	b.smp_id[ch] = (uint8_t)id;
	b.smp_pos[ch] = 0;
	b.smp_loop[ch] = (uint8_t)loop;
}
static int32_t snd_step(void)
{
	int32_t out = 0;
	for (int c = 0; c < NCH; c++) {
		if (!b.smp_on[c])
			continue;
		const int id = b.smp_id[c];
		if (!s_samp[id] || !s_samp_len[id]) {
			b.smp_on[c] = 0;
			continue;
		}
		if (b.smp_pos[c] >= s_samp_len[id]) {
			if (!b.smp_loop[c]) {
				b.smp_on[c] = 0;
				continue;
			}
			b.smp_pos[c] = 0;
		}
		out += s_samp[id][b.smp_pos[c]++] / 2;   // (0.5)
	}
	return b.mute ? 0 : out;
}
static void sound1_w(uint8_t data)
{
	const int hi = data & ~b.sound_state[0];
	b.sound_state[0] = data;
	if (s_m == M_SPACEINT) {
		if (hi & 0x01) smp_start(1, SND_SHOT, 0);
		if (hi & 0x02) smp_start(2, SND_BASEHIT, 0);
		if (hi & 0x04) smp_start(4, SND_UFOHIT, 0);
		if (hi & 0x08) smp_start(0, SND_UFO, 1);
		if (!(data & 0x08)) b.smp_on[0] = 0;
		if (hi & 0x10) smp_start(5, SND_FLEET1, 0);
		if (hi & 0x20) smp_start(5, SND_FLEET2, 0);
		if (hi & 0x40) smp_start(5, SND_FLEET3, 0);
		if (hi & 0x80) smp_start(5, SND_FLEET4, 0);
		return;
	}
	if (hi & 0x01) smp_start(0, SND_UFO, 1);
	if (!(data & 0x01)) b.smp_on[0] = 0;
	if (hi & 0x02) smp_start(1, SND_SHOT, 0);
	if (hi & 0x04) smp_start(2, SND_BASEHIT, 0);
	if (hi & 0x08) smp_start(3, SND_INVADERHIT, 0);
	if (hi & 0x10) smp_start(2, SND_BONUS, 0);
	b.mute = !((data >> 5) & 1);   // (system_mute)
	if (s_m == M_SPCKING2)
		b.red = data & 0x04;
}
static uint8_t cab(void) { return s_cab >= 0 ? (uint8_t)rbx_port_read(s_cab) : 0; }
static void sound2_w(uint8_t data)
{
	const int hi = data & ~b.sound_state[1];
	b.sound_state[1] = data;
	if (s_m == M_SPACEINT) {
		b.mute = !((data >> 1) & 1);
		if (hi & 0x04) smp_start(3, SND_INVADERHIT, 0);
		b.flip = (cab() & data & 0x80) ? 0xff : 0x00;
		return;
	}
	if (s_m == M_SPCKING2) {
		if (hi & 0x01) smp_start(5, SND_FLEET1, 0);
		if (hi & 0x02) smp_start(5, SND_FLEET2, 0);
		if (hi & 0x04) smp_start(5, SND_FLEET3, 0);
		if (hi & 0x08) smp_start(5, SND_FLEET4, 0);
		if (hi & 0x10) smp_start(4, SND_UFOHIT, 0);
		b.flip = (cab() & data & 0x20) ? 0xff : 0x00;
		b.player = (data >> 5) & 1;
		return;
	}
	if (hi & 0x02) smp_start(5, SND_FLEET1, 0);
	if (hi & 0x10) smp_start(4, SND_UFOHIT, 0);
	b.flip = (cab() & data & 0x20) ? 0xff : 0x00;
	b.red = data & 0x01;
}

// ---- the CPU ----
static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static int vblank(void)   // (the first LINES - s_vis_h lines of the frame, at the CPU's time)
{
	const uint64_t pos = (uint64_t)(uint32_t)(s_cpu.cyc - b.fstart) << 16;
	return pos < (uint64_t)(LINES - s_vis_h) * s_line_q;
}
static uint8_t ppi_in_a(void *u) { (void)u; return port_r(s_in0); }
static uint8_t ppi_in_b(void *u) { (void)u; return port_r(s_in1); }
static uint8_t ppi_in_c(void *u) { (void)u; return (uint8_t)((port_r(s_in2) & ~1) | vblank()); }
static void ppi_out_a(void *u, uint8_t v) { (void)u; sound1_w(v); }
static void ppi_out_b(void *u, uint8_t v) { (void)u; sound2_w(v); }

static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_SPACEINT) {
		if (a < 0x2000) return a < s_rom_size ? s_rom[a] : 0;
		if (a < 0x2400) return b.ram[a & 0x3ff];
		if (a >= 0x4000 && a < 0x6000) return b.vram[a & 0x1fff];
		return 0;
	}
	a &= 0x3fff;
	if (a < 0x1c00) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x2000) return b.ram[a & 0x3ff];
	return b.vram[a & 0x1fff];
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_SPACEINT) {
		if (a >= 0x2000 && a < 0x2400) b.ram[a & 0x3ff] = v;
		else if (a >= 0x4000 && a < 0x6000) {   // videoram_w: the colour latch stored with the byte
			b.vram[a & 0x1fff] = v;
			b.cram[a & 0x1fff] = b.color_latch;
		}
		return;
	}
	a &= 0x3fff;
	if (a < 0x1c00) return;
	if (a < 0x2000) b.ram[a & 0x3ff] = v;
	else b.vram[a & 0x1fff] = v;
}
static uint8_t io_in(z80 *z, uint8_t p)
{
	(void)z;
	if (s_m == M_SPACEINT) {
		if (p == 0) return port_r(s_in0);
		if (p == 1) return port_r(s_in1);
		return 0xff;
	}
	uint8_t r = 0xff;
	if (!(p & 4)) r &= i8255_read(&s_ppi[0], p & 3);
	if (!(p & 8)) r &= i8255_read(&s_ppi[1], p & 3);
	return r;
}
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_m == M_SPACEINT) {
		if (p == 2) sound1_w(v);
		else if (p == 3) b.color_latch = v & 0x0f;
		else if (p == 4) sound2_w(v);
		return;
	}
	if (!(p & 4)) i8255_write(&s_ppi[0], p & 3, v);
	if (!(p & 8)) i8255_write(&s_ppi[1], p & 3, v);
}

// ---- the video (RBG_3BIT pens; 0 black) ----
static void plot_byte(int y, int x, uint8_t data, uint8_t color, uint8_t flip)
{
	y -= s_vis_y0;
	if ((unsigned)y >= (unsigned)s_vis_h)
		return;
	uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
	const int fx = flip & 7;
	for (int i = 0; i < 8; i++)
		d[x + (i ^ fx)] = (data >> i) & 1 ? color : 0;
}
static void ai_render(void)
{
	for (int i = 0; i < 8; i++)
		rbx_video.palette[i] = (uint32_t)((i & 1 ? 0xff0000 : 0) | (i & 4 ? 0x00ff00 : 0) | (i & 2 ? 0x0000ff : 0));
	const uint8_t flip = s_snap->flip;
	if (s_m == M_SPACEINT) {
		for (uint32_t offs = 0; offs < 0x2000; offs++) {
			uint8_t x, y;
			if (flip) {
				y = (uint8_t)offs;
				x = (uint8_t)((~offs >> 8) << 3);
			} else {
				y = (uint8_t)~offs;
				x = (uint8_t)((offs >> 8) << 3);
			}
			const uint32_t n = ((offs >> 5) & 0xf0) | s_snap->cram[offs];
			plot_byte(y, x, s_snap->vram[offs], (uint8_t)(n < s_prom_size ? s_prom[n] & 7 : 0), flip);
		}
		return;
	}
	const uint8_t yoffs = (uint8_t)((s_m == M_KAMIKAZE ? 32 : 0) & flip);
	for (int y = s_vis_y0; y < s_vis_y0 + s_vis_h; y++)
		for (int x = 0; x < 256; x += 8) {
			uint32_t ci = (uint32_t)((y & 0xf8) << 2 | x >> 3);
			int sh = flip ? 0 : 4;
			if (s_m == M_SPCKING2) {
				ci ^= flip ? 0x3ff : s_snap->player ? 0 : 0x3ff;
				sh = s_snap->player ? 4 : 0;
			}
			const uint8_t color = (uint8_t)((ci < s_prom_size ? s_prom[ci] : 0) >> sh);
			const uint32_t vi = (uint32_t)(((y ^ flip) + yoffs) << 5 | ((x ^ flip) >> 3)) & 0x1fff;
			plot_byte(y, x, s_snap->vram[vi], s_snap->red ? 1 : color & 7, flip);
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	s_snap->flip = b.flip;
	s_snap->red = b.red;
	s_snap->player = b.player;
	rbx_video_frame_done();
}

// ---- the frame (from the vblank's start) ----
static void run_to(uint64_t tq)
{
	const unsigned long end = (unsigned long)(tq >> 16);
	if (b.irq_off && (long)(end - b.irq_off) > 0) {   // (the IRQ released 30 us after it rose)
		z80_run(&s_cpu, b.irq_off, &b.irq, 0);
		b.irq = 0;
		b.irq_off = 0;
	}
	z80_run(&s_cpu, end, &b.irq, s_m == M_SPACEINT);
}
static void ai_frame(void)
{
	rbx_audio.frame_mhz = s_fps_mhz;
	if (s_m == M_SPACEINT) {   // the coin: the NMI on its press
		const uint8_t c = s_in2 >= 0 ? (uint8_t)(rbx_port_read(s_in2) & 1) : 0;
		if (c && !b.coin)
			z80_gen_nmi(&s_cpu);
		b.coin = c;
		b.irq = 1;   // (irq0_line_hold at the vblank)
	}
	b.fstart = (unsigned long)(b.tq >> 16);
	for (int line = 0; line < LINES; line++) {
		const int sl = (s_vbl_start + line) & 255;
		if (s_m != M_SPACEINT && (sl == 0 || sl == 128)) {   // int_gen: asserted for 30 us (60 cycles)
			b.irq = 1;
			b.irq_off = (unsigned long)(b.tq >> 16) + 60;
		}
		b.tq += s_line_q;
		run_to(b.tq);
		const int n = rbx_line_cycles(&b.snd_frac, SND_RATE, s_fps_mhz, LINES);
		for (int i = 0; i < n; i++)
			rbx_audio_put(snd_step());
	}
	vblank_capture();
}

static void cpu_setup(z80 *z)
{
	z->read_byte = cpu_r;
	z->write_byte = cpu_w;
	z->port_in = io_in;
	z->port_out = io_out;
	z->userdata = NULL;
	z->op_rom = NULL;
}
static void ppi_setup(void)
{
	s_ppi[0].in_pa = ppi_in_a;
	s_ppi[0].in_pb = ppi_in_b;
	s_ppi[0].in_pc = ppi_in_c;
	s_ppi[1].out_pa = ppi_out_a;
	s_ppi[1].out_pb = ppi_out_b;
}

static void ai_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	s_cpu.int_data = 0xff;
	memset(s_ppi, 0, sizeof(s_ppi));
	ppi_setup();
	for (int i = 0; i < 2; i++) {
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0xff;
		i8255_reset(&s_ppi[i]);
	}
}

static int ai_supported(const char *machine)
{
	return !strcmp(machine, "kamikaze") || !strcmp(machine, "spcking2") || !strcmp(machine, "spaceint");
}

static void ai_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_snap);
	s_snap = NULL;
}

static int ai_init(const rbx_game *g)
{
	static const char *const names[NSAMP] = { "0", "1", "2", "3", "4", "5", "6", "7", "8", "9" };
	s_m = !strcmp(g->machine, "spcking2") ? M_SPCKING2 : !strcmp(g->machine, "spaceint") ? M_SPACEINT : M_KAMIKAZE;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_prom = rbx_region("proms", &s_prom_size);
	if (!s_rom || !s_prom || !s_prom_size) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_m == M_SPACEINT) {   // (256 x 256 at 60 Hz, the visible lines 8 .. 247)
		s_vis_y0 = 8;
		s_vis_h = 240;
		s_vbl_start = 248;
		s_fps_mhz = 60000;
		s_line_q = (uint32_t)(((uint64_t)CPU_HZ << 16) / (60 * LINES));
	} else {   // (4.9152 MHz, 320 x 256: 60 Hz; kamikaze lines 32 .. 255, spcking2 16 .. 239)
		s_vis_y0 = s_m == M_SPCKING2 ? 16 : 32;
		s_vis_h = 224;
		s_vbl_start = s_m == M_SPCKING2 ? 240 : 0;
		s_fps_mhz = 60000;
		s_line_q = (uint32_t)(((uint64_t)CPU_HZ * 320 << 16) / 4915200);
	}
	s_in0 = rbx_port_find("IN0");
	s_in1 = rbx_port_find("IN1");
	s_in2 = rbx_port_find("IN2");
	s_cab = rbx_port_find("CABINET");
	{
		rbx_zip *z = rbx_samples_open("invaders");
		for (int i = 0; z && i < NSAMP; i++)
			s_samp[i] = rbx_sample_load(z, names[i], SND_RATE, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(SND_RATE) || rbx_video_setup(256, s_vis_h, 8)) {
		rbx_fail("%s: out of memory", g->set);
		ai_exit();
		return -1;
	}
	ai_reset();
	return 0;
}

static int ai_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "astinvad", &b, (uint32_t)offsetof(struct ai_state, state_end));
	for (int i = 0; i < 2; i++) {
		static const char *const n[2] = { "ppi0", "ppi1" };
		rc |= rbx_state_io(ctx, n[i], (uint8_t *)&s_ppi[i] + I8255_STATE_OFFSET, I8255_STATE_SIZE);
	}
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
	}
	return rc ? -1 : 0;
}

static int ai_save(void *ctx) { return ai_state_io(ctx, 0); }
static int ai_load(void *ctx) { return ai_state_io(ctx, 1); }

const rbx_driver rbx_drv_astinvad = { "Konami Kamikaze / Astro Invader", ai_init, ai_exit, ai_reset, ai_frame, ai_save,
                                      ai_load, ai_supported, ai_render, NULL };
