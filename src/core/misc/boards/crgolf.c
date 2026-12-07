/*  Kitco / Nasco Crowns Golf hardware: Crowns Golf (4 sets), Champion Golf (bootleg), Crowns Golf in Hawaii.
    Ported from MAME 0.289 src/mame/nasco/crgolf.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    Two Z80s at 3.072 MHz (both the vblank IRQ, HOLD; the two sound latches NMI the other CPU), an AY-3-8910 at
    1.536 MHz (Hawaii: an MSM5205 at 384 kHz playing ROM samples by itself, 4-bit at 1/64). The screen: two 256 x 256
    3 bpp bitmaps (three planes of 0x2000 each, the CPU sees one at 0xa000 by an LS259 bit), A over B, 32 pens from a
    PROM. 256 x 240 (lines 8 - 247) of 256 x 256 at 60 Hz. Master's Golf (an undumped protection device) is left out.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5205.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3072000u
#define LINES 256
#define LINE_CYC 200                      // 3.072 MHz / 60 / 256
#define VIS_Y0 8
#define VIS_W 256
#define VIS_H 240
#define AY_DIV 4
#define VRAM_SIZE 0x6000

static int s_hawaii;
static uint8_t *s_rom, *s_data, *s_snd, *s_adpcm;
static uint32_t s_rom_size, s_data_size, s_snd_size, s_adpcm_size;
static uint8_t *s_vram;                   // two banks of VRAM_SIZE (calloc)
static uint8_t *s_vsnap;                  // the frame's copy for render
static uint32_t s_pens[32];
static int s_port[7], s_stick[2];
static z80 s_main, s_sub;
static const uint8_t *s_mmap[256], *s_smap[256];
static ay8910_t s_ay;
static msm5205_t s_msm;
static int32_t s_mix[1024];

static struct crgolf_state {
	uint8_t ram[0x2000], sram[0x800];
	uint8_t bank, latch;                  // (latch: the LS259's outputs)
	uint8_t snd_latch[2], pending[2];     // [0]: main to sound (NMIs the sound CPU), [1]: sound to main
	uint8_t port_select;
	uint8_t sample_count;
	uint16_t sample_offset;
	int main_irq, sub_irq;
	uint32_t msm_acc;
	unsigned long base;                   // MAME's scheduler: the time the timeslices start from (CPU cycles)
	unsigned long frame_end, snd_t;       // (the next vblank; the sound rendered up to)
	uint8_t wr_pending[2], wr_value[2];   // a latch write waiting for its synchronize (the writer's slice cut)
	uint8_t state_end;
} b;

static struct { uint8_t latch; } s_vlatch;

// ---- the memory maps ----
static void map_main(void)
{
	for (int p = 0; p < 0x40; p++)
		s_mmap[p] = (uint32_t)p << 8 < s_rom_size ? s_rom + (p << 8) : NULL;
	for (int p = 0x40; p < 0x60; p++)
		s_mmap[p] = b.ram + ((p - 0x40) << 8);
	const uint32_t bo = (uint32_t)(b.bank & 15) * 0x2000;
	for (int p = 0x60; p < 0x80; p++)
		s_mmap[p] = bo + 0x2000 <= s_data_size ? s_data + bo + ((p - 0x60) << 8) : NULL;
	for (int p = 0x80; p < 0xa0; p++)
		s_mmap[p] = NULL;
	uint8_t *v = s_vram + ((b.latch >> 5) & 1) * VRAM_SIZE;
	for (int p = 0xa0; p < 0x100; p++)
		s_mmap[p] = v + ((p - 0xa0) << 8);
}
static void map_sub(void)
{
	for (int p = 0; p < 0x80; p++)
		s_smap[p] = (uint32_t)p << 8 < s_snd_size ? s_snd + (p << 8) : NULL;
	for (int p = 0x80; p < 0x88; p++)
		s_smap[p] = b.sram + ((p - 0x80) << 8);
	for (int p = 0x88; p < 0x100; p++)
		s_smap[p] = NULL;
}

// a generic_latch_8 write: MAME synchronizes it (the writer's timeslice ends after the instruction, the latch is set
// once the other CPU has caught up with it); then the pending line's rising edge NMIs the other CPU
static void latch_w(int which, uint8_t v)
{
	b.wr_pending[which] = 1;
	b.wr_value[which] = v;
	z80_break = 1;
}
static void latch_sync(int which)
{
	if (!b.wr_pending[which])
		return;
	b.wr_pending[which] = 0;
	b.snd_latch[which] = b.wr_value[which];
	if (!b.pending[which]) {
		b.pending[which] = 1;
		z80_gen_nmi(which ? &s_main : &s_sub);
	}
}
static uint8_t latch_r(int which)
{
	if (b.pending[which]) {   // (the pending line's clear is a synced input line change: it ends the reader's slice)
		b.pending[which] = 0;
		z80_break = 1;
	}
	return b.snd_latch[which];
}

static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_mmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a == 0x8800)
		return latch_r(1);
	return 0xff;
}
static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x6000) {
		b.ram[a - 0x4000] = v;
	} else if (a >= 0xa000) {
		s_vram[((b.latch >> 5) & 1) * VRAM_SIZE + (a - 0xa000)] = v;
	} else if (a >= 0x8000 && a < 0x8008) {   // the LS259 (write_d0)
		const int q = a & 7;
		b.latch = (uint8_t)((b.latch & ~(1u << q)) | (unsigned)(v & 1) << q);
		if (q == 5)
			map_main();
	} else if (a == 0x8800) {
		latch_w(0, v);
	} else if (a == 0x9000) {
		b.bank = v & 15;
		map_main();
	}
}

static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
static uint8_t sub_r(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_smap[a >> 8];
	if (p)
		return p[a & 0xff];
	switch (a) {
	case 0xe000: return port_r(s_port[b.port_select]);
	case 0xe001: return (uint8_t)(((port_r(s_stick[0]) >> 4) | (port_r(s_stick[1]) & 0xf0)) ^ 0x88);
	case 0xe003: return latch_r(0);
	}
	return 0xff;
}
static void sub_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800) {
		b.sram[a - 0x8000] = v;
	} else if (a == 0xc000 || a == 0xc001) {
		ay8910_write(&s_ay, a & 1, v);
	} else if (a == 0xe000) {   // switch_input_select_w: the lowest clear bit of 0-6
		for (int i = 6; i >= 0; i--)
			if (!((v >> i) & 1))
				b.port_select = (uint8_t)i;
	} else if (a == 0xe003) {
		latch_w(1, v);
	} else if (s_hawaii && a >= 0xa000 && a <= 0xa003) {   // sample_w
		switch (a & 3) {
		case 0: msm5205_reset_w(&s_msm, 1); break;
		case 1: b.sample_count = v; break;
		case 2: b.sample_offset = (uint16_t)(v << 8); break;
		case 3: msm5205_reset_w(&s_msm, 0); break;
		}
	}
}
static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// Hawaii: the auto-sample player on the MSM5205's VCK
static void vck(void)
{
	if (b.sample_count == 0xff)
		return;
	const uint8_t d = s_adpcm[(uint32_t)(b.sample_offset >> 1) % s_adpcm_size];
	msm5205_data_w(&s_msm, (uint8_t)((d >> (4 * (~b.sample_offset & 1))) & 0x0f));
	b.sample_offset++;
	if (!(b.sample_offset & 0xff)) {
		b.sample_count--;
		if (b.sample_count == 0xff)
			msm5205_reset_w(&s_msm, 1);
	}
}

// ---- the video ----
static void cg_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	const uint8_t latch = s_vlatch.latch;
	const int flip = (latch >> 4) & 1, hi = ((latch >> 3) & 1) << 4;
	const int en_a = !((latch >> 7) & 1), en_b = !((latch >> 6) & 1);
	const uint8_t *va = s_vsnap, *vb = s_vsnap + VRAM_SIZE;
	for (int offs = 0; offs < 0x2000; offs++) {
		const int y = offs >> 5, x = (offs & 0x1f) << 3;
		const int sy = (flip ? 255 - y : y) - VIS_Y0;
		if ((unsigned)sy >= VIS_H)
			continue;
		uint16_t *d = rbx_video.bitmap + sy * rbx_video.pitch;
		const uint32_t a = en_a ? ((uint32_t)va[0x2000 | offs] | (uint32_t)va[offs] << 8 | (uint32_t)va[0x4000 | offs] << 16) : 0;
		const uint32_t bb = en_b ? ((uint32_t)vb[0x2000 | offs] | (uint32_t)vb[offs] << 8 | (uint32_t)vb[0x4000 | offs] << 16) : 0;
		for (int i = 0; i < 8; i++) {
			const int s = 7 - i;
			const int pa = ((a >> s) & 1) | ((a >> (8 + s)) & 1) << 1 | ((a >> (16 + s)) & 1) << 2;
			const int pb = ((bb >> s) & 1) | ((bb >> (8 + s)) & 1) << 1 | ((bb >> (16 + s)) & 1) << 2;
			const int c = (pa ? pa : (pb | 8)) | hi;
			d[flip ? 255 - (x + i) : x + i] = (uint16_t)c;
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_vsnap, s_vram, 2 * VRAM_SIZE);
	s_vlatch.latch = b.latch;
	rbx_video_frame_done();
}

// ---- the frame: from the vblank's start (MAME's time 0, its first vblank a frame later) to the next ----
// MAME's scheduler (schedule.cpp timeslice): slices of the 1/6000 s quantum from the base time, cut at the timers (the
// screen's line 0 and vblank end, the sound update at 50 Hz, the vblank) and by a latch write's synchronize; the main
// CPU first, then the sound CPU up to where the main one stopped
#define QUANTUM 512                       // 3.072 MHz / 6000
#define FRAME_CYC (LINES * LINE_CYC)
#define SND_UPDATE 61440                  // (the sound manager's 50 Hz timer)

static void sound_to(unsigned long t)
{
	const uint32_t rate = ay8910_rate(&s_ay);
	const uint32_t clocks = (uint32_t)(t - b.snd_t) / 2;
	b.snd_t += clocks * 2;
	const int n = ay8910_render(&s_ay, clocks, s_mix, 1024);
	for (int i = 0; i < n; i++) {
		int32_t v = s_mix[i];
		if (s_hawaii) {
			b.msm_acc += s_msm.clock;
			const uint32_t k = b.msm_acc / rate;
			b.msm_acc -= k * rate;
			msm5205_advance(&s_msm, k);
			v += msm5205_output(&s_msm) * 2;   // (route 1.0)
		}
		rbx_audio_put(v);
	}
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static unsigned long next_timer(unsigned long t)   // the first timer after t (at most the vblank)
{
	const unsigned long fs = b.frame_end - FRAME_CYC;
	unsigned long e = b.frame_end;
	const unsigned long l0 = fs + (LINES - 248) * LINE_CYC, ve = fs + 7680;   // (line 0; the vblank end, 2500 us)
	if (l0 > t && l0 < e) e = l0;
	if (ve > t && ve < e) e = ve;
	const unsigned long su = (t / SND_UPDATE + 1) * SND_UPDATE;
	if (su < e) e = su;
	return e;
}

static void cg_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	b.frame_end += FRAME_CYC;
	while ((long)(b.base - b.frame_end) < 0) {
		unsigned long target = b.base + QUANTUM;
		const unsigned long tm = next_timer(b.base);
		if ((long)(tm - target) < 0)
			target = tm;
		if ((long)(s_main.cyc - target) < 0) {
			z80_break = 0;
			z80_run(&s_main, target, &b.main_irq, 1);
			z80_break = 0;
			if ((long)(s_main.cyc - target) < 0)
				target = (long)(s_main.cyc - b.base) > 0 ? s_main.cyc : b.base;
		}
		if ((long)(s_sub.cyc - target) < 0) {
			z80_break = 0;
			z80_run(&s_sub, target, &b.sub_irq, 1);
			z80_break = 0;
			if ((long)(s_sub.cyc - target) < 0)
				target = (long)(s_sub.cyc - b.base) > 0 ? s_sub.cyc : b.base;
		}
		b.base = target;
		latch_sync(0);
		latch_sync(1);
		sound_to(b.base);
	}
	vblank_capture();
	b.main_irq = 1;   // (irq0_line_hold, both CPUs)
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
	s_main.read_map = s_mmap;
	s_sub.read_byte = sub_r;
	s_sub.write_byte = sub_w;
	s_sub.port_in = io_in;
	s_sub.port_out = io_out;
	s_sub.userdata = NULL;
	s_sub.op_rom = NULL;
	s_sub.read_map = s_smap;
}

static void cg_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_vram, 0, 2 * VRAM_SIZE);
	z80_init(&s_main);
	z80_init(&s_sub);
	cpu_setup();
	s_main.int_data = 0xff;
	s_sub.int_data = 0xff;
	map_main();
	map_sub();
	ay8910_reset(&s_ay);
	msm5205_reset(&s_msm);
}

static int cg_supported(const char *machine)
{
	return !strcmp(machine, "crgolf") || !strcmp(machine, "crgolfhi");
}

static void cg_exit(void)
{
	rbx_video_wait_idle();
	free(s_vram);
	free(s_vsnap);
	s_vram = s_vsnap = NULL;
}

static int cg_init(const rbx_game *g)
{
	s_hawaii = !strcmp(g->machine, "crgolfhi");
	uint32_t ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_data = rbx_region("maindata", &s_data_size);
	s_snd = rbx_region("audiocpu", &s_snd_size);
	const uint8_t *prom = rbx_region("proms", &ps);
	s_adpcm = s_hawaii ? rbx_region("adpcm", &s_adpcm_size) : NULL;
	if (!s_rom || !s_data || !s_snd || !prom || ps < 0x20 || (s_hawaii && (!s_adpcm || !s_adpcm_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int c = 0; c < 32; c++) {
		const uint8_t v = prom[c];
		const int r = 0x21 * (v & 1) + 0x47 * ((v >> 1) & 1) + 0x97 * ((v >> 2) & 1);
		const int gg = 0x21 * ((v >> 3) & 1) + 0x47 * ((v >> 4) & 1) + 0x97 * ((v >> 5) & 1);
		const int bl = 0x52 * ((v >> 6) & 1) + 0xad * ((v >> 7) & 1);
		s_pens[c] = (uint32_t)(r << 16 | gg << 8 | bl);
	}
	static const char *const tags[7] = { "IN0", "IN1", "P1", "P2", "DSW", "UNUSED0", "UNUSED1" };
	for (int i = 0; i < 7; i++)
		s_port[i] = rbx_port_find(tags[i]);
	s_stick[0] = rbx_port_find("STICK0");
	s_stick[1] = rbx_port_find("STICK1");
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, CPU_HZ / 2, AY8910_LEGACY_OUTPUT, 256, AY_DIV, 0);   // (route 1.0)
	msm5205_init(&s_msm, 384000, MSM5205_S64_4B, vck);
	s_vram = calloc(2, VRAM_SIZE);
	s_vsnap = calloc(2, VRAM_SIZE);
	if (!s_vram || !s_vsnap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS_W, VIS_H, 32)) {
		rbx_fail("%s: out of memory", g->set);
		cg_exit();
		return -1;
	}
	cg_reset();
	return 0;
}

static int cg_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "crgolf", &b, (uint32_t)offsetof(struct crgolf_state, state_end));
	rc |= rbx_state_io(ctx, "vram", s_vram, 2 * VRAM_SIZE);
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		s_main = m;
		s_sub = s;
		cpu_setup();
		map_main();
		map_sub();
	}
	return rc ? -1 : 0;
}

static int cg_save(void *ctx) { return cg_state_io(ctx, 0); }
static int cg_load(void *ctx) { return cg_state_io(ctx, 1); }

const rbx_driver rbx_drv_crgolf = { "Nasco Crowns Golf", cg_init, cg_exit, cg_reset, cg_frame, cg_save, cg_load,
                                    cg_supported, cg_render, NULL };
