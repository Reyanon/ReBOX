/*  Sun Electronics Shanghai hardware (Shanghai, Shanghai II, Black Touch II). Ported from MAME 0.289
    src/mame/sunelectronics/shanghai.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria).
    A V30 at 8 MHz (IRQ with vector 0x80 every second vblank, held until taken), an HD63484 ACRTC drawing into 512 KB
    of its own (misc/video/hd63484.c) at 57 Hz, a YM2203 at 4 MHz (its ports: the DIP switches). Shanghai's palette is
    fixed (BBGGGRRR), Shanghai II's in RAM (xBGR 444).
    Not done: Kyuukyoku no Othello (its Seibu sound board with a YM2203 and the Seibu ADPCM).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/nec/nec.h"
#include "../../sound/rbx_ym.h"
#include "../video/hd63484.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 8000000
#define YM_CLOCK 4000000
#define FRAME_MHZ 57000
#define MAX_W 512
#define MAX_H 320
#define STRIDE 512                // (words a captured line: 16 bits a pixel at most)

enum { M_SHANGHAI, M_SHANGHA2, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "shanghai", "shangha2" };

struct sh_state {
	uint8_t ram[0x4000];
	uint8_t pal[0x200];          // (Shanghai II)
	int64_t cpu_end, frame_start;
	uint64_t cyc_frac, ym_frac;
	uint32_t frame;
	int32_t lines, vbl, line;
	uint8_t irq;
	uint8_t state_end;
};
static struct sh_state *s_p;
#define t (*s_p)

struct sh_snap {
	uint32_t pal[256];
	int32_t w, h, nw, bpp;
	uint8_t shown[MAX_H];
	uint16_t words[MAX_H * STRIDE];
};
static struct sh_snap *s_snap;

static int s_m;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static nec_t s_cpu;
static hd63484_t s_crtc;
static uint16_t *s_vram;
static int s_port[5];   // P1 P2 SYSTEM DSW1 DSW2
static uint32_t s_pal[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

// ---- the screen's raster line (MAME screen vpos: counted from the vblank's start)
static int vpos(void)
{
	const int64_t d = nec_now(&s_cpu) - t.frame_start;
	return (int)((t.vbl + (int)(d * FRAME_MHZ * t.lines / ((int64_t)CPU_CLOCK * 1000))) % t.lines);
}

// ---- main CPU
static void pal_update(int i)
{
	const uint16_t v = (uint16_t)(t.pal[i * 2] | t.pal[i * 2 + 1] << 8);
	const int r = v & 0xf, g = (v >> 4) & 0xf, b = (v >> 8) & 0xf;
	s_pal[i] = (uint32_t)(r * 0x11) << 16 | (uint32_t)(g * 0x11) << 8 | (uint32_t)(b * 0x11);
}
static uint8_t m_read8(uint32_t a)
{
	(void)a;
	return 0;   // (unmapped)
}
static uint16_t m_read16(uint32_t a)
{
	(void)a;
	return 0;
}
static void m_write8(uint32_t a, uint8_t v)
{
	if (s_m == M_SHANGHA2 && a >= 0x4000 && a < 0x4200) {
		t.pal[a - 0x4000] = v;
		pal_update((int)(a - 0x4000) >> 1);
	}
}
static void m_write16(uint32_t a, uint16_t v)
{
	if (s_m == M_SHANGHA2 && a >= 0x4000 && a < 0x4200) {
		t.pal[a - 0x4000] = (uint8_t)v;
		t.pal[a - 0x4000 + 1] = (uint8_t)(v >> 8);
		pal_update((int)(a - 0x4000) >> 1);
	}
}

// the I/O ports, as 16-bit words (MAME's 16-bit bus: a byte access is the word's lane)
static uint16_t io_r16(uint32_t p)
{
	p &= 0xfffe;
	if (s_m == M_SHANGHAI) {
		if (p < 0x04)
			return hd63484_read16(&s_crtc, (int)(p >> 1));
		if (p >= 0x20 && p < 0x24)
			return rbx_ym_read(0, (p >> 1) & 1);
		if (p == 0x40) return (uint16_t)rbx_port_read(s_port[0]);
		if (p == 0x44) return (uint16_t)rbx_port_read(s_port[1]);
		if (p == 0x48) return (uint16_t)rbx_port_read(s_port[2]);
	} else {
		if (p == 0x00) return (uint16_t)rbx_port_read(s_port[0]);
		if (p == 0x10) return (uint16_t)rbx_port_read(s_port[1]);
		if (p == 0x20) return (uint16_t)rbx_port_read(s_port[2]);
		if (p >= 0x30 && p < 0x34)
			return hd63484_read16(&s_crtc, (int)((p - 0x30) >> 1));
		if (p >= 0x40 && p < 0x44)
			return rbx_ym_read(0, (p >> 1) & 1);
	}
	return 0;
}
static void io_w16(uint32_t p, uint16_t v, uint16_t mask)
{
	p &= 0xfffe;
	if (s_m == M_SHANGHAI) {
		if (p < 0x04)
			hd63484_write16(&s_crtc, (int)(p >> 1), v);
		else if (p >= 0x20 && p < 0x24) {
			if (mask & 0x00ff)
				rbx_ym_write(0, (p >> 1) & 1, (uint8_t)v);
		}
	} else {
		if (p >= 0x30 && p < 0x34)
			hd63484_write16(&s_crtc, (int)((p - 0x30) >> 1), v);
		else if (p >= 0x40 && p < 0x44) {
			if (mask & 0x00ff)
				rbx_ym_write(0, (p >> 1) & 1, (uint8_t)v);
		}
	}
	// (0x4c / 0x50: the coin counters)
}
static uint8_t m_in8(uint32_t p)
{
	const uint16_t v = io_r16(p);
	return (uint8_t)(p & 1 ? v >> 8 : v);
}
static uint16_t m_in16(uint32_t p) { return io_r16(p); }
static void m_out8(uint32_t p, uint8_t v)
{
	if (p & 1)
		io_w16(p, (uint16_t)(v << 8), 0xff00);
	else
		io_w16(p, v, 0x00ff);
}
static void m_out16(uint32_t p, uint16_t v) { io_w16(p, v, 0xffff); }

static int irq_ack(void)
{
	nec_set_input(&s_cpu, NEC_LINE_IRQ, 0);   // (HOLD_LINE)
	return 0x80;
}

// ---- video
static void capture(void)
{
	struct sh_snap *s = s_snap;
	const hd63484_t *c = &s_crtc;
	int w = c->vis_x1 - c->vis_x0 + 1, h = c->vis_y1 - c->vis_y0 + 1;
	if (w > MAX_W) w = MAX_W;
	if (h > MAX_H) h = MAX_H;
	if (w < 1) w = 1;
	if (h < 1) h = 1;
	s->w = w;
	s->h = h;
	s->bpp = hd63484_bpp(c);
	// (MAME's update: the visible area's lines; those past MAX_H are not captured)
	hd63484_t tmp = *c;
	if (tmp.vis_y1 - tmp.vis_y0 + 1 > MAX_H)
		tmp.vis_y1 = tmp.vis_y0 + MAX_H - 1;
	s->nw = hd63484_capture(&tmp, s->words, STRIDE, s->shown);
	memcpy(s->pal, s_pal, sizeof(s->pal));
}

static void sh_render(void)
{
	const struct sh_snap *s = s_snap;
	rbx_video.width = s->w;
	rbx_video.height = s->h;
	memcpy(rbx_video.palette, s->pal, sizeof(s->pal));
	const int bpp = s->bpp, ppw = 16 / bpp;
	const uint32_t mask = (1u << bpp) - 1;
	for (int y = 0; y < s->h; y++) {
		uint16_t *d = rbx_video.bitmap + (size_t)y * (size_t)rbx_video.pitch;
		if (!s->shown[y]) {
			memset(d, 0, (size_t)s->w * 2);
			continue;
		}
		const uint16_t *src = s->words + (size_t)y * STRIDE;
		int x = 0;
		for (int k = 0; k < s->nw && x < s->w; k++) {
			uint32_t data = src[k];
			for (int b = 0; b < ppw && x < s->w; b++, x++) {
				d[x] = (uint16_t)(data & mask & 0xff);
				data >>= bpp;
			}
		}
	}
}

// ---- the frame (from the vblank's start to the next: MAME's frame)
static void geometry(void)
{
	const hd63484_t *c = &s_crtc;
	t.lines = c->scr_h > 0 ? c->scr_h : 280;
	t.vbl = (c->vis_y1 + 1) % t.lines;
}

static void sh_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	geometry();
	t.frame_start = t.cpu_end;
	for (int i = 0; i < t.lines; i++) {
		t.line = i;
		t.cpu_end += rbx_line_cycles(&t.cyc_frac, CPU_CLOCK, FRAME_MHZ, t.lines);
		nec_run_until(&s_cpu, t.cpu_end);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.ym_frac, YM_CLOCK, FRAME_MHZ, t.lines);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	// the vblank's start (MAME's update, then half_vblank_irq on odd frames)
	rbx_video_wait_idle();
	capture();
	rbx_video_frame_done();
	t.frame++;
	if (t.frame & 1)
		nec_set_input(&s_cpu, NEC_LINE_IRQ, 1);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

// ---- machine
static void cpu_setup(void)
{
	nec_init(&s_cpu, NEC_V30, NULL);
	s_cpu.read8 = m_read8;
	s_cpu.read16 = m_read16;
	s_cpu.write8 = m_write8;
	s_cpu.write16 = m_write16;
	s_cpu.in8 = m_in8;
	s_cpu.in16 = m_in16;
	s_cpu.out8 = m_out8;
	s_cpu.out16 = m_out16;
	s_cpu.irq_ack = irq_ack;
	nec_map(&s_cpu, 0, 0x4000, t.ram, t.ram);
	nec_map(&s_cpu, 0x80000, 0x100000, s_rom + 0x80000, NULL);
}

static void sh_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, offsetof(struct sh_state, state_end));
	if (s_m == M_SHANGHA2)
		memset(s_pal, 0, sizeof(s_pal));
	memset(s_vram, 0, HD63484_VRAM_WORDS * 2);
	hd63484_init(&s_crtc, s_vram, 384, 280);
	s_crtc.vpos = vpos;
	hd63484_reset(&s_crtc);
	rbx_ym_reset(0);
	cpu_setup();
	nec_reset(&s_cpu);
	geometry();
	s_mix_n = 0;
}

static uint8_t ym_porta(void) { return (uint8_t)rbx_port_read(s_port[3]); }
static uint8_t ym_portb(void) { return (uint8_t)rbx_port_read(s_port[4]); }

static void sh_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_mix); s_mix = NULL;
	free(s_vram); s_vram = NULL;
	free(s_snap); s_snap = NULL;
	free(s_p); s_p = NULL;
}

static int sh_cfg(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return i;
	return -1;
}

static int sh_init(const rbx_game *g)
{
	s_m = sh_cfg(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: not supported", g->set);
		return -1;
	}
	if (!(s_p = calloc(1, sizeof(*s_p))) || !(s_snap = calloc(1, sizeof(*s_snap))) ||
	    !(s_vram = calloc(HD63484_VRAM_WORDS, 2))) {
		rbx_fail("%s: out of memory", g->set);
		sh_exit();
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom || s_rom_size < 0x100000) {
		rbx_fail("%s: ROM regions missing", g->set);
		sh_exit();
		return -1;
	}
	if (!strcmp(g->set, "blktch2"))   // (init_blktch2: data bits 2 and 1, 12 and 11 swapped, then the bytes)
		for (uint32_t i = 0; i < 0x100000; i += 2) {
			uint16_t w = (uint16_t)(s_rom[i] | s_rom[i + 1] << 8);
			w = (uint16_t)((w & ~0x1806) | ((w >> 1) & 0x0802) | ((w << 1) & 0x1004));
			s_rom[i] = (uint8_t)(w >> 8);
			s_rom[i + 1] = (uint8_t)w;
		}
	static const char *const pn[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(pn[i]);
	if (s_m == M_SHANGHAI)
		for (int i = 0; i < 256; i++) {
			const int r = 0x21 * ((i >> 2) & 1) + 0x47 * ((i >> 3) & 1) + 0x97 * ((i >> 4) & 1);
			const int gg = 0x21 * ((i >> 5) & 1) + 0x47 * ((i >> 6) & 1) + 0x97 * ((i >> 7) & 1);
			const int b = 0x47 * (i & 1) + 0x97 * ((i >> 1) & 1);
			s_pal[i] = (uint32_t)(r << 16 | gg << 8 | b);
		}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 38;   // (SSG 0.15, FM 0.80)
	yc.gain[3] = 205;
	yc.port_a_read = ym_porta;
	yc.port_b_read = ym_portb;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		sh_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	if (!(s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t))) || rbx_audio_setup(rbx_ym_rate(0)) ||
	    rbx_video_setup(MAX_W, MAX_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		sh_exit();
		return -1;
	}
	sh_reset();
	return 0;
}

static int sh_state_io(void *ctx, int load)
{
	int rc = 0;
	rbx_video_wait_idle();
	static uint8_t cpu[sizeof(nec_t)];
	static hd63484_t crtc;
	if (!load) {
		memcpy(cpu, &s_cpu, NEC_STATE_SIZE);
		crtc = s_crtc;
	}
	rc |= rbx_state_io(ctx, "sh_cpu", cpu, NEC_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sh", &t, (uint32_t)offsetof(struct sh_state, state_end));
	rc |= rbx_state_io(ctx, "sh_crtc", &crtc, HD63484_STATE_SIZE);
	rc |= rbx_state_io(ctx, "sh_vram", s_vram, HD63484_VRAM_WORDS * 2);
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		memcpy(&s_cpu, cpu, NEC_STATE_SIZE);
		nec_after_load(&s_cpu);
		memcpy(&s_crtc, &crtc, HD63484_STATE_SIZE);
		if (s_m == M_SHANGHA2)
			for (int i = 0; i < 256; i++)
				pal_update(i);
	}
	return rc ? -1 : 0;
}

static int sh_save(void *ctx) { return sh_state_io(ctx, 0); }
static int sh_load(void *ctx) { return sh_state_io(ctx, 1); }
static int sh_supported(const char *machine) { return sh_cfg(machine) >= 0; }

const rbx_driver rbx_drv_shanghai = { "Sun Electronics Shanghai", sh_init, sh_exit, sh_reset, sh_frame, sh_save,
                                      sh_load, sh_supported, sh_render, NULL };
