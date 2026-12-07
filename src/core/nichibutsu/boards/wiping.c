/*  Nichibutsu Wiping hardware (Wiping, Rug Rats). Ported from MAME 0.289 src/mame/nichibutsu/wiping.cpp and its
    custom sound wiping_a.cpp (BSD-3-Clause, copyright-holders: Allard van der Bas).
    Two Z80 at 3.072 MHz sharing two 1 KB RAMs and an LS259 (IRQ masks, flip, the sound CPU's reset); the main CPU's
    IRQ at vblank, the sound CPU's at 120 Hz (both held until taken, when their mask is set). A 36x28 layer of 2 bpp
    8x8 tiles (colour bit 7: drawn again over the sprites), 64 16x16 2 bpp sprites (indirect colour 0x1f transparent).
    Sound: eight 4-bit wave / one-shot sample voices at 48 kHz. Screen: 6.144 MHz pixel clock, 384 x 264, 288x224
    visible (60.6 Hz).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 3072000
#define FRAME_MHZ 60606          // (6.144 MHz / (384 x 264))
#define LINES 264
#define VIS_W 288
#define VIS_H 224
#define SND_RATE 48000
#define SND_IRQ_CYCLES (CPU_CLOCK / 120)
#define NVOICES 8
#define NPENS 512

// ---- configuration ----
static uint8_t *s_rom, *s_zrom, *s_samples, *s_prom;
static uint32_t s_rom_size, s_zrom_size, s_samples_size;
static rbx_gfx s_gch, s_gspr;
static uint32_t s_pal[NPENS];
static uint8_t s_sprtrans[64 * 4];
static int s_port[8];
static z80 s_cpu, s_snd;
static const uint8_t *s_map[256], *s_zmap[256];
static int32_t s_mix[1024];

typedef struct {
	int frequency, counter, volume;
	uint32_t wave;   // (offset in the samples ROM)
	int oneshot, oneshotplaying;
} voice_t;

// ---- state ----
static struct {
	uint8_t vram[0x400], cram[0x400], spr[0x400];
	uint8_t sh1[0x400], sh2[0x400], ram[0x800];
	uint8_t latch;   // (LS259 outputs: 0 main IRQ mask, 1 sound IRQ mask, 2 flip, 3 sound CPU running)
	int irq, zirq;
	unsigned long cpu_end, z_end, z_next_irq;
	uint64_t cpu_frac, z_frac, s_frac;
	uint8_t soundregs[0x4000];
	voice_t voice[NVOICES];
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t vram[0x400], cram[0x400], spr[0x400];
	uint8_t flip;
} *s_snap;

// ---- sound (wiping_sound_device) ----
static void sound_w(uint32_t offset, uint8_t data)
{
	t->soundregs[offset] = data;
	if (offset <= 0x3f) {
		const uint8_t *r = t->soundregs;
		for (int i = 0, base = 0; i < NVOICES; i++, base += 8) {
			voice_t *v = &t->voice[i];
			v->frequency = r[0x02 + base] & 0x0f;
			v->frequency = v->frequency * 16 + (r[0x01 + base] & 0x0f);
			v->frequency = v->frequency * 16 + (r[0x00 + base] & 0x0f);
			v->volume = r[0x07 + base] & 0x0f;
			if (r[0x5 + base] & 0x0f) {
				v->wave = 128u * (16u * (r[0x5 + base] & 0x0fu) + (r[0x2005 + base] & 0x0fu));
				v->oneshot = 1;
			} else {
				v->wave = 16u * (r[0x3 + base] & 0x0fu);
				v->oneshot = 0;
				v->oneshotplaying = 0;
			}
		}
	} else if (offset >= 0x2000) {
		voice_t *v = &t->voice[(offset & 0x3f) / 8];
		if (v->oneshot) {
			v->counter = 0;
			v->oneshotplaying = 1;
		}
	}
}

static inline uint8_t wave_at(uint32_t a) { return a < s_samples_size ? s_samples[a] : 0xff; }

static void sound_render(int n)
{
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	for (int k = 0; k < NVOICES; k++) {
		voice_t *v = &t->voice[k];
		const int f = 16 * v->frequency, vol = v->volume;
		if (!vol || !f)
			continue;
		int c = v->counter;
		int32_t *mix = s_mix;   // (MAME's loop: the mix pointer only moves on samples a voice puts out)
		for (int i = 0; i < n; i++) {
			c += f;
			if (v->oneshot) {
				if (v->oneshotplaying) {
					const int offs = c >> 15;
					const uint8_t w = wave_at(v->wave + (uint32_t)(offs >> 1));
					if (w == 0xff)
						v->oneshotplaying = 0;
					else
						*mix++ += ((offs & 1) ? (w & 0x0f) - 8 : ((w >> 4) & 0x0f) - 8) * vol;
				}
			} else {
				const int offs = (c >> 15) & 0x1f;
				const uint8_t w = wave_at(v->wave + (uint32_t)(offs >> 1));
				*mix++ += ((offs & 1) ? (w & 0x0f) - 8 : ((w >> 4) & 0x0f) - 8) * vol;
			}
		}
		v->counter = c;
	}
	for (int i = 0; i < n; i++)   // (put_int with 128 x 8 as full scale)
		rbx_audio_put(s_mix[i] * 32);
}

// ---- the CPUs ----
static void snd_reset(void);
static void latch_w(uint16_t a, uint8_t v)   // ls259 write_d0
{
	const int bit = a & 7;
	const uint8_t old = t->latch;
	t->latch = (uint8_t)((t->latch & ~(1 << bit)) | ((v & 1) << bit));
	if (bit == 3 && (old & 8) && !(t->latch & 8)) {   // CP2RE low: the sound CPU reset
		const unsigned long cyc = s_snd.cyc;
		snd_reset();
		s_snd.cyc = cyc;
		t->zirq = 0;
	}
}
static uint8_t ports_r(uint16_t offset)
{
	uint8_t res = 0;
	for (int i = 0; i < 8; i++)
		res |= (uint8_t)(((rbx_port_read(s_port[i]) >> offset) & 1) << i);
	return res;
}
static uint8_t *shared(uint16_t a)
{
	if (a >= 0x9000 && a < 0x9400) return &t->sh1[a - 0x9000];
	if (a >= 0x9800 && a < 0x9c00) return &t->sh2[a - 0x9800];
	return NULL;
}
static uint8_t cpu_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x8000 && a < 0x8400) return t->vram[a - 0x8000];
	if (a >= 0x8400 && a < 0x8800) return t->cram[a - 0x8400];
	if (a >= 0x8800 && a < 0x8c00) return t->spr[a - 0x8800];
	uint8_t *p = shared(a);
	if (p) return *p;
	if (a >= 0xa800 && a < 0xa808) return ports_r(a & 7);
	if (a >= 0xb000 && a < 0xb800) return t->ram[a - 0xb000];
	return 0;
}
static void cpu_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8400) t->vram[a - 0x8000] = v;
	else if (a >= 0x8400 && a < 0x8800) t->cram[a - 0x8400] = v;
	else if (a >= 0x8800 && a < 0x8c00) t->spr[a - 0x8800] = v;
	else if (shared(a)) *shared(a) = v;
	else if (a >= 0xa000 && a < 0xa008) latch_w(a, v);
	else if (a >= 0xb000 && a < 0xb800) t->ram[a - 0xb000] = v;
}
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_zrom_size ? s_zrom[a] : 0;
	uint8_t *p = shared(a);
	return p ? *p : 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x8000) sound_w(a - 0x4000u, v);
	else if (shared(a)) *shared(a) = v;
	else if (a >= 0xa000 && a < 0xa008) latch_w(a, v);
}
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
static void make_palette(void)
{
	static const int res_rg[3] = { 1000, 470, 220 }, res_b[2] = { 470, 220 };
	double wr[3], wb[2], srg = 0, sb = 0;
	for (int pass = 0; pass < 2; pass++) {   // MAME compute_resistor_weights(0, 255, -1.0, ...), 470 ohm pull-downs
		const int *res = pass ? res_b : res_rg;
		const int n = pass ? 2 : 3;
		double *w = pass ? wb : wr;
		for (int k = 0; k < n; k++) {
			double r0 = 1.0 / 470, r1 = 1.0 / 1e12;
			for (int j = 0; j < n; j++) {
				if (j == k)
					r1 += 1.0 / res[j];
				else
					r0 += 1.0 / res[j];
			}
			r0 = 1.0 / r0;
			r1 = 1.0 / r1;
			w[k] = 255.0 * r0 / (r1 + r0);
			if (pass)
				sb += w[k];
			else
				srg += w[k];
		}
	}
	const double scale = 255.0 / (srg > sb ? srg : sb);
	uint32_t rgb[32];
	for (int i = 0; i < 32; i++) {
		const uint8_t c = s_prom[i];
		const int r = (int)(scale * (wr[0] * (c & 1) + wr[1] * ((c >> 1) & 1) + wr[2] * ((c >> 2) & 1)) + 0.5);
		const int g = (int)(scale * (wr[0] * ((c >> 3) & 1) + wr[1] * ((c >> 4) & 1) + wr[2] * ((c >> 5) & 1)) + 0.5);
		const int b = (int)(scale * (wb[0] * ((c >> 6) & 1) + wb[1] * ((c >> 7) & 1)) + 0.5);
		rgb[i] = (uint32_t)(r << 16 | g << 8 | b);
	}
	const uint8_t *lut = s_prom + 0x20;
	for (int i = 0; i < 0x100; i++)
		s_pal[i] = rgb[lut[i ^ 3] & 0x0f];
	for (int i = 0x100; i < 0x200; i++) {
		const int e = (lut[i ^ 3] & 0x0f) | 0x10;
		s_pal[i] = rgb[e];
		s_sprtrans[i - 0x100] = e == 0x1f;
	}
}

static void tile_pos(int offs, int flip, int *px, int *py)
{
	const int mx = offs % 32, my = offs / 32;
	int sx, sy;
	if (my < 2) {
		sx = my + 34;
		sy = mx - 2;
	} else if (my >= 30) {
		sx = my - 30;
		sy = mx - 2;
	} else {
		sx = mx + 2;
		sy = my - 2;
	}
	if (flip) {
		sx = 35 - sx;
		sy = 27 - sy;
	}
	*px = sx * 8;
	*py = sy * 8;
}

static void draw_tile(int offs, int flip)
{
	int sx, sy;
	tile_pos(offs, flip, &sx, &sy);
	const uint8_t *src = s_gch.pix + rbx_wrap(s_snap->vram[offs], s_gch.count) * 64;
	const uint16_t base = (uint16_t)((s_snap->cram[offs] & 0x3f) * 4);
	for (int y = 0; y < 8; y++) {
		const int dy = sy + y;
		if (dy < 0 || dy >= VIS_H)
			continue;
		const uint8_t *row = src + (flip ? 7 - y : y) * 8;
		uint16_t *d = rbx_video.bitmap + dy * rbx_video.pitch;
		for (int x = 0; x < 8; x++) {
			const int dx = sx + x;
			if (dx >= 0 && dx < VIS_W)
				d[dx] = (uint16_t)(base + row[flip ? 7 - x : x]);
		}
	}
}

static void wp_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	const int flip = s_snap->flip;
	for (int offs = 0x3ff; offs > 0; offs--)
		draw_tile(offs, flip);
	const uint8_t *spr = s_snap->spr;
	for (int offs = 0; offs < 128; offs += 2) {   // (counting up: the vacuum cleaner on top)
		const int sx = spr[offs + 0x100 + 1] + ((spr[offs + 0x81] & 0x01) << 8) - 40;
		int sy = 224 - spr[offs + 0x100];
		const int color = spr[offs + 1] & 0x3f;
		const int otherbank = spr[offs + 0x80] & 0x01;
		int flipy = spr[offs] & 0x40, flipx = spr[offs] & 0x80;
		if (flip) {
			sy = 208 - sy;
			flipx = !flipx;
			flipy = !flipy;
		}
		const uint8_t *g = s_gspr.pix + rbx_wrap((uint32_t)((spr[offs] & 0x3f) + 64 * otherbank), s_gspr.count) * 256;
		const uint8_t *tr = s_sprtrans + color * 4;
		const uint16_t base = (uint16_t)(0x100 + color * 4);
		for (int y = 0; y < 16; y++) {
			const int dy = sy + y;
			if (dy < 0 || dy >= VIS_H)
				continue;
			const uint8_t *row = g + (flipy ? 15 - y : y) * 16;
			uint16_t *d = rbx_video.bitmap + dy * rbx_video.pitch;
			for (int x = 0; x < 16; x++) {
				const int dx = sx + x;
				if (dx < 0 || dx >= VIS_W)
					continue;
				const uint8_t c = row[flipx ? 15 - x : x];
				if (!tr[c])
					d[dx] = (uint16_t)(base + c);
			}
		}
	}
	for (int offs = 0x3ff; offs > 0; offs--)   // the high priority tiles again
		if (s_snap->cram[offs] & 0x80)
			draw_tile(offs, flip);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	memcpy(s_snap->cram, t->cram, sizeof(t->cram));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	s_snap->flip = (t->latch >> 2) & 1;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = z_in;
	z->port_out = z_out;
	z->read_map = map;
	z->int_data = 0xff;
}

static void snd_reset(void) { z_setup(&s_snd, snd_read, snd_write, s_zmap); }

static void wp_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	z_setup(&s_cpu, cpu_read, cpu_write, s_map);
	z_setup(&s_snd, snd_read, snd_write, s_zmap);
	t->z_next_irq = SND_IRQ_CYCLES;
}

static void wp_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gch);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int wp_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!t || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		wp_exit();
		return -1;
	}
	uint32_t ps, cs, ss;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_samples = rbx_region("wiping:samples", &s_samples_size);
	s_prom = rbx_region("proms", &ps);
	const uint8_t *cr = rbx_region("chars", &cs), *sr = rbx_region("sprites", &ss);
	if (!s_rom || !s_zrom || !s_samples || !s_prom || ps < 0x220 || !cr || !sr) {
		rbx_fail("%s: ROM regions missing", g->set);
		wp_exit();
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
	if (rbx_gfx_decode(&s_gch, &lc, cr, cs) || rbx_gfx_decode(&s_gspr, &ls, sr, ss)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		wp_exit();
		return -1;
	}
	make_palette();
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		wp_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0x60 && p * 256 + 256 <= s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x20 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	static const char *const names[8] = { "P1", "P2", "IN2", "IN3", "IN4", "IN5", "SYSTEM", "DSW" };
	for (int i = 0; i < 8; i++)
		s_port[i] = rbx_port_find(names[i]);
	wp_reset();
	return 0;
}

static void wp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank_capture();
			if (t->latch & 1)
				t->irq = 1;   // (HOLD_LINE)
		}
		t->cpu_end += (unsigned long)rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		while ((long)(s_cpu.cyc - t->cpu_end) < 0)
			z80_run(&s_cpu, t->cpu_end, &t->irq, 1);
		t->z_end += (unsigned long)rbx_line_cycles(&t->z_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		while ((long)(s_snd.cyc - t->z_end) < 0) {
			if ((long)(s_snd.cyc - t->z_next_irq) >= 0) {   // (the periodic interrupt at 120 Hz)
				if (t->latch & 2)
					t->zirq = 1;
				t->z_next_irq += SND_IRQ_CYCLES;
			}
			const unsigned long stop = (long)(t->z_next_irq - t->z_end) < 0 ? t->z_next_irq : t->z_end;
			if (!(t->latch & 8)) {   // (held in reset)
				s_snd.cyc = stop;
				continue;
			}
			z80_run(&s_snd, stop, &t->zirq, 1);
		}
		sound_render(rbx_line_cycles(&t->s_frac, SND_RATE, FRAME_MHZ, LINES));
	}
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = map;
		c.op_rom = NULL;
		*z = c;
	}
	return rc;
}

static int wp_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "wiping", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "wp_cpu", &s_cpu, load, cpu_read, cpu_write, s_map);
	rc |= z_state(ctx, "wp_snd", &s_snd, load, snd_read, snd_write, s_zmap);
	return rc ? -1 : 0;
}

static int wp_save(void *ctx) { return wp_state(ctx, 0); }
static int wp_load(void *ctx) { return wp_state(ctx, 1); }
static int wp_supported(const char *machine) { return !strcmp(machine, "wiping"); }

const rbx_driver rbx_drv_wiping = { "Nichibutsu Wiping", wp_init, wp_exit, wp_reset, wp_frame, wp_save, wp_load,
                                    wp_supported, wp_render, NULL };
