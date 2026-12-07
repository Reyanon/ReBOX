/*  Nintendo's Space Firebird (and its bootlegs, Space Demon).
    Ported from MAME 0.289 src/mame/nintendo/spacefb.cpp (BSD-3-Clause, copyright-holders: Chris Hardy, Andrew Scott,
    Stephen Ronan, Zsolt Vasvari), with compute_resistor_weights of src/emu/video/resnet.cpp (BSD-3-Clause, Couriersud).
    A Z80 at 3 MHz (IRQ vectors RST 08 / RST 10 at lines 128 / 240), an I8035 at 6 MHz with an 8-bit DAC on P1 (and
    MAME's samples: samples/spacefb.zip, silent without, as MAME). 128 objects a bank: 8x8 2 bpp sprites (opaque to
    each other) and 4x4 bullets, pixels doubled; the 17-bit LFSR starfield behind them. Its period is the frame's
    pixel clocks, so the stars are the same each frame: their pens listed once here. The ports' colour / flip / bank
    bits are drawn as MAME's partial updates (the lines up to the write's with the old values; the objects only
    strictly inside each update's lines, as MAME's clip test). 512 x 224 of 640 x 256 at 10.08 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mcs48/mcs48.h"
#include "../../sound/samples.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3000000u
#define AUD_HZ 400000u                    // (the I8035's machine cycles: 6 MHz / 15)
#define PIX_HZ 10080000u
#define HTOTAL 640
#define LINES 256
#define VIS_Y0 16
#define VIS_Y1 239
#define VIS_W 512
#define VIS_H 224
#define FPS_MHZ 61523                     // 10.08 MHz / (640 x 256)
#define LINE_Q ((uint32_t)(((uint64_t)CPU_HZ * HTOTAL << 16) / PIX_HZ))
#define SND_RATE 48000
#define NSAMP 4
#define PEN_SPR 64                        // (64 starfield pens, 256 x 4 sprite pens, the bullet's red)
#define PEN_BULLET (PEN_SPR + 1024)
#define NPENS (PEN_BULLET + 1)

static int s_spacedem;
static uint8_t *s_rom, *s_arom, *s_sprites, *s_bullets, *s_prom;
static uint32_t s_rom_size, s_arom_size, s_spr_size, s_bul_size;
static uint32_t s_pens[NPENS];
static uint8_t *s_star;                   // (the starfield pen of each visible pixel: BIT(reg, 8, 6), 0 when none)
static uint16_t *s_work;                  // (the frame being drawn, pens)
static uint8_t *s_objmap;                 // (m_object_present_map of the visible lines)
static int s_p1, s_p2, s_sys, s_dsw;
static z80 s_cpu;
static mcs48 s_acpu;
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];

static struct sfb_state {
	uint8_t ram[0x800], vram[0x400];
	uint8_t port0, port2, sound_latch, dac;
	int irq, line, last;                  // (the current screen line, MAME's m_last_partial_scan)
	uint32_t smp_pos[3];
	uint8_t smp_on[3], smp_id[3], smp_loop[3];
	uint64_t tq, snd_frac, aud_frac;
	uint8_t state_end;
} b;

static uint16_t *s_snap;

// ---- the sound ----
static void smp_start(int ch, int id, int loop)
{
	b.smp_on[ch] = 1;
	b.smp_id[ch] = (uint8_t)id;
	b.smp_pos[ch] = 0;
	b.smp_loop[ch] = (uint8_t)loop;
}
static int32_t snd_step(void)
{
	int32_t out = (b.dac * 65535 / 255 - 32767) / 4;   // (DAC_8BIT_R2R: -1..1, 0.25)
	for (int c = 0; c < 3; c++) {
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
		out += s_samp[id][b.smp_pos[c]++];
	}
	return out;
}
static void port_1_w(uint8_t data)
{
	mcs48_set_irq(&s_acpu, (data >> 1) & 1 ? 0 : 1);
	if (!(data & 0x01) && (b.sound_latch & 0x01)) smp_start(0, 0, 0);
	if (!(data & 0x40) && (b.sound_latch & 0x40)) smp_start(1, 1, 0);
	if ((data ^ b.sound_latch) & 0x80) {
		if (data & 0x80) smp_start(2, 3, 0);
		else smp_start(2, 2, 1);
	}
	b.sound_latch = data;
}
static uint8_t a_port_r(void *u, int port) { (void)u; return port == 2 ? (uint8_t)((b.sound_latch & 0x18) << 1) : 0xff; }
static void a_port_w(void *u, int port, uint8_t v) { (void)u; if (port == 1) b.dac = v; }
static int a_test_r(void *u, int t) { (void)u; return t ? (b.sound_latch >> 2) & 1 : (b.sound_latch >> 5) & 1; }

// ---- the video: a part of the frame (update_partial) ----
static void draw_region(int min_y, int max_y)
{
	const int flip = b.port0 & 1;
	memset(s_objmap + (min_y - VIS_Y0) * VIS_W, 0, (size_t)(max_y - min_y + 1) * VIS_W);
	// draw_objects: the sprite pens of this colour bank (port 0 bit 6), each fade
	uint16_t spr_pen[64];
	for (int i = 0; i < 64; i++)
		spr_pen[i] = (uint16_t)(PEN_SPR + s_prom[((b.port0 & 0x40) >> 2) | (i & 0x0f)] * 4 + (i >> 4));
	unsigned offs = (b.port0 & 0x20) ? 0x80 : 0x00;
	do {
		const uint8_t *v = b.vram + offs;
		if (v[0x300] & 0x20) {   // draw_bullet
			const uint8_t code = v[0x200] & 0x3f;
			uint8_t y = (uint8_t)(~v[0x100] - 2);
			for (int sy = 0; sy < 4; sy++, y++) {
				uint8_t data = s_bullets[((unsigned)code << 2 | (unsigned)sy) % s_bul_size];
				uint8_t x = v[0];
				const uint8_t dy = flip ? (uint8_t)~y : y;
				if (!(dy > min_y && dy < max_y))
					continue;
				for (int sx = 0; sx < 4; sx++, x++, data >>= 1)
					if (data & 1) {
						const int dx = 2 * (flip ? (uint8_t)~x : x), o = (dy - VIS_Y0) * VIS_W + dx;
						s_work[o] = s_work[o + 1] = PEN_BULLET;
						s_objmap[o] = s_objmap[o + 1] = 1;
					}
			}
		} else if (v[0x300] & 0x40) {   // draw_sprite (opaque, the pen-0 pixels letting the stars through)
			const uint8_t code = (uint8_t)~v[0x200];
			const uint8_t color_base = (uint8_t)((~v[0x300] & 0x0f) << 2);
			uint8_t y = (uint8_t)(~v[0x100] - 2);
			for (int sy = 0; sy < 8; sy++, y++) {
				uint8_t d1 = s_sprites[((unsigned)code << 3 | (unsigned)(sy ^ 7)) % s_spr_size];
				uint8_t d2 = s_sprites[(0x800 | (unsigned)code << 3 | (unsigned)(sy ^ 7)) % s_spr_size];
				uint8_t x = (uint8_t)(v[0] - 3);
				const uint8_t dy = flip ? (uint8_t)~y : y;
				if (!(dy > min_y && dy < max_y))
					continue;
				for (int sx = 0; sx < 8; sx++, x++, d1 >>= 1, d2 >>= 1) {
					const int dx = 2 * (flip ? (uint8_t)~x : x), o = (dy - VIS_Y0) * VIS_W + dx;
					const uint8_t data = (uint8_t)(((d1 << 1) & 2) | (d2 & 1));
					s_work[o] = s_work[o + 1] = spr_pen[color_base | data];
					s_objmap[o] = s_objmap[o + 1] = data != 0;
				}
			}
		}
	} while (++offs & 0x7f);
	// draw_starfield: the pens of the port 2 bits
	{
		const int cr = b.port2 & 1, cg = (b.port2 >> 1) & 1, cb = (b.port2 >> 2) & 1;
		const int bg_r = (b.port2 >> 3) & 1, bg_b = (b.port2 >> 4) & 1, off = (b.port2 >> 7) & 1;
		uint16_t star_pen[64];
		for (int i = 0; i < 64; i++) {
			const int gb = (i & 1) && cg && !off, ga = ((i >> 1) & 1) && !off, bb = ((i >> 2) & 1) && cb && !off;
			const int ba = (((i >> 3) & 1) || bg_b) && !off, ra = (((i >> 4) & 1) || bg_r) && !off;
			const int rb = ((i >> 5) & 1) && cr && !off;
			star_pen[i] = (uint16_t)(rb << 5 | ra << 4 | gb << 3 | ga << 2 | bb << 1 | ba);
		}
		for (int y = min_y; y <= max_y; y++) {
			const int o = (y - VIS_Y0) * VIS_W;
			for (int x = 0; x < VIS_W; x++)
				if (!s_objmap[o + x])
					s_work[o + x] = star_pen[s_star[o + x]];
		}
	}
}
static void update_partial(int scanline)   // (screen_device::update_partial)
{
	if (scanline < b.last)
		return;
	const int top = b.last > VIS_Y0 ? b.last : VIS_Y0, bottom = scanline < VIS_Y1 ? scanline : VIS_Y1;
	b.last = scanline + 1;
	if (top <= bottom)
		draw_region(top, bottom);
}

// ---- the CPUs ----
static uint8_t port_r(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x8000) return 0;
	if (a < 0xc000) return b.vram[a & 0x3ff];
	return (a & 0x800) ? 0 : b.ram[a & 0x7ff];
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xc000) b.vram[a & 0x3ff] = v;
	else if (!(a & 0x800)) b.ram[a & 0x7ff] = v;
}
static uint8_t io_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p & 7) {
	case 0: return port_r(s_p1);
	case 1: return port_r(s_p2);
	case 2: return port_r(s_sys);
	case 3: return port_r(s_dsw);
	}
	return 0;
}
static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p & 3) {
	case 0:
		update_partial(b.line);
		b.port0 = v;
		break;
	case 1:
		port_1_w(v);
		break;
	case 2:
		update_partial(b.line);
		b.port2 = s_spacedem ? (uint8_t)(v & ~0x10) : v;
		break;
	}
}

static void sfb_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap + y * VIS_W, VIS_W * sizeof(uint16_t));
}

// ---- the frame (from the vblank's start, line 240) ----
static void sfb_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int k = 0; k < LINES; k++) {
		b.line = (240 + k) & 255;
		if (b.line == 0)
			b.last = 0;   // (reset_partial_updates at scanline 0)
		if (b.line == 128 || b.line == 240) {   // interrupt_callback: HOLD_LINE, the vector by the line
			s_cpu.int_data = (uint8_t)(0xc7 | ((b.line & 0x40) >> 2) | ((~b.line & 0x40) >> 3));
			b.irq = 1;
		}
		b.tq += LINE_Q;
		z80_run(&s_cpu, (unsigned long)(b.tq >> 16), &b.irq, 1);
		const int n = rbx_line_cycles(&b.snd_frac, SND_RATE, FPS_MHZ, LINES);
		for (int i = 0; i < n; i++) {   // (the I8035 a sample at a time, for its DAC)
			b.aud_frac += AUD_HZ;
			const int c = (int)(b.aud_frac / SND_RATE);
			b.aud_frac -= (uint64_t)c * SND_RATE;
			if (c)
				mcs48_execute(&s_acpu, c);
			rbx_audio_put(snd_step());
		}
	}
	update_partial(VIS_Y1);   // (the vblank's final update)
	rbx_video_wait_idle();
	memcpy(s_snap, s_work, VIS_W * VIS_H * sizeof(uint16_t));
	rbx_video_frame_done();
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
static void acpu_setup(void)
{
	s_acpu.rom = s_arom;
	s_acpu.rom_mask = 0x3ff;
	s_acpu.port_r = a_port_r;
	s_acpu.port_w = a_port_w;
	s_acpu.test_r = a_test_r;
}

static void sfb_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu);
	mcs48_init(&s_acpu, MCS48_I8035);
	acpu_setup();
	mcs48_reset(&s_acpu);
	b.port0 = 0;
	port_1_w(0);
	b.sound_latch = 0;
	b.port2 = 0;
	b.last = VIS_Y1 + 1;
	memset(s_work, 0, VIS_W * VIS_H * sizeof(uint16_t));
}

static int sfb_supported(const char *machine) { return !strcmp(machine, "spacefb") || !strcmp(machine, "spacedem"); }

static void sfb_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_star);
	s_star = NULL;
	free(s_work);
	s_work = NULL;
	free(s_objmap);
	s_objmap = NULL;
	free(s_snap);
	s_snap = NULL;
}

// MAME compute_resistor_weights(0, 255, -1.0, 3, { 1000, 470, 220 }, rg, 470, 0, 2, { 470, 220 }, b, 470, 0): both
// networks scaled by the larger sum
static void resistor_weights(double rg[3], double bw[2])
{
	static const double r3[3] = { 1000, 470, 220 }, r2[2] = { 470, 220 };
	const double *rs[2] = { r3, r2 };
	double *ws[2] = { rg, bw };
	const int cnt[2] = { 3, 2 };
	double max_sum = 0;
	for (int n = 0; n < 2; n++) {
		double sum = 0;
		for (int i = 0; i < cnt[n]; i++) {
			double r0 = 1.0 / 470, r1 = 1.0 / 1e12;
			for (int j = 0; j < cnt[n]; j++) {
				if (j == i)
					r1 += 1.0 / rs[n][j];
				else
					r0 += 1.0 / rs[n][j];
			}
			r0 = 1.0 / r0;
			r1 = 1.0 / r1;
			double v = 255.0 * r0 / (r1 + r0);
			ws[n][i] = v < 0 ? 0 : v > 255 ? 255 : v;
			sum += ws[n][i];
		}
		if (sum > max_sum)
			max_sum = sum;
	}
	for (int n = 0; n < 2; n++)
		for (int i = 0; i < cnt[n]; i++)
			ws[n][i] *= 255.0 / max_sum;
}

static void pens_init(void)
{
	double rg[3], bw[2];
	resistor_weights(rg, bw);
	for (int k = 0; k < 64; k++) {   // (the star pens by their rb ra gb ga bb ba bits)
		const int rb = (k >> 5) & 1, ra = (k >> 4) & 1, gb = (k >> 3) & 1, ga = (k >> 2) & 1, bb = (k >> 1) & 1, ba = k & 1;
		const int r = (int)(rg[1] * rb + rg[2] * ra + 0.5), g = (int)(rg[1] * gb + rg[2] * ga + 0.5);
		const int bl = (int)(bw[0] * bb + bw[1] * ba + 0.5);
		s_pens[k] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	static const double fade[4] = { 1.0, 1.5, 2.5, 4.0 };
	for (int d = 0; d < 256; d++) {
		const uint8_t r = (uint8_t)(int)(rg[0] * (d & 1) + rg[1] * ((d >> 1) & 1) + rg[2] * ((d >> 2) & 1) + 0.5);
		const uint8_t g = (uint8_t)(int)(rg[0] * ((d >> 3) & 1) + rg[1] * ((d >> 4) & 1) + rg[2] * ((d >> 5) & 1) + 0.5);
		const uint8_t bl = (uint8_t)(int)(bw[0] * ((d >> 6) & 1) + bw[1] * ((d >> 7) & 1) + 0.5);
		for (int f = 0; f < 4; f++) {
			uint8_t rr = r, gg = g, bbb = bl;
			if (f) {
				rr = (uint8_t)(rr / fade[f] + 0.5);
				gg = (uint8_t)(gg / fade[f] + 0.5);
				bbb = (uint8_t)(bbb / fade[f] + 0.5);
			}
			s_pens[PEN_SPR + d * 4 + f] = (uint32_t)(rr << 16 | gg << 8 | bbb);
		}
	}
	s_pens[PEN_BULLET] = 0xff0000;
}

// the starfield: the LFSR from 0x18f89 through a frame (its period: the same each frame)
static void stars_init(void)
{
	uint32_t reg = 0x18f89;
#define SHIFT() (reg = ((reg << 1) | (((~reg >> 16) & 1) ^ ((reg >> 4) & 1))) & 0x1ffff)
	for (int i = 0; i < VIS_W * VIS_Y0 - 1; i++)
		SHIFT();
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++) {
			const uint32_t m = reg & 0x1c0ff;
			s_star[y * VIS_W + x] = (m == 0x0c0b7 || m == 0x0c0bb || m == 0x0c0d7 || m == 0x0c0db) ? (uint8_t)((reg >> 8) & 0x3f) : 0;
			SHIFT();
		}
#undef SHIFT
}

static int sfb_init(const rbx_game *g)
{
	static const char *const names[NSAMP] = { "ekilled", "shipfire", "explode1", "explode2" };
	s_spacedem = !strcmp(g->machine, "spacedem");
	uint32_t ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_arom = rbx_region("audiocpu", &s_arom_size);
	s_sprites = rbx_region("sprites", &s_spr_size);
	s_bullets = rbx_region("bullets", &s_bul_size);
	s_prom = rbx_region("proms", &ps);
	if (!s_rom || !s_arom || s_arom_size < 0x400 || !s_sprites || !s_spr_size || !s_bullets || !s_bul_size || !s_prom ||
	    ps < 0x20) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_star = calloc(VIS_W * VIS_H, 1);
	s_objmap = calloc(VIS_W * VIS_H, 1);
	s_work = calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_snap = calloc(VIS_W * VIS_H, sizeof(uint16_t));
	if (!s_star || !s_objmap || !s_work || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		sfb_exit();
		return -1;
	}
	pens_init();
	stars_init();
	s_p1 = rbx_port_find("P1");
	s_p2 = rbx_port_find("P2");
	s_sys = rbx_port_find("SYSTEM");
	s_dsw = rbx_port_find("DSW");
	{
		rbx_zip *z = rbx_samples_open("spacefb");
		for (int i = 0; z && i < NSAMP; i++)
			s_samp[i] = rbx_sample_load(z, names[i], SND_RATE, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		sfb_exit();
		return -1;
	}
	sfb_reset();
	return 0;
}

static int sfb_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "spacefb", &b, (uint32_t)offsetof(struct sfb_state, state_end));
	rc |= rbx_state_io(ctx, "work", s_work, VIS_W * VIS_H * sizeof(uint16_t));
	rc |= rbx_state_io(ctx, "audio", (uint8_t *)&s_acpu + MCS48_STATE_OFFSET, MCS48_STATE_SIZE);
	z80 m = s_cpu;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m);
		s_cpu = m;
	}
	return rc ? -1 : 0;
}

static int sfb_save(void *ctx) { return sfb_state_io(ctx, 0); }
static int sfb_load(void *ctx) { return sfb_state_io(ctx, 1); }

const rbx_driver rbx_drv_spacefb = { "Nintendo Space Firebird", sfb_init, sfb_exit, sfb_reset, sfb_frame, sfb_save,
                                     sfb_load, sfb_supported, sfb_render, NULL };
