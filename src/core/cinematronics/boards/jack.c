/*  Jack the Giantkiller hardware (Jack the Giantkiller, Treasure Hunt, Zzyzzyxx, Brix, Freeze, Tri-Pool, Super Casino,
    Super Triv, Joinem, Uncle Poo, Lover Boy). Ported from MAME 0.289 src/mame/cinematronics/jack.cpp (BSD-3-Clause,
    copyright-holders: Brad Oliver).
    A Z80 at 3 MHz (IRQ at vblank; Joinem / Lover Boy: an NMI at vblank under a mask and an IRQ at 250 Hz), a sound Z80
    at 3 MHz with an AY-3-8910 (the command through its port A, a timer on port B). A 32 x 32 layer of 8x8 tiles in
    columns (2 bpp, a BGR 233 palette RAM; Joinem 3 bpp with a PROM palette and a scroll a column) and 32 8x8 sprites.
    Treasure Hunt's opcodes and Super Triv's program are scrambled. 256 x 224 at 59.19 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum { J_JACK, J_TREAHUNT, J_ZZYZZYXX, J_STRIV, J_LOVERBOY, J_JOINEM, J_UNCLEPOO, J_COUNT };
static const char *const s_mnames[J_COUNT] = { "jack", "treahunt", "zzyzzyxx", "striv", "loverboy", "joinem", "unclepoo" };

#define CLOCK 3000000
#define AY_CLOCK 1500000
#define FPS_MHZ 59186   // (6 MHz / 384 / 264)
#define LINES 264

static int s_m, s_joinem, s_vis_y0, s_vis_h, s_npens;
static uint8_t *s_rom, *s_srom, *s_questions, *s_op;
static uint32_t s_rom_size, s_srom_size, s_q_size;
static rbx_gfx s_gfx;
static uint32_t s_prom_pens[256];
static int s_port[6];   // DSW1, DSW2, IN0 .. IN3
static ay8910_t s_ay;
static z80 s_main, s_sub;
static int32_t s_mix[2048];
static int s_mix_n;

static struct jack_state {
	uint8_t ram[0x2000], ram2[0x800], spr[0x80], scroll[0x80], vram[0x400], cram[0x400], pal[0x20], sram[0x400];
	uint8_t latch, flip, nmi_enable, palbank;
	uint16_t q_addr;
	uint8_t q_rom, remap[16];
	int main_irq, snd_irq;
	uint32_t irq250_frac;
	uint64_t frac_m, frac_s, ay_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t spr[0x80], scroll[0x80], vram[0x400], cram[0x400], pal[0x20], flip, palbank;
} *s_snap;

// ---- the main CPU ----
static uint8_t question_r(uint32_t offset)   // (Super Triv's question ROMs)
{
	if ((offset & 0xc00) == 0x800)
		b.remap[offset & 0x0f] = (uint8_t)((offset & 0xf0) >> 4);
	else if ((offset & 0xc00) == 0xc00) {
		b.q_rom = offset & 7;
		b.q_addr = (uint16_t)((offset & 0xf8) << 7);
	} else {
		uint32_t a = b.q_addr | (offset & 0x3f0) | b.remap[offset & 0x0f];
		a |= 0x8000u * (b.q_rom + ((offset & 0x400) ? 8u : 0u));
		return a < s_q_size ? s_questions[a] : 0xff;
	}
	return 0;
}

static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (s_joinem) {
		if (a < 0x8000)
			return a < s_rom_size ? s_rom[a] : 0xff;
		if (a < 0x9000)
			return b.ram[a - 0x8000];
		if (s_m == J_UNCLEPOO && a < 0x9800)
			return b.ram2[a - 0x9000];
	} else {
		if (a < 0x4000 || (a >= 0xc000 && !(s_m == J_STRIV && a < 0xd000)))
			return a < s_rom_size ? s_rom[a] : 0xff;
		if (a >= 0xc000 && a < 0xd000)
			return question_r(a - 0xc000);
		if (a < 0x6000)
			return b.ram[a - 0x4000];
	}
	if (a >= 0xb000 && a < 0xb080)
		return b.spr[a - 0xb000];
	if (s_joinem && a >= 0xb080 && a < 0xb100)
		return b.scroll[a - 0xb080];
	if (a >= 0xb500 && a <= 0xb505)
		return (uint8_t)rbx_port_read(s_port[a - 0xb500]);
	if (a == 0xb506 || a == 0xb507) {   // (a read sets the flip as a write does)
		b.flip = a & 1;
		return 0;
	}
	if (!s_joinem && a >= 0xb600 && a < 0xb620)
		return b.pal[a - 0xb600];
	if (a >= 0xb800 && a < 0xbc00)
		return b.vram[a - 0xb800];
	if (a >= 0xbc00 && a < 0xc000)
		return b.cram[a - 0xbc00];
	return 0xff;
}

static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_joinem) {
		if (a >= 0x8000 && a < 0x9000) { b.ram[a - 0x8000] = v; return; }
		if (s_m == J_UNCLEPOO && a >= 0x9000 && a < 0x9800) { b.ram2[a - 0x9000] = v; return; }
		if (a >= 0xb080 && a < 0xb100) { b.scroll[a - 0xb080] = v; return; }
		if (a == 0xb700) {   // control_w
			b.palbank = (uint8_t)(v & ((s_npens - 1) >> 3) & 0x18);
			b.nmi_enable = (v & 0x20) != 0;
			b.flip = (v & 0x80) != 0;
			return;
		}
	} else {
		if (a >= 0x4000 && a < 0x6000) { b.ram[a - 0x4000] = v; return; }
		if (a >= 0xb600 && a < 0xb620) { b.pal[a - 0xb600] = v; return; }
	}
	if (a >= 0xb000 && a < 0xb080) {
		if (s_m != J_STRIV)
			b.spr[a - 0xb000] = v;
	} else if (a == 0xb400) {
		b.latch = v;
		b.snd_irq = 1;   // (HOLD_LINE: until the sound CPU takes it)
	} else if (a == 0xb506 || a == 0xb507)
		b.flip = a & 1;
	else if (a >= 0xb800 && a < 0xbc00)
		b.vram[a - 0xb800] = v;
	else if (a >= 0xbc00 && a < 0xc000)
		b.cram[a - 0xbc00] = v;
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return a < s_srom_size ? s_srom[a] : 0xff;
	if (a >= 0x4000 && a < 0x4400)
		return b.sram[a - 0x4000];
	return 0xff;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4400)
		b.sram[a - 0x4000] = v;
}
static uint8_t snd_in(z80 *z, uint8_t p) { (void)z; return p == 0x40 ? ay8910_data_r(&s_ay) : 0xff; }
static void snd_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x40)
		ay8910_data_w(&s_ay, v);
	else if (p == 0x80)
		ay8910_address_w(&s_ay, v);
}
static uint8_t ay_porta(void *u) { (void)u; return b.latch; }
static uint8_t ay_portb(void *u)   // (timer_r: the sound CPU's clock through a 74LS90; Zzyzzyxx, Joinem: / 32)
{
	(void)u;
	if (s_m == J_ZZYZZYXX || s_m == J_JOINEM || s_m == J_UNCLEPOO)
		return (uint8_t)(s_sub.cyc / 32);
	static const int lut[10] = { 0, 2, 4, 6, 8, 1, 3, 5, 7, 9 };
	const uint64_t input = (uint64_t)s_sub.cyc >> 9;
	const int o = lut[(input >> 1) % 10];
	return (uint8_t)(((o & 1) << 7) | (((o >> 3) & 1) << 6) | ((input & 1) << 4) | (((o >> 2) & 1) << 3));
}

// ---- video ----
static void jk_render(void)
{
	if (!s_joinem)
		for (int i = 0; i < 32; i++) {   // BGR 233, inverted
			const uint8_t c = (uint8_t)~s_snap->pal[i];
			const int r = c & 7, g = (c >> 3) & 7, bl = c >> 6;
			rbx_video.palette[i] = (uint32_t)(((r << 5) | (r << 2) | (r >> 1)) << 16 | ((g << 5) | (g << 2) | (g >> 1)) << 8 | bl * 0x55);
		}
	else
		memcpy(rbx_video.palette, s_prom_pens, sizeof(uint32_t) * (size_t)s_npens);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip, bits = s_joinem ? 3 : 2;
	for (int y = 0; y < s_vis_h; y++) {
		const int sy = s_vis_y0 + y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = flip ? 255 - x : x;
			int ly;
			if (s_joinem) {   // (a scroll a column: scrolly = -data; flipped as MAME's colscroll)
				const int s = -(int)s_snap->scroll[(lx >> 3) * 4];
				ly = flip ? 255 - ((sy - s) & 255) : (sy + s) & 255;
			} else
				ly = flip ? 255 - sy : sy;
			const int idx = (lx >> 3) * 32 + (31 - (ly >> 3));   // (tilemap_scan_cols_flipy)
			const uint8_t c = s_snap->cram[idx];
			uint32_t code;
			int color;
			if (s_joinem) {
				code = (uint32_t)(s_snap->vram[idx] + ((c & 3) << 8));
				color = ((c & 0x38) >> 3) | s_snap->palbank;
			} else {
				code = (uint32_t)(s_snap->vram[idx] + ((c & 0x18) << 5));
				color = c & 7;
			}
			d[x] = (uint16_t)((color << bits) + s_gfx.pix[rbx_wrap(code, s_gfx.count) * 64 + (ly & 7) * 8 + (lx & 7)]);
		}
	}
	if (s_m == J_STRIV)
		return;
	for (int offs = 0x7c; offs >= 0; offs -= 4) {
		const uint8_t *r = s_snap->spr + offs;
		int sy = r[0], sx = r[1];
		uint32_t code;
		int color;
		if (s_joinem) {
			code = (uint32_t)(r[2] | ((r[3] & 3) << 8));
			color = ((r[3] & 0x38) >> 3) | s_snap->palbank;
		} else {
			code = (uint32_t)(r[2] | ((r[3] & 8) << 5));
			color = r[3] & 7;
		}
		int flipx = (r[3] >> 7) & 1, flipy = (r[3] >> 6) & 1;
		if (flip) {
			sx = 248 - sx;
			sy = 248 - sy;
			flipx = !flipx;
			flipy = !flipy;
		}
		const uint8_t *t = s_gfx.pix + rbx_wrap(code, s_gfx.count) * 64;
		for (int yy = 0; yy < 8; yy++) {
			const int y = sy + yy - s_vis_y0;
			if (y < 0 || y >= s_vis_h)
				continue;
			const uint8_t *row = t + (flipy ? 7 - yy : yy) * 8;
			for (int xx = 0; xx < 8; xx++) {
				const int x = sx + xx;
				const uint8_t p = row[flipx ? 7 - xx : xx];
				if (p && x >= 0 && x < 256)
					bm[y * pitch + x] = (uint16_t)((color << bits) + p);
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->scroll, b.scroll, sizeof(b.scroll));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	s_snap->flip = b.flip;
	s_snap->palbank = b.palbank;
	rbx_video_frame_done();
}

// ---- frame ----
static void jk_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == 240) {
			vblank_capture();
			if (!s_joinem)
				b.main_irq = 1;
			else if (b.nmi_enable)
				z80_gen_nmi(&s_main);
		}
		if (s_joinem) {   // (the IRQ at 250 Hz)
			b.irq250_frac += 250000;
			if (b.irq250_frac >= (uint32_t)FPS_MHZ * LINES / 1) {
				b.irq250_frac -= (uint32_t)FPS_MHZ * LINES;
				b.main_irq = 1;
			}
		}
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&b.frac_m, CLOCK, FPS_MHZ, LINES), &b.main_irq, 1);
		z80_run(&s_sub, s_sub.cyc + (unsigned long)rbx_line_cycles(&b.frac_s, CLOCK, FPS_MHZ, LINES), &b.snd_irq, 1);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FPS_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay, ac, s_mix + s_mix_n, 2048 - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void jk_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	s_main.read_byte = main_r;
	s_main.write_byte = main_w;
	s_main.port_in = no_in;
	s_main.port_out = no_out;
	s_main.op_rom = s_op;
	z80_init(&s_sub);
	s_sub.read_byte = snd_r;
	s_sub.write_byte = snd_w;
	s_sub.port_in = snd_in;
	s_sub.port_out = snd_out;
	ay8910_reset(&s_ay);
	s_mix_n = 0;
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < J_COUNT; i++) {
		const size_t l = strlen(s_mnames[i]);
		if (!strncmp(machine, s_mnames[i], l) && (machine[l] == ':' || !machine[l]))
			return i;
	}
	return -1;
}
static int jk_supported(const char *machine) { return machine_of(machine) >= 0; }

static void jk_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gfx);
	free(s_snap);
	s_snap = NULL;
	free(s_op);
	s_op = NULL;
}

static uint8_t bitswap8(uint8_t v, int b7, int b6, int b5, int b4, int b3, int b2, int b1, int b0)
{
	return (uint8_t)(((v >> b7) & 1) << 7 | ((v >> b6) & 1) << 6 | ((v >> b5) & 1) << 5 | ((v >> b4) & 1) << 4 |
	                 ((v >> b3) & 1) << 3 | ((v >> b2) & 1) << 2 | ((v >> b1) & 1) << 1 | ((v >> b0) & 1));
}

static int jk_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_joinem = s_m >= J_LOVERBOY;
	s_vis_y0 = s_m == J_UNCLEPOO ? 8 : 16;
	s_vis_h = s_m == J_UNCLEPOO ? 240 : 224;
	s_npens = s_m == J_UNCLEPOO ? 256 : s_joinem ? 64 : 32;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	s_questions = rbx_region("questions", &s_q_size);
	uint32_t gs = 0, ps = 0;
	const uint8_t *gfx = rbx_region("gfx", &gs);
	uint8_t *prom = rbx_region("proms", &ps);
	{   // (ROM_LOAD_NIB_LOW / HIGH: the colour PROMs' nibbles, loaded apart by the core, put together)
		uint32_t ls = 0, hs = 0;
		const uint8_t *lo = rbx_region("proms:nib_low", &ls), *hi = rbx_region("proms:nib_high", &hs);
		for (uint32_t i = 0; prom && lo && hi && i < ps && i < ls && i < hs; i++)
			prom[i] = (uint8_t)((hi[i] & 0x0f) << 4 | (lo[i] & 0x0f));
	}
	if (!s_rom || !s_srom || !gfx || (s_joinem && (!prom || ps < (uint32_t)s_npens)) || (s_m == J_STRIV && !s_questions)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	const char *init = strchr(g->machine, ':');
	if (init && !strcmp(init + 1, "striv"))   // (init_striv: the program decrypted)
		for (uint32_t a = 0; a < 0x4000 && a < s_rom_size; a++) {
			const uint8_t d = s_rom[a];
			if (a & 4)
				s_rom[a] = bitswap8(d, 7, 2, 5, 1, 3, 6, 4, 0) ^ 1;
			else
				s_rom[a] = (a & 0x1000) ? bitswap8(d, 0, 2, 5, 1, 3, 6, 4, 7) ^ 0x81 : bitswap8(d, 0, 2, 5, 1, 3, 6, 4, 7);
		}
	if (init && !strcmp(init + 1, "loverboy")) {   // (init_loverboy: the start jump)
		s_rom[0x13] = 0x01;
		s_rom[0x12] = 0x9d;
	}
	s_op = NULL;
	if (init && !strcmp(init + 1, "treahunt")) {   // (the opcodes of 0x0000-0x3fff decrypted)
		s_op = (uint8_t *)malloc(0x10000);
		if (!s_op) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		for (uint32_t a = 0; a < 0x10000; a++)
			s_op[a] = a < s_rom_size ? s_rom[a] : 0xff;
		for (uint32_t a = 0; a < 0x4000 && a < s_rom_size; a++) {
			const uint8_t d = s_rom[a];
			if (a & 0x1000) {
				s_op[a] = bitswap8(d, 0, 2, 5, 1, 3, 6, 4, 7);
				if (!(a & 4))
					s_op[a] ^= 0x81;
			} else
				s_op[a] = bitswap8(d, 7, 2, 5, 1, 3, 6, 4, 0) ^ 0x81;
		}
	}
	if (s_joinem)
		for (int i = 0; i < s_npens; i++) {
			const uint8_t c = prom[i];
			const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
			const int gg = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
			const int bl = 0x52 * ((c >> 6) & 1) + 0xad * ((c >> 7) & 1);
			s_prom_pens[i] = (uint32_t)(r << 16 | gg << 8 | bl);
		}
	{
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		const int planes = s_joinem ? 3 : 2;
		const uint32_t part = gs / (uint32_t)planes;
		const uint32_t pl[3] = { 0, part * 8, part * 16 };
		const rbx_gfx_layout l = { 8, 8, planes, pl, x8, y8, 64 };
		if (rbx_gfx_decode(&s_gfx, &l, gfx, part)) {
			rbx_fail("%s: out of memory", g->set);
			jk_exit();
			return -1;
		}
	}
	static const char *const pn[6] = { "DSW1", "DSW2", "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(pn[i]);
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 256, 4, 0);
	s_ay.port_a_read = ay_porta;
	s_ay.port_b_read = ay_portb;
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(256, s_vis_h, s_npens)) {
		rbx_fail("%s: out of memory", g->set);
		jk_exit();
		return -1;
	}
	jk_reset();
	return 0;
}

static int jk_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "jack", &b, (uint32_t)offsetof(struct jack_state, state_end));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		m.read_byte = main_r;
		m.write_byte = main_w;
		m.port_in = no_in;
		m.port_out = no_out;
		m.op_rom = s_op;
		s.read_byte = snd_r;
		s.write_byte = snd_w;
		s.port_in = snd_in;
		s.port_out = snd_out;
		s_main = m;
		s_sub = s;
	}
	return rc ? -1 : 0;
}

static int jk_save(void *ctx) { return jk_state(ctx, 0); }
static int jk_load(void *ctx) { return jk_state(ctx, 1); }

const rbx_driver rbx_drv_jack = { "Cinematronics Jack", jk_init, jk_exit, jk_reset, jk_frame, jk_save, jk_load,
                                  jk_supported, jk_render, NULL };
