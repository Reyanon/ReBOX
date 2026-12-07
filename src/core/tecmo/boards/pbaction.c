/*  Tehkan Pinball Action. Ported from MAME 0.289 src/mame/tecmo/pbaction.cpp (BSD-3-Clause, copyright-holders:
    Nicola Salmoria).
    A Z80 at 4 MHz (NMI at vblank while enabled, the line held until the mask is written 0; sets 2-4 a Sega 315-5128
    with its opcodes decrypted, set 2's data bits swapped first), a Z80 at 3 MHz with a Z80 CTC on its daisy chain (a
    sound command: the latch and a pulse on the CTC's TRG0) and three AY-3-8910 at 1.5 MHz. A 32x32 background of
    4bpp 8x8 tiles, 32 sprites of 16x16 or 32x32 (3bpp), a 32x32 foreground of 3bpp tiles (pen 0 clear), both layers
    scrolled by e606; 256 colours of palette RAM (xBGR 444).
    The Tecfri set's score display board (two Z80s, a CTC, the 7-segment digits) is not emulated: the main CPU reads 0
    from it, as MAME's subcpu_r, so the game runs the same without it.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/segacrpt.h"
#include "../../machine/z80ctc.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_HZ 4000000
#define SND_HZ 3000000
#define AY_HZ 1500000
#define FPS_MHZ 60000
#define VTOTAL 256
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)

enum { M_PBACTION, M_PBACTIONX, M_PBACTIONT };

static int s_machine, s_prot;            // (s_prot: pbaction2's read of c000)
static uint8_t *s_rom, *s_srom, *s_opcodes;
static uint32_t s_rom_size, s_srom_size;
static rbx_gfx s_fgt, s_bgt, s_spr, s_spr2;
static z80 s_m, s_s;
static z80ctc_t s_ctc;
static ay8910_t s_ay[3];
static int s_port[5];   // P1 P2 SYSTEM DSW1 DSW2
static int64_t s_run_base;   // the sound CPU's time = s_run_base + its cycle count (rebased as it grows)
static int s_live;      // the sound CPU's IRQ line as z80_run sees it (its HOLD clears it when the interrupt is taken)
static int32_t s_mix[2048];
static int s_mix_n;

static struct pba_state {
	uint8_t ram[0x1000], vram[2][0x400], cram[2][0x400], spr[0x80], pal[0x200], sram[0x800];
	uint8_t latch, nmi_mask, nmi_line, flip;
	int16_t scroll;
	int32_t snd_line;
	int irq_m;
	uint64_t frac_m, frac_s, frac_a;
	int64_t mclk, sclk, ctc_time;
	uint8_t state_end;
} t;

static struct { uint8_t vram[2][0x400], cram[2][0x400], spr[0x80], pal[0x200], flip; int16_t scroll; } *s_snap;

// ---- the CTC and the daisy chain (as midway/boards/mcr.c) ----
static void ctc_advance_to(int64_t when)
{
	if (when > t.ctc_time) {
		z80ctc_advance(&s_ctc, (int32_t)(when - t.ctc_time));
		t.ctc_time = when;
	}
}

static void ctc_intr(void *u, int state)
{
	(void)u;
	t.snd_line = state;
	s_live = state;
	s_s.int_pending = state != 0;
	s_s.int_data = z80ctc_irq_vector(&s_ctc);
}

static void check_ack(void)
{
	if (t.snd_line && !s_live) {
		z80ctc_irq_ack(&s_ctc);
		s_s.int_data = z80ctc_irq_vector(&s_ctc);
	}
}

static void snd_reti(z80 *z)
{
	if (z != &s_s)
		return;
	check_ack();
	ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
	z80ctc_irq_reti(&s_ctc);
	z80_break = 1;
}

// ---- main CPU ----
static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xd000) {
		if (s_prot && a == 0xc000 && s_m.pc == 0xab80) return 0;   // (pbaction2_prot_kludge_r)
		return t.ram[a & 0xfff];
	}
	if (a < 0xd400) return t.vram[1][a & 0x3ff];
	if (a < 0xd800) return t.cram[1][a & 0x3ff];
	if (a < 0xdc00) return t.vram[0][a & 0x3ff];
	if (a < 0xe000) return t.cram[0][a & 0x3ff];
	if (a < 0xe080) return t.spr[a & 0x7f];
	if (a >= 0xe400 && a < 0xe600) return t.pal[a & 0x1ff];
	switch (a) {
	case 0xe600: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xe601: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xe602: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xe604: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xe605: return (uint8_t)rbx_port_read(s_port[4]);
	default: return 0;
	}
}

static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xd000) { t.ram[a & 0xfff] = v; return; }
	if (a < 0xd400) { t.vram[1][a & 0x3ff] = v; return; }
	if (a < 0xd800) { t.cram[1][a & 0x3ff] = v; return; }
	if (a < 0xdc00) { t.vram[0][a & 0x3ff] = v; return; }
	if (a < 0xe000) { t.cram[0][a & 0x3ff] = v; return; }
	if (a < 0xe080) { t.spr[a & 0x7f] = v; return; }
	if (a >= 0xe400 && a < 0xe600) { t.pal[a & 0x1ff] = v; return; }
	switch (a) {
	case 0xe600:   // (nmi_mask_w)
		t.nmi_mask = v & 1;
		if (!t.nmi_mask) t.nmi_line = 0;
		break;
	case 0xe604: t.flip = v & 1; break;
	case 0xe606:   // (scroll_w: data - 3, negated when flipped)
		t.scroll = (int16_t)(v - 3);
		if (t.flip) t.scroll = (int16_t)-t.scroll;
		break;
	case 0xe800:   // (sh_command_w: the latch and a pulse on TRG0)
		t.latch = v;
		z80ctc_trg(&s_ctc, 0, 0);
		z80ctc_trg(&s_ctc, 0, 1);
		break;
	default: break;
	}
}

static uint8_t m_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }   // (pbactiont: subcpu_r)
static void m_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0x4000 && a < 0x4800) return t.sram[a & 0x7ff];
	if (a == 0x8000) {
		if (s_machine == M_PBACTION) {   // (sound_data_r: the IRQ line cleared)
			t.snd_line = 0;
			s_live = 0;
		}
		return t.latch;
	}
	return 0;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4800) t.sram[a & 0x7ff] = v;
	else if (a == 0xffff && s_machine == M_PBACTION) {   // (sound_irq_ack_w)
		t.snd_line = 0;
		s_live = 0;
	}
}
static uint8_t s_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p < 4) {
		ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
		return z80ctc_read(&s_ctc, p);
	}
	return 0xff;
}
static void s_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p < 4) {
		ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
		z80ctc_write(&s_ctc, p, v);
	} else if (p >= 0x10 && p <= 0x31 && (p & 0x0e) == 0) {
		const int c = (p >> 4) - 1;
		ay8910_write(&s_ay[c], p & 1, v);
	}
}

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = pal[i * 2] | pal[i * 2 + 1] << 8;   // (xBGR 444, little-endian)
	const unsigned r = v & 15, g = (v >> 4) & 15, bl = (v >> 8) & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

static void draw_spr(uint16_t *bm, int pitch, const rbx_gfx *g, uint32_t code, int color, int fx, int fy, int sx, int sy)
{
	const int w = g->width, h = g->height;
	const uint8_t *src = g->pix + (size_t)(code % g->count) * (size_t)(w * h);
	for (int y = 0; y < h; y++) {
		const int dy = sy + y;
		if (dy < VBEND || dy >= VBSTART) continue;
		const uint8_t *row = src + (fy ? h - 1 - y : y) * w;
		uint16_t *d = bm + (dy - VBEND) * pitch;
		for (int x = 0; x < w; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx > 255) continue;
			const uint8_t p = row[fx ? w - 1 - x : x];
			if (p) d[dx] = (uint16_t)(color * 8 + p);
		}
	}
}

static void pba_render(void)
{
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->flip, sc = s_snap->scroll;
	// the background (opaque, flip y from bit 7)
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fl ? 255 - y : y;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = ((fl ? 255 - x : x) + sc) & 255;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t attr = s_snap->cram[0][ti];
			const uint32_t code = s_snap->vram[0][ti] + 0x10u * (attr & 0x70);
			const int py = attr & 0x80 ? 7 - (ly & 7) : (ly & 7);
			d[x] = (uint16_t)(128 + (attr & 7) * 16 + s_bgt.pix[(size_t)(code % s_bgt.count) * 64 + py * 8 + (lx & 7)]);
		}
	}
	// the sprites (a double one hides the one before it)
	for (int offs = 0x80 - 4; offs >= 0; offs -= 4) {
		const uint8_t *s = s_snap->spr + offs;
		if (offs > 0 && (s[-4] & 0x80))
			continue;
		const int big = s[0] & 0x80;
		int sx = s[3], sy = big ? 225 - s[2] : 241 - s[2];
		int fx = (s[1] >> 6) & 1, fy = (s[1] >> 7) & 1;
		if (fl) {
			sx = big ? 224 - sx : 240 - sx;
			sy = big ? 225 - sy : 241 - sy;
			fx = !fx;
			fy = !fy;
		}
		draw_spr(bm, pitch, big ? &s_spr2 : &s_spr, s[0], s[1] & 0x0f, fx, fy, sx + (fl ? sc : -sc), sy);
	}
	// the foreground (pen 0 clear, both flips)
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fl ? 255 - y : y;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = ((fl ? 255 - x : x) + sc) & 255;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t attr = s_snap->cram[1][ti];
			const uint32_t code = s_snap->vram[1][ti] + 0x10u * (attr & 0x30);
			const int px = attr & 0x40 ? 7 - (lx & 7) : (lx & 7), py = attr & 0x80 ? 7 - (ly & 7) : (ly & 7);
			const uint8_t p = s_fgt.pix[(size_t)(code % s_fgt.count) * 64 + py * 8 + px];
			if (p) d[x] = (uint16_t)((attr & 0x0f) * 8 + p);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	memcpy(s_snap->cram, t.cram, sizeof(t.cram));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	s_snap->flip = t.flip;
	s_snap->scroll = t.scroll;
	rbx_video_frame_done();
}

// ---- frame (from scanline 0; the picture and the NMI at line 240) ----
static void run_main(void)
{
	if ((long)(s_m.cyc - (unsigned long)t.mclk) >= 0)
		return;
	z80_run(&s_m, (unsigned long)t.mclk, &t.irq_m, 1);
}

static void run_sound(void)
{
	// (the sound CPU's cycles are t.ctc_time's clock: s_run_base maps one to the other)
	if (s_s.cyc > 0x40000000ul) {
		s_s.cyc -= 0x40000000ul;
		s_run_base += 0x40000000;
	}
	while (s_run_base + (int64_t)s_s.cyc < t.sclk) {
		ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
		int64_t stop = t.sclk;
		const int32_t nx = z80ctc_next(&s_ctc);
		if (nx != INT32_MAX && t.ctc_time + nx < stop)
			stop = t.ctc_time + nx;
		if (stop <= t.ctc_time)
			stop = t.ctc_time + 1;
		s_live = t.snd_line;
		s_s.int_data = z80ctc_irq_vector(&s_ctc);
		z80_break = 0;
		z80_run(&s_s, (unsigned long)(stop - s_run_base), &s_live, 1);
		z80_break = 0;
		check_ack();
	}
	ctc_advance_to(s_run_base + (int64_t)s_s.cyc);
}

static void pba_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	z80_reti_hook = snd_reti;
	for (int i = 0; i < VTOTAL; i++) {
		if (i == VBSTART) {
			vblank_capture();
			if (t.nmi_mask && !t.nmi_line) {   // (vblank_irq: the NMI line asserted)
				t.nmi_line = 1;
				z80_gen_nmi(&s_m);
				z80_check_interrupts(&s_m, 0);
			}
		}
		t.mclk += rbx_line_cycles(&t.frac_m, MAIN_HZ, FPS_MHZ, VTOTAL);
		t.sclk += rbx_line_cycles(&t.frac_s, SND_HZ, FPS_MHZ, VTOTAL);
		run_main();
		run_sound();
		const int n = rbx_line_cycles(&t.frac_a, AY_HZ, FPS_MHZ, VTOTAL);
		int32_t buf[32];
		memset(buf, 0, sizeof(buf));
		int k = 0;
		for (int c = 0; c < 3; c++)
			k = ay8910_render(&s_ay[c], (uint32_t)n, buf, 32);
		for (int j = 0; j < k && s_mix_n < 2048; j++)
			s_mix[s_mix_n++] = buf[j];
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z, int main)
{
	z80_init(z);
	z->read_byte = main ? m_rd : s_rd;
	z->write_byte = main ? m_wr : s_wr;
	z->port_in = main ? m_in : s_in;
	z->port_out = main ? m_out : s_out;
	z->userdata = NULL;
	z->op_rom = main ? s_opcodes : NULL;
	z->int_data = 0xff;
}

static void pba_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	cpu_setup(&s_m, 1);
	cpu_setup(&s_s, 0);
	s_run_base = 0;
	s_live = 0;
	z80ctc_reset(&s_ctc);
	for (int c = 0; c < 3; c++)
		ay8910_reset(&s_ay[c]);
	s_mix_n = 0;
}

static int find_machine(const char *m)
{
	if (!strcmp(m, "pbaction")) return M_PBACTION;
	if (!strcmp(m, "pbactionx")) return M_PBACTIONX;
	if (!strcmp(m, "pbactiont")) return M_PBACTIONT;
	return -1;
}
static int pba_supported(const char *m) { return find_machine(m) >= 0; }

static void pba_exit(void)
{
	rbx_video_wait_idle();
	z80_reti_hook = NULL;
	rbx_gfx_free(&s_fgt); rbx_gfx_free(&s_bgt); rbx_gfx_free(&s_spr); rbx_gfx_free(&s_spr2);
	free(s_snap); s_snap = NULL;
	free(s_opcodes); s_opcodes = NULL;
}

static int decode_planes(rbx_gfx *g, const uint8_t *rom, uint32_t len, int nplanes, int w, uint32_t start, uint32_t count)
{
	// (charlayout1/2, spritelayout1/2: the planes a third / a quarter of the region apart, MSB plane first)
	uint32_t planes[4], xo[32], yo[32];
	const uint32_t frac = len / (uint32_t)nplanes * 8;
	for (int p = 0; p < nplanes; p++)
		planes[p] = start * 8 + frac * (uint32_t)p;
	for (int i = 0; i < 8; i++) {
		for (int q = 0; q < w / 8; q++) {
			// (8: STEP8; 16: +64 bits for the right half; 32: +256 for the second pair, 128 / 512 down)
			static const uint32_t xq[4] = { 0, 64, 256, 320 }, yq[4] = { 0, 128, 512, 640 };
			xo[q * 8 + i] = xq[q] + (uint32_t)i;
			yo[q * 8 + i] = yq[q] + (uint32_t)i * 8;
		}
	}
	const rbx_gfx_layout l = { w, w, nplanes, planes, xo, yo, (uint32_t)(w * w) };
	// (count elements: decoded from a copy as long as the layout needs)
	return rbx_gfx_decode(g, &l, rom, count * (uint32_t)(w * w) / 8);
}

static int pba_init(const rbx_game *g)
{
	uint32_t fs = 0, bs = 0, ss = 0;
	s_machine = find_machine(g->machine);
	s_prot = !strcmp(g->set, "pbaction2");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	const uint8_t *fg = rbx_region("fgchars", &fs), *bg = rbx_region("bgchars", &bs), *sp = rbx_region("sprites", &ss);
	if (s_machine < 0 || !s_rom || s_rom_size < 0xc000 || !s_srom || !fg || !bg || !sp) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || decode_planes(&s_fgt, fg, fs, 3, 8, 0, fs / 3 / 8) || decode_planes(&s_bgt, bg, bs, 4, 8, 0, bs / 4 / 8) ||
	    decode_planes(&s_spr, sp, ss, 3, 16, 0, ss / 3 / 32) || decode_planes(&s_spr2, sp, ss, 3, 32, 0x1000, ss / 6 / 128)) {
		rbx_fail("%s: out of memory", g->set);
		pba_exit();
		return -1;
	}
	if (s_machine == M_PBACTIONX) {
		if (s_prot)   // (init_pbaction2: bitswap<8>(7, 6, 5, 4, 1, 2, 3, 0))
			for (uint32_t i = 0; i < 0xc000; i++) {
				const uint8_t v = s_rom[i];
				s_rom[i] = (uint8_t)((v & 0xf1) | ((v >> 1) & 1) << 3 | ((v >> 2) & 1) << 2 | ((v >> 3) & 1) << 1);
			}
		s_opcodes = calloc(1, 0x10000);
		if (!s_opcodes || segacrpt_decode("315-5128", s_rom, s_opcodes)) {
			rbx_fail("%s: out of memory", g->set);
			pba_exit();
			return -1;
		}
		memcpy(s_opcodes + 0x8000, s_rom + 0x8000, 0x4000);
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	for (int c = 0; c < 3; c++)   // (0.25 each)
		ay8910_init(&s_ay[c], AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 64, 4, 0);
	memset(&s_ctc, 0, Z80CTC_STATE_OFFSET);
	s_ctc.intr = ctc_intr;
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(256, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		pba_exit();
		return -1;
	}
	pba_reset();
	return 0;
}

static int pba_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int64_t base = s_run_base;
	int rc = rbx_state_io(ctx, "pba", &t, (uint32_t)offsetof(struct pba_state, state_end));
	rc |= rbx_state_io(ctx, "pba_base", &base, sizeof(base));
	z80 *zs[2] = { &s_m, &s_s };
	static const char *const tag[2] = { "main", "snd" };
	for (int i = 0; i < 2; i++) {
		z80 z = *zs[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			const z80 keep = *zs[i];
			z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
			z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = keep.op_rom;
			*zs[i] = z;
		}
	}
	rc |= rbx_state_io(ctx, "ctc", (uint8_t *)&s_ctc + Z80CTC_STATE_OFFSET, (uint32_t)Z80CTC_STATE_SIZE);
	static const char *const at[3] = { "ay0", "ay1", "ay2" };
	for (int c = 0; c < 3; c++)
		rc |= rbx_state_io(ctx, at[c], &s_ay[c], ay8910_state_size());
	if (!rc && load) {
		s_run_base = base;
		s_live = t.snd_line;
	}
	return rc ? -1 : 0;
}
static int pba_save(void *ctx) { return pba_state(ctx, 0); }
static int pba_load(void *ctx) { return pba_state(ctx, 1); }

const rbx_driver rbx_drv_pbaction = { "Tehkan Pinball Action", pba_init, pba_exit, pba_reset, pba_frame, pba_save, pba_load,
                                      pba_supported, pba_render, NULL };
