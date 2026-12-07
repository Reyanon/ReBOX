/*  Sanritsu Mermaid hardware: Mermaid, Yachtsman, Rougien.
    Ported from MAME 0.289 src/mame/sanritsu/mermaid.cpp, mermaid_v.cpp, mermaid.h (BSD-3-Clause,
    copyright-holders: Zsolt Vasvari).
    One Z80 at 3.072 MHz, the vblank NMI (masked by a LS259 bit; the line stays up until the mask is cleared), two
    AY-3-8910 at 1.5 MHz written together through two enable bits. Rougien: an MSM5205 (384 kHz, 1/96 4-bit) fed by
    a 12-stage ripple counter over a banked ADPCM ROM. Screen: 256 x 224 of 256 x 256 at 60 Hz: a 1-bit background
    tilemap and a 2-bit foreground one (both with 32 column scrolls), 16 sprites of 16 x 16 clipped to the 26-column
    play area, the Mermaid sea mask (a line toggled by the background pens), the Rougien split background. The
    hardware collision register is MAME's vblank check (sprite against sprite, foreground and background pixels).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5205.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3072000u
#define LINES 256
#define LINE_CYC 200              // 3.072 MHz / 60 / 256
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define AY_HZ 1500000u
#define AY_DIV 4
#define NPENS 0x44

static int s_rougien;
static uint8_t *s_rom, *s_proms, *s_adpcm;
static uint32_t s_rom_size, s_adpcm_size;
static rbx_gfx s_fg, s_spr, s_bg;
static int s_port[3];
static z80 s_cpu;
static const uint8_t *s_map[256];
static ay8910_t s_ay[2];
static msm5205_t s_msm;
static int32_t s_mix[1024];
static uint8_t s_ind[NPENS];      // pen -> indirect colour (0x40: the background colour)

static struct mermaid_state {
	uint8_t ram[0x800], vram2[0x400], vram[0x400], cram[0x400], bgscroll[0x20], fgscroll[0x20], spr[0x40];
	uint8_t latch1, latch2;       // the two LS259
	uint8_t coll;                 // the collision bits (1 = hit) of the last vblank
	uint8_t nmi_line;
	uint8_t adpcm_idle, adpcm_trigger, adpcm_rom_sel, adpcm_data;
	uint16_t ctr_count;           // the ripple counter (12 stages)
	uint8_t ctr_clk, ctr_reset;
	uint32_t msm_acc;
	int irq;
	unsigned long t;
	uint8_t state_end;
} *b;   // (calloc: ADR-040)

static struct {
	uint8_t vram2[0x400], vram[0x400], cram[0x400], bgscroll[0x20], fgscroll[0x20], spr[0x40];
	uint8_t latch1, latch2;
} *s_snap;

#define FLIPX(l1) (((l1) >> 5) & 1)
#define FLIPY(l1) (((l1) >> 6) & 1)

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }

// ---- the tilemaps and sprites, from a state (live for the collision check, the snapshot for the picture) ----
typedef struct {
	const uint8_t *vram2, *vram, *cram, *bgscroll, *fgscroll, *spr;
	uint8_t latch1, latch2;
	uint32_t fg_off;   // (the bank bits modulo the foreground chars: added to codes below 0x400, no division a pixel)
} view_t;

static inline int bank_bits(const view_t *v)   // (rougien_gfxbank1 * 0x2800 | rougien_gfxbank2 * 0x2400)
{
	return (((v->latch2 >> 4) & 1) ? 0x2800 : 0) | (((v->latch2 >> 5) & 1) ? 0x2400 : 0);
}

// the background's pen at screen (x, y): column-scrolled, the whole tilemap mirrored by the flip bits
static inline uint8_t bg_pix(const view_t *v, int x, int y)
{
	const int lx = FLIPX(v->latch1) ? 255 - x : x;
	const int col = lx >> 3;
	const int ly = ((FLIPY(v->latch1) ? 255 - y : y) + v->bgscroll[col]) & 255;
	const uint32_t code = (uint32_t)(v->vram2[(ly >> 3) * 32 + col] | (((v->latch2 >> 1) & 1) && !s_rougien ? 0x100 : 0));
	const uint8_t p = s_bg.pix[(code & (s_bg.count - 1)) * 64 + (ly & 7) * 8 + (lx & 7)];   // (512 chars)
	return (uint8_t)(0x40 + (col >= 26 ? 0 : 2) + p);
}

// the foreground's pen at screen (x, y), 0 = transparent
static inline uint8_t fg_pix(const view_t *v, int x, int y)
{
	const int lx = FLIPX(v->latch1) ? 255 - x : x;
	const int col = lx >> 3;
	const int ly = ((FLIPY(v->latch1) ? 255 - y : y) + v->fgscroll[col]) & 255;
	const int idx = (ly >> 3) * 32 + col;
	const uint8_t attr = v->cram[idx];
	uint32_t code = (uint32_t)(v->vram[idx] + ((attr & 0x30) << 4)) + v->fg_off;
	if (code >= s_fg.count)
		code -= s_fg.count;
	const int px = (attr & 0x40) ? 7 - (lx & 7) : (lx & 7), py = (attr & 0x80) ? 7 - (ly & 7) : (ly & 7);
	const uint8_t p = s_fg.pix[code * 64 + py * 8 + px];
	return p ? (uint8_t)((attr & 0x0f) * 4 + p) : 0;
}

typedef struct {
	uint32_t code;
	int color, flipx, flipy, sx, sy, coll;
} spr_t;

static void sprite_of(const view_t *v, int offs, spr_t *s)
{
	const uint8_t *sp = v->spr + offs;
	const int attr = sp[2];
	s->code = (uint32_t)(((sp[0] & 0x3f) | (((attr & 0x30) >> 4) << 6)) | bank_bits(v)) % s_spr.count;
	s->color = attr & 0x0f;
	s->coll = (attr & 0xc0) >> 6;
	s->flipx = (sp[0] >> 6) & 1;
	s->flipy = (sp[0] >> 7) & 1;
	s->sx = sp[3] + 1;
	s->sy = 240 - sp[1];
	if (s->sx >= 0xf0)
		s->sx -= 256;
	if (FLIPX(v->latch1)) {
		s->flipx = !s->flipx;
		s->sx = 240 - s->sx;
	}
	if (FLIPY(v->latch1)) {
		s->flipy = !s->flipy;
		s->sy = 240 - s->sy;
	}
}

// gfx_element::transpen (pen 0) into a buffer whose (0, 0) is screen (bx, by), clipped to [x0, x1] x [y0, y1]
static void spr_draw(const spr_t *s, int color, uint16_t *buf, int pitch, int bx, int by, int x0, int x1, int y0, int y1)
{
	const uint8_t *g = s_spr.pix + s->code * 256;
	for (int yy = 0; yy < 16; yy++) {
		const int y = s->sy + yy;
		if (y < y0 || y > y1)
			continue;
		const uint8_t *r = g + (s->flipy ? 15 - yy : yy) * 16;
		uint16_t *d = buf + (y - by) * pitch - bx;
		for (int xx = 0; xx < 16; xx++) {
			const int x = s->sx + xx;
			if (x < x0 || x > x1)
				continue;
			const uint8_t p = r[s->flipx ? 15 - xx : xx];
			if (p)
				d[x] = (uint16_t)(color * 4 + p);
		}
	}
}

// ---- the collision check at the vblank (collision_update) ----
static int coll_check(const uint16_t *h1, const uint16_t *h2, int n)
{
	for (int i = 0; i < n; i++)
		if ((s_ind[h1[i]] & 0x3f) && (s_ind[h2[i]] & 0x3f))
			return 1;
	return 0;
}

static void collision_update(void)
{
	view_t v = { b->vram2, b->vram, b->cram, b->bgscroll, b->fgscroll, b->spr, b->latch1, b->latch2, 0 };
	v.fg_off = (uint32_t)bank_bits(&v) % s_fg.count;
	uint16_t h1[256], h2[256];
	uint8_t bits = 0;
	// (pass 0: coll 1 against the background, the foreground and the coll 0 sprites; pass 1: coll 2 against coll 0;
	// pass 2: coll 1 against coll 2)
	static const int want[3] = { 1, 2, 1 }, other[3] = { 0, 0, 2 }, bit[3] = { 0x01, 0x08, 0x40 };
	for (int pass = 0; pass < 3; pass++)
		for (int offs = 0x40 - 4; offs >= 0; offs -= 4) {
			spr_t s;
			sprite_of(&v, offs, &s);
			if (s.coll != want[pass])
				continue;
			int x0 = s.sx, x1 = s.sx + 15, y0 = s.sy, y1 = s.sy + 15;
			if (x0 < 0) x0 = 0;
			if (x1 > 255) x1 = 255;
			if (y0 < VIS_Y0) y0 = VIS_Y0;
			if (y1 > VIS_Y0 + VIS_H - 1) y1 = VIS_Y0 + VIS_H - 1;
			if (x0 > x1 || y0 > y1)
				continue;
			const int w = x1 - x0 + 1, n = w * (y1 - y0 + 1);
			if (pass == 0) {
				// sprite - background
				memset(h2, 0, sizeof(uint16_t) * (size_t)n);
				for (int y = y0; y <= y1; y++)
					for (int x = x0; x <= x1; x++)
						h1[(y - y0) * w + x - x0] = bg_pix(&v, x, y);
				spr_draw(&s, 0, h2, w, x0, y0, x0, x1, y0, y1);
				if (coll_check(h1, h2, n))
					bits |= 0x04;
				// sprite - foreground
				for (int y = y0; y <= y1; y++)
					for (int x = x0; x <= x1; x++)
						h1[(y - y0) * w + x - x0] = fg_pix(&v, x, y);
				if (coll_check(h1, h2, n))
					bits |= 0x02;
			}
			// sprite - sprite
			memset(h1, 0, sizeof(uint16_t) * (size_t)n);
			memset(h2, 0, sizeof(uint16_t) * (size_t)n);
			for (int o2 = 0x40 - 4; o2 >= 0; o2 -= 4) {
				if (o2 == offs)
					continue;
				spr_t s2;
				sprite_of(&v, o2, &s2);
				if (s2.coll == other[pass])
					spr_draw(&s2, 0, h1, w, x0, y0, x0, x1, y0, y1);
			}
			spr_draw(&s, 0, h2, w, x0, y0, x0, x1, y0, y1);
			if (coll_check(h1, h2, n))
				bits |= (uint8_t)bit[pass];
		}
	b->coll = bits;
}

// ---- the picture ----
static void me_render(void)
{
	for (int i = 0; i < NPENS; i++) {
		const int c = s_ind[i];
		if (c == 0x40) {
			rbx_video.palette[i] = s_rougien ? 0 : 0x0000ff;
			continue;
		}
		const uint8_t p = s_proms[c];
		const int r = 0x21 * (p & 1) + 0x47 * ((p >> 1) & 1) + 0x97 * ((p >> 2) & 1);
		const int g = 0x21 * ((p >> 3) & 1) + 0x47 * ((p >> 4) & 1) + 0x97 * ((p >> 5) & 1);
		const int bl = 0x47 * ((p >> 6) & 1) + 0x97 * ((p >> 7) & 1);
		rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	view_t v = { s_snap->vram2, s_snap->vram, s_snap->cram, s_snap->bgscroll, s_snap->fgscroll, s_snap->spr,
	             s_snap->latch1, s_snap->latch2, 0 };
	v.fg_off = (uint32_t)bank_bits(&v) % s_fg.count;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int mask = !s_rougien && (v.latch2 & 1);
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		uint16_t *d = bm + y * pitch;
		if (s_rougien) {   // (the split background: rows 192.. then 254 down)
			const int by = sy >= 64 ? 256 - 2 - (sy - 64) : 256 - 64 + sy;
			for (int x = 0; x < VIS_W; x++)
				d[x] = bg_pix(&v, x, by);
		} else if (mask) {
			for (int x = 0; x < VIS_W; x++)
				d[x] = x < 26 * 8 ? 0x42 : 0x40;
		} else
			for (int x = 0; x < VIS_W; x++)
				d[x] = bg_pix(&v, x, sy);
		for (int x = 0; x < VIS_W; x++) {
			const uint8_t p = fg_pix(&v, x, sy);
			if (p)
				d[x] = p;
		}
	}
	// the sprites, clipped to the play area
	const int cx0 = FLIPX(v.latch1) ? 6 * 8 : 0, cx1 = FLIPX(v.latch1) ? 31 * 8 - 1 : 26 * 8 - 1;
	for (int offs = 0x40 - 4; offs >= 0; offs -= 4) {
		spr_t s;
		sprite_of(&v, offs, &s);
		spr_draw(&s, s.color, bm, pitch, 0, VIS_Y0, cx0, cx1, VIS_Y0, VIS_Y0 + VIS_H - 1);
	}
	if (mask) {   // the sea: off until a background pen with bit 0 toggles it on (to column 26)
		for (int y = 0; y < VIS_H; y++) {
			uint16_t *d = bm + y * pitch;
			int on = 0;
			for (int x = 0; x < 26 * 8; x++) {
				if (bg_pix(&v, x, y + VIS_Y0) & 1)
					on = !on;
				if (!on)
					d[x] = 0x40;
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram2, b->vram2, 0x400);
	memcpy(s_snap->vram, b->vram, 0x400);
	memcpy(s_snap->cram, b->cram, 0x400);
	memcpy(s_snap->bgscroll, b->bgscroll, 0x20);
	memcpy(s_snap->fgscroll, b->fgscroll, 0x20);
	memcpy(s_snap->spr, b->spr, 0x40);
	s_snap->latch1 = b->latch1;
	s_snap->latch2 = b->latch2;
	rbx_video_frame_done();
}

// ---- Rougien's ADPCM: the ripple counter over the ROM bank, two nibbles a byte ----
static void adpcm_data_w(uint8_t data)
{
	b->adpcm_data = data;
	msm5205_data_w(&s_msm, b->adpcm_trigger ? (data & 0x0f) : (data & 0xf0) >> 4);
}

static void ctr_set(uint16_t c)
{
	b->ctr_count = c;
	const uint32_t a = ((uint32_t)b->adpcm_rom_sel << 12) | c;
	adpcm_data_w(a < s_adpcm_size ? s_adpcm[a] : 0);
}

static void ctr_clock(int state)
{
	if (b->ctr_clk && !state && !b->ctr_reset)
		ctr_set((uint16_t)((b->ctr_count + 1) & 0xfff));
	b->ctr_clk = (uint8_t)state;
}

static void ctr_reset(int state)
{
	if (state && !b->ctr_reset) {
		b->ctr_reset = 1;
		if (b->ctr_count)
			ctr_set(0);
	} else if (!state)
		b->ctr_reset = 0;
}

static void rougien_vck(void)   // rougien_adpcm_int (the rising VCK)
{
	b->adpcm_trigger ^= 1;
	msm5205_data_w(&s_msm, b->adpcm_trigger ? (b->adpcm_data & 0x0f) : (b->adpcm_data & 0xf0) >> 4);
	ctr_clock(b->adpcm_trigger);
	if (!b->adpcm_trigger && !b->ctr_count) {
		b->adpcm_idle = 1;
		msm5205_reset_w(&s_msm, 1);
		ctr_reset(1);
	}
}

// ---- the CPU ----
static void latch_w(int which, int bit, int d)
{
	uint8_t *l = which ? &b->latch2 : &b->latch1;
	if (((*l >> bit) & 1) == d)
		return;
	*l = (uint8_t)((*l & ~(1 << bit)) | (d << bit));
	if (!which) {
		if (bit == 7 && !d)
			b->nmi_line = 0;   // nmi_mask_w: the line cleared
		else if (bit == 2 && d && s_rougien) {   // rougien_sample_playback_w
			b->adpcm_idle = 0;
			msm5205_reset_w(&s_msm, 0);
			ctr_reset(0);
		}
	} else if (s_rougien && (bit == 2 || bit == 3))   // rougien_sample_rom_hi_w / lo_w
		b->adpcm_rom_sel = (uint8_t)(bit == 3 ? (d | (b->adpcm_rom_sel & 2)) : ((d << 1) | (b->adpcm_rom_sel & 1)));
}

static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xa000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0xc000 && a < 0xc800) return b->ram[a & 0x7ff];
	if (a >= 0xc800 && a < 0xd000) return b->vram2[a & 0x3ff];
	if (a >= 0xd000 && a < 0xd400) return b->vram[a & 0x3ff];
	if (a >= 0xd800 && a < 0xd820) return b->bgscroll[a & 0x1f];
	if (a >= 0xd840 && a < 0xd860) return b->fgscroll[a & 0x1f];
	if (a >= 0xd880 && a < 0xd8c0) return b->spr[a & 0x3f];
	if (a >= 0xdc00) {
		if (a < 0xe000) return b->cram[a & 0x3ff];
		if (a == 0xe000) return port(0);
		if (a == 0xe800) return port(1);
		if (a == 0xf000) return port(2);
		if (a == 0xf800) return (uint8_t)~b->coll;   // (active low)
	}
	return 0;
}

static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800) b->ram[a & 0x7ff] = v;
	else if (a >= 0xc800 && a < 0xd000) b->vram2[a & 0x3ff] = v;
	else if (a >= 0xd000 && a < 0xd400) b->vram[a & 0x3ff] = v;
	else if (a >= 0xd800 && a < 0xd820) b->bgscroll[a & 0x1f] = v;
	else if (a >= 0xd840 && a < 0xd860) b->fgscroll[a & 0x1f] = v;
	else if (a >= 0xd880 && a < 0xd8c0) b->spr[a & 0x3f] = v;
	else if (a >= 0xdc00 && a < 0xe000) b->cram[a & 0x3ff] = v;
	else if (a >= 0xe000 && a < 0xe008) latch_w(0, a & 7, v & 1);
	else if (a >= 0xe800 && a < 0xe808) latch_w(1, a & 7, v & 1);
	else if (a == 0xf806 || a == 0xf807) {   // (the AYs whose enable bit is set)
		for (int i = 0; i < 2; i++)
			if ((b->latch1 >> i) & 1) {
				if (a == 0xf806)
					ay8910_data_w(&s_ay[i], v);
				else
					ay8910_address_w(&s_ay[i], v);
			}
	}
}

static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static void cpu_setup(void)
{
	s_cpu.read_byte = mem_r;
	s_cpu.write_byte = mem_w;
	s_cpu.port_in = io_in;
	s_cpu.port_out = io_out;
	s_cpu.userdata = NULL;
	s_cpu.op_rom = NULL;
	s_cpu.read_map = s_map;
}

// ---- the frame (from the vblank to the next) ----
static void me_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	const uint32_t rate = ay8910_rate(&s_ay[0]);
	for (int l = 0; l < LINES; l++) {
		const unsigned long end = b->t + LINE_CYC;
		z80_run(&s_cpu, end, &b->irq, 0);
		b->t = end;
		const uint32_t clocks = (uint32_t)((l + 1) * (AY_HZ / 60) / LINES - l * (AY_HZ / 60) / LINES);
		const int n = ay8910_render(&s_ay[0], clocks, s_mix, 1024);
		ay8910_render(&s_ay[1], clocks, s_mix, n);
		for (int i = 0; i < n; i++) {
			int32_t v = s_mix[i];
			if (s_rougien) {
				b->msm_acc += s_msm.clock;
				const uint32_t k = b->msm_acc / rate;
				b->msm_acc -= k * rate;
				msm5205_advance(&s_msm, k);
				v += msm5205_output(&s_msm);   // (route 1.0: MAME signal / 4096)
			}
			rbx_audio_put(v);
		}
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	}
	// the vblank's start: the picture, the collision check, the NMI
	vblank_capture();
	collision_update();
	if (((b->latch1 >> 7) & 1) && !b->nmi_line) {
		b->nmi_line = 1;
		z80_gen_nmi(&s_cpu);
	}
	s_cpu.cyc -= b->t;
	b->t = 0;
}

static void me_reset(void)
{
	rbx_video_wait_idle();
	memset(b, 0, offsetof(struct mermaid_state, state_end));
	z80_init(&s_cpu);
	cpu_setup();
	s_cpu.int_data = 0xff;
	ay8910_reset(&s_ay[0]);
	ay8910_reset(&s_ay[1]);
	msm5205_reset(&s_msm);
	if (s_rougien) {
		b->adpcm_idle = 1;
		msm5205_reset_w(&s_msm, 1);
		ctr_reset(1);
	}
}

static int me_supported(const char *machine) { return !strcmp(machine, "mermaid") || !strcmp(machine, "rougien"); }

static void me_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_fg);
	rbx_gfx_free(&s_spr);
	rbx_gfx_free(&s_bg);
	free(s_snap);
	free(b);
	s_snap = NULL;
	b = NULL;
}

static int me_init(const rbx_game *g)
{
	s_rougien = !strcmp(g->machine, "rougien");
	uint32_t n1 = 0, n2 = 0, np = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *g1 = rbx_region("gfx1", &n1), *g2 = rbx_region("gfx2", &n2);
	s_proms = rbx_region("proms", &np);
	s_adpcm = rbx_region("adpcm", &s_adpcm_size);
	if (!s_rom || !g1 || n1 < 0x4000 || !g2 || n2 < 0x1000 || !s_proms || np < 0x40 || (s_rougien && !s_adpcm)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!s_adpcm)
		s_adpcm_size = 0;
	const uint32_t half = n1 / 2;
	static const uint32_t xo[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 64, 65, 66, 67, 68, 69, 70, 71 },
	                      yo[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
	const uint32_t pl[2] = { 0, half * 8 }, pl1[1] = { 0 };
	const rbx_gfx_layout fgl = { 8, 8, 2, pl, xo, yo, 64 }, sprl = { 16, 16, 2, pl, xo, yo, 256 },
	                     bgl = { 8, 8, 1, pl1, xo, yo, 64 };
	b = calloc(1, sizeof(*b));
	s_snap = calloc(1, sizeof(*s_snap));
	ay8910_init(&s_ay[0], AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 64, AY_DIV, 0);   // (route 0.25)
	ay8910_init(&s_ay[1], AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 64, AY_DIV, 0);
	msm5205_init(&s_msm, 384000, MSM5205_S96_4B, rougien_vck);
	if (!b || !s_snap || rbx_gfx_decode(&s_fg, &fgl, g1, half) || rbx_gfx_decode(&s_spr, &sprl, g1, half) ||
	    rbx_gfx_decode(&s_bg, &bgl, g2, 0x1000) || rbx_audio_setup(ay8910_rate(&s_ay[0])) ||
	    rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		me_exit();
		return -1;
	}
	// mermaid_palette / rougien_palette: the pens' indirect colours (0x40 the blue / black background)
	for (int i = 0; i < 0x40; i++)
		s_ind[i] = (uint8_t)i;
	static const uint8_t mer[4] = { 0x20, 0x21, 0x40, 0x21 }, rou[4] = { 0x40, 0x00, 0x00, 0x02 };
	for (int i = 0; i < 4; i++)
		s_ind[0x40 + i] = s_rougien ? rou[i] : mer[i];
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0xa0; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map[p] = s_rom + p * 256;
	static const char *const names[3] = { "DSW", "P1", "P2" };
	for (int i = 0; i < 3; i++)
		s_port[i] = rbx_port_find(names[i]);
	me_reset();
	return 0;
}

static int me_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "mermaid", b, (uint32_t)offsetof(struct mermaid_state, state_end));
	rc |= rbx_state_io(ctx, "ay0", &s_ay[0], ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay1", &s_ay[1], ay8910_state_size());
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "cpu", &c, sizeof(c));
	if (!rc && load) {
		s_cpu = c;
		cpu_setup();
	}
	return rc ? -1 : 0;
}

static int me_save(void *ctx) { return me_state(ctx, 0); }
static int me_load(void *ctx) { return me_state(ctx, 1); }

const rbx_driver rbx_drv_mermaid = { "Sanritsu Mermaid", me_init, me_exit, me_reset, me_frame, me_save, me_load,
                                     me_supported, me_render, NULL };
