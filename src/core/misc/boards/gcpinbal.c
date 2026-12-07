/*  Excellent System ES-9209B (Grand Cross Pinball, Power Flipper Pinball Shooting). Ported from MAME 0.289
    src/mame/excellent/gcpinbal.cpp (BSD-3-Clause, copyright-holders: David Graves, R. Belmont, David Haywood),
    src/mame/excellent/excellent_spr.cpp gcpinbal_draw_sprites (BSD-3-Clause, copyright-holders: David Haywood) and
    src/devices/sound/es8712.cpp (BSD-3-Clause, copyright-holders: Quench, David Graves, R. Belmont).
    A 68000 at 16 MHz: IRQ 4 at the start of lines 16-239 (raster effects), IRQ 1 at line 240, IRQ 3 from the ES8712
    (held while a sample has ended). Two 512x512 layers of 16x16x4 tiles (two tile bank bits) and a 512x512 text layer
    of 8x8x4, an Excellent sprite chip (16x16x4 chains, buffered at vblank, behind the text or behind both upper layers
    by a register), drawn line by line as MAME's partial updates. Palette RRRRGGGGBBBBRGBx (2048). Sound: an OKI M6295
    at 1.056 MHz (two banks) and an ES8712 feeding an MSM6585 (640 kHz, 16 kHz) from a 2 MB ROM (two 1 MB banks); a
    93C46 EEPROM. 320x224 at 60 Hz (256 lines).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/eepromser.h"
#include "../../sound/msm5205.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 16000000
#define LINES 256
#define VBEND 16
#define VBSTART 240
#define VIS_W 320
#define VIS_H (VBSTART - VBEND)
#define FRAME_MHZ 60000
#define OUT_RATE 32000   // (the MSM6585's 640 kHz / 20; its samples every second, the OKI's every fourth)
#define NPAL 0x800

static uint8_t *s_rom, *s_es_rom;
static uint32_t s_rom_size, s_es_size;
static rbx_gfx s_bg, s_fg, s_spr;
static okim6295_t s_oki;
static msm5205_t s_msm;
static eepser_t s_eeprom;
static int s_port_dsw, s_port_in0, s_port_in1;
static int64_t s_cyc_base;
static uint32_t *s_shown_pal;

static struct gp_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x8000];
	uint16_t tmap[0x2000];
	uint16_t pal[NPAL];
	uint16_t d80010[0x10], d80060[0x0c];
	uint8_t spr[0x1000], spr_buf[0x1000];
	uint16_t bg_gfxset[2];
	uint8_t msm_bank, oki_bank;
	uint8_t es_playing, es_trigger;
	uint32_t es_start, es_end, es_base;
	int es_irq;
	uint64_t cpu_frac, out_frac;
	uint32_t oki_phase;
	int32_t oki_cur;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static int64_t cpu_now(void) { return s_cyc_base + m68k_cycles_run(); }

// ---- the ES8712 ----
static void es_set_irq(int state)   // (reset_handler: the 68000's IRQ 3)
{
	b.es_irq = state;
	m68k_bus_set_line(3, state);
}
static void es_reset(void)   // (device_reset)
{
	b.es_playing = 0;
	msm5205_reset_w(&s_msm, 1);
	es_set_irq(0);
}
static void es_write(int off, uint8_t data)
{
	switch (off) {
	case 0: case 1: case 2: {
		const int sh = off * 8;
		b.es_start = ((b.es_start & ~(0xffu << sh)) | (uint32_t)data << sh) & 0xfffff;
		break;
	}
	case 3: case 4: case 5: {
		const int sh = (off - 3) * 8;
		b.es_end = ((b.es_end & ~(0xffu << sh)) | (uint32_t)data << sh) & 0xfffff;
		break;
	}
	case 6:   // (play)
		if (b.es_start < b.es_end) {
			if (!b.es_playing) {
				b.es_playing = 1;
				msm5205_reset_w(&s_msm, 0);
				es_set_irq(0);
				b.es_base = b.es_start;
			}
		} else if (b.es_playing) {
			b.es_playing = 0;
			es_set_irq(1);
		}
		break;
	}
}
static void es_vck(void)   // (msm_int)
{
	if (!b.es_playing)
		return;
	if (b.es_base >= 0x100000 || b.es_base > b.es_end) {
		b.es_playing = 0;
		msm5205_reset_w(&s_msm, 1);
		es_set_irq(1);
		b.es_trigger = 0;
		return;
	}
	const uint32_t a = (uint32_t)b.msm_bank * 0x100000 + b.es_base;
	const uint8_t v = a < s_es_size ? s_es_rom[a] : 0;
	msm5205_data_w(&s_msm, b.es_trigger ? (v & 0x0f) : (v >> 4));   // (the HCT157: A = the high nibble)
	b.es_trigger ^= 1;
	if (!b.es_trigger)
		b.es_base++;
}

// ---- video ----
// MAME draws each line as the beam passes (update_partial at every line's IRQ 4: the game writes the scroll registers
// and the tilemap while the screen is drawn). Here the emulation thread records each line's registers and logs the
// tilemap's writes (in order); the render thread keeps a copy of the tilemap (s_shadow) and draws line y after the
// writes made before it (the same pixels, off the emulation thread). If the log fills up, the emulation thread waits
// for the render thread and draws the lines so far itself
#define LOG_N 16384
typedef struct { uint16_t idx, val; } tlog_t;
typedef struct { uint16_t d10[8]; uint16_t d64, gfx0, gfx1; uint32_t nlog; } lreg_t;   // (nlog: the writes before it)
typedef struct { int32_t offs, ytop, ybot; } sl_t;
typedef struct {   // what draws a line: the tilemap as of it, its registers, the frame's sprites
	const uint16_t *tmap;
	const lreg_t *r;
	const uint8_t *spr;
	const sl_t *sl;
	int nsl;
	uint8_t *pri;   // (one line of MAME's screen priority bitmap)
} dctx_t;
typedef struct {
	uint16_t *fb;
	lreg_t lr[VIS_H];
	int ldone;            // (lines drawn already, by the emulation thread)
	tlog_t *log;
	uint32_t nlog;
	uint8_t spr[0x1000];
	sl_t sl[0x1000 / 8];
	int nsl;
} vframe_t;
static vframe_t *s_vf, *s_vs;   // (the frame being recorded; the one handed to the render thread)
static uint16_t *s_shadow;      // (the tilemap as of the log's start: the render thread's, the emulation thread's while it waits)
static uint8_t *s_pri_emu, *s_pri_rt;
static int s_nl;                // (lines recorded in s_vf)

static void draw_tiles16(const dctx_t *c, int y, int which, uint16_t *d)
{
	const uint16_t *vram = c->tmap + which * 0x800;
	const int sx = c->r->d10[2 + which * 2], sy = c->r->d10[3 + which * 2];
	const int ly = (y + sy) & 511;
	const uint32_t base = which ? 0x2000u + c->r->gfx1 : c->r->gfx0;
	const int cbase = which ? 0x30 : 0;
	const uint8_t pri = which ? 2 : 1;
	for (int x = 0; x < VIS_W;) {
		const int lx = (x + sx) & 511;
		const int ti = (ly >> 4) * 32 + (lx >> 4);
		const uint16_t tile = vram[ti * 2], attr = vram[ti * 2 + 1];
		const uint32_t code = rbx_wrap((tile & 0xfffu) + base, s_bg.count);
		const int fx = (attr >> 8) & 1, fy = (attr >> 9) & 1;
		const uint8_t *row = s_bg.pix + (size_t)code * 256 + (fy ? 15 - (ly & 15) : (ly & 15)) * 16;
		const uint16_t pb = (uint16_t)((cbase + (attr & 0x1f)) * 16);
		int n = 16 - (lx & 15);
		if (n > VIS_W - x)
			n = VIS_W - x;
		const int px0 = lx & 15;
		uint16_t *dd = d + x;
		if (!which) {   // (the bottom layer: every pixel, its priority bit set for the whole line by draw_line)
			if (fx)
				for (int i = 0; i < n; i++)
					dd[i] = (uint16_t)(pb + row[15 - (px0 + i)]);
			else
				for (int i = 0; i < n; i++)
					dd[i] = (uint16_t)(pb + row[px0 + i]);
		} else {
			uint8_t *pp = c->pri + x;
			for (int i = 0; i < n; i++) {
				const uint8_t p = row[fx ? 15 - (px0 + i) : px0 + i];
				if (p) {
					dd[i] = (uint16_t)(pb + p);
					pp[i] |= pri;
				}
			}
		}
		x += n;
	}
}

static void draw_text(const dctx_t *c, int y, uint16_t *d)
{
	const uint16_t *vram = c->tmap + 0x1000;
	const int sx = c->r->d10[6], sy = c->r->d10[7];
	const int ly = (y + sy) & 511;
	for (int x = 0; x < VIS_W;) {
		const int lx = (x + sx) & 511;
		const uint16_t tile = vram[(ly >> 3) * 64 + (lx >> 3)];
		const uint8_t *row = s_fg.pix + (size_t)rbx_wrap(tile & 0xfffu, s_fg.count) * 64 + (ly & 7) * 8;
		const uint16_t pb = (uint16_t)(0x700 + (tile >> 12) * 16);
		int n = 8 - (lx & 7);
		if (n > VIS_W - x)
			n = VIS_W - x;
		for (int i = 0, px = lx & 7; i < n; i++, px++) {
			const uint8_t p = row[px];
			if (p) {
				d[x + i] = (uint16_t)(pb + p);
				c->pri[x + i] |= 4;
			}
		}
		x += n;
	}
}

// gcpinbal_draw_sprites with the colpri callback: from the last entry back, prio_transpen (pmask's bit 31 always set:
// an earlier sprite's pixel stays in front; the priority value 31 under every opaque pixel, drawn or not).
// (sprite_list: the frame's drawn entries in drawing order with their vertical extent, once a frame, perf)
static int sprite_list(const uint8_t *r, sl_t *sl)
{
	int n = 0;
	for (int offs = 0x1000 - 8; offs >= 0; offs -= 8) {
		if (r[offs + 4] & 0x80)
			continue;
		const int chain = r[offs + 4] & 7, chaindir = (r[offs + 4] >> 3) & 1;
		const int sy = (int16_t)(r[offs + 2] | r[offs + 3] << 8);
		sl[n].offs = offs;
		sl[n].ytop = sy;
		sl[n].ybot = sy + 16 + (chaindir ? chain * 16 : 0);
		n++;
	}
	return n;
}

static void draw_sprites(const dctx_t *c, int y, uint16_t *d)
{
	const uint32_t pmask = ((c->r->d64 & 0x8800) ? 0xf0u : 0xfcu) | 1u << 31;
	const uint8_t *r = c->spr;
	uint8_t *pri = c->pri;
	for (int k = 0; k < c->nsl; k++) {
		if (y < c->sl[k].ytop || y >= c->sl[k].ybot)
			continue;
		const int offs = c->sl[k].offs;
		const int chain = r[offs + 4] & 7, chaindir = (r[offs + 4] >> 3) & 1, fy = (r[offs + 4] >> 4) & 1;
		int sy = (int16_t)(r[offs + 2] | r[offs + 3] << 8);
		const int sx0 = (int16_t)(r[offs + 0] | r[offs + 1] << 8);
		uint32_t code = (uint32_t)(r[offs + 5] | r[offs + 6] << 8) & 0x3fff;
		const uint16_t pb = (uint16_t)(0x600 + (r[offs + 7] & 0x0f) * 16);
		int sx = sx0;
		if (chaindir && fy)
			sy += chain * 16;
		for (int ch = chain; ch >= 0; ch--) {
			if (y >= sy && y < sy + 16) {
				const int ry = y - sy;
				const uint8_t *row = s_spr.pix + (size_t)rbx_wrap(code, s_spr.count) * 256 + (fy ? 15 - ry : ry) * 16;
				for (int i = 0; i < 16; i++) {
					const int dx = sx + i;
					if (dx < 0 || dx >= VIS_W)
						continue;
					const uint8_t p = row[i];
					if (p) {
						if (!((pmask >> (pri[dx] & 31)) & 1))
							d[dx] = (uint16_t)(pb + p);
						pri[dx] = 31;
					}
				}
			}
			code++;
			if (chaindir)
				sy += fy ? -16 : 16;
			else
				sx += 16;
		}
	}
}

// the frame's lines from..to-1 drawn into fb, the log applied to s_shadow as it goes (from log entry *at); the
// emulation thread (render idle) or the render thread
static void draw_lines(vframe_t *f, const uint8_t *spr, const sl_t *sl, int nsl, uint8_t *pri, int from, int to,
                       uint32_t *at)
{
	dctx_t c = { s_shadow, NULL, spr, sl, nsl, pri };
	for (int k = from; k < to; k++) {
		for (; *at < f->lr[k].nlog; ++*at)
			s_shadow[f->log[*at].idx] = f->log[*at].val;
		c.r = &f->lr[k];
		const int y = k + VBEND;
		uint16_t *d = f->fb + k * VIS_W;
		memset(pri, 1, VIS_W);   // (the bottom layer draws every pixel: its bit 1 everywhere)
		draw_tiles16(&c, y, 0, d);
		draw_tiles16(&c, y, 1, d);
		draw_text(&c, y, d);
		draw_sprites(&c, y, d);
	}
}

static void log_flush(void)   // (the emulation thread, the render thread idle: the lines so far drawn here)
{
	rbx_video_wait_idle();
	static sl_t sl[0x1000 / 8];
	const int nsl = sprite_list(b.spr_buf, sl);
	uint32_t at = 0;
	draw_lines(s_vf, b.spr_buf, sl, nsl, s_pri_emu, s_vf->ldone, s_nl, &at);
	for (; at < s_vf->nlog; at++)
		s_shadow[s_vf->log[at].idx] = s_vf->log[at].val;
	s_vf->ldone = s_nl;
	s_vf->nlog = 0;
	for (int k = 0; k < s_nl; k++)
		s_vf->lr[k].nlog = 0;
}

static void tmap_w(uint32_t i, uint16_t v)
{
	if (b.tmap[i] == v)
		return;
	b.tmap[i] = v;
	if (s_vf->nlog == LOG_N)
		log_flush();
	s_vf->log[s_vf->nlog].idx = (uint16_t)i;
	s_vf->log[s_vf->nlog].val = v;
	s_vf->nlog++;
}

static void record_line(int y)   // (screen line y, VBEND..VBSTART-1: the registers as they are now)
{
	lreg_t *r = &s_vf->lr[y - VBEND];
	memcpy(r->d10, b.d80010, sizeof(r->d10));
	r->d64 = b.d80060[4];
	r->gfx0 = b.bg_gfxset[0];
	r->gfx1 = b.bg_gfxset[1];
	r->nlog = s_vf->nlog;
	s_nl = y - VBEND + 1;
}

static void video_restart(void)   // (the render thread idle: the tilemap's copy as it is, nothing recorded)
{
	s_vs->ldone = VIS_H;   // (a frame not drawn: dropped, its log is behind the state now)
	s_vs->nlog = 0;
	memcpy(s_shadow, b.tmap, sizeof(b.tmap));
	s_vf->nlog = 0;
	s_vf->ldone = 0;
	s_nl = 0;
}

static void frame_finish(vframe_t *f, uint8_t *pri);

static void vblank_capture(void)   // (after line VBSTART - 1 recorded, before the sprite chip's buffer moves)
{
	rbx_video_wait_idle();
	frame_finish(s_vs, s_pri_emu);   // (a frame the render thread did not draw (skipped): its log still applied)
	vframe_t *t = s_vs;
	s_vs = s_vf;
	s_vf = t;
	memcpy(s_vs->spr, b.spr_buf, sizeof(s_vs->spr));
	for (int i = 0; i < NPAL; i++) {   // (RRRRGGGGBBBBRGBx)
		const uint16_t v = b.pal[i];
		const uint32_t r = ((v >> 11) & 0x1e) | ((v >> 3) & 1), g = ((v >> 7) & 0x1e) | ((v >> 2) & 1),
		               bl = ((v >> 3) & 0x1e) | ((v >> 1) & 1);
		s_shown_pal[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2);
	}
	s_vf->nlog = 0;
	s_vf->ldone = 0;
	s_nl = 0;
	rbx_video_frame_done();
}

static void frame_finish(vframe_t *f, uint8_t *pri)   // (its lines drawn, its log applied: once)
{
	uint32_t at = 0;
	if (f->ldone < VIS_H) {
		f->nsl = sprite_list(f->spr, f->sl);
		draw_lines(f, f->spr, f->sl, f->nsl, pri, f->ldone, VIS_H, &at);
	}
	for (; at < f->nlog; at++)   // (the writes after the last line: before the next frame's)
		s_shadow[f->log[at].idx] = f->log[at].val;
	f->ldone = VIS_H;
	f->nlog = 0;
}

static void gp_render(void)
{
	vframe_t *f = s_vs;
	frame_finish(f, s_pri_rt);
	memcpy(rbx_video.palette, s_shown_pal, NPAL * sizeof(uint32_t));
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, f->fb + y * VIS_W, VIS_W * sizeof(uint16_t));
}

// ---- the 68000's handlers ----
static void bank_w(uint8_t data)
{
	b.msm_bank = (data >> 4) & 1;
	b.oki_bank = (data >> 5) & 1;
	s_oki.bank = (uint32_t)b.oki_bank * 0x40000;
	b.bg_gfxset[0] = (data & 4) ? 0x1000 : 0;
	b.bg_gfxset[1] = (data & 8) ? 0x1000 : 0;
}

static void eeprom_w(uint8_t data)
{
	eepser_di_write(&s_eeprom, (data >> 2) & 1);
	eepser_clk_write(&s_eeprom, (data >> 1) & 1, cpu_now());
	eepser_cs_write(&s_eeprom, data & 1, cpu_now());
}

static uint16_t io_r16(uint32_t a)
{
	if (a >= 0xc80000 && a < 0xc82000)
		return b.spr[(a - 0xc80000) >> 1];
	if (a >= 0xd80010 && a < 0xd80030)
		return b.d80010[(a - 0xd80010) >> 1];
	if (a >= 0xd80060 && a < 0xd80078)
		return b.d80060[(a - 0xd80060) >> 1];
	switch (a) {
	case 0xd80080: return (uint16_t)rbx_port_read(s_port_dsw);
	case 0xd80084: return (uint16_t)rbx_port_read(s_port_in0);
	case 0xd80086:
		rbx_port_custom(s_port_in1, 0x20, eepser_do_read_93cxx(&s_eeprom, cpu_now()) ? 0x20 : 0);
		return (uint16_t)rbx_port_read(s_port_in1);
	case 0xd800a0: case 0xd800a2: return (uint16_t)(oki_read(&s_oki) << 8 | 0xff);
	default: return 0;
	}
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0xc00000 && a < 0xc04000) {   // (the tilemap: logged for the render thread)
		const uint32_t i = (a - 0xc00000) >> 1;
		tmap_w(i, (uint16_t)((b.tmap[i] & ~mask) | (data & mask)));
		return;
	}
	if (a >= 0xc80000 && a < 0xc82000) {
		if (mask & 0x00ff)
			b.spr[(a - 0xc80000) >> 1] = (uint8_t)data;
		return;
	}
	if (a >= 0xd80010 && a < 0xd80030) {
		uint16_t *p = &b.d80010[(a - 0xd80010) >> 1];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	if (a >= 0xd80060 && a < 0xd80078) {
		uint16_t *p = &b.d80060[(a - 0xd80060) >> 1];
		*p = (uint16_t)((*p & ~mask) | (data & mask));
		return;
	}
	if (a >= 0xd800c0 && a < 0xd800ce) {   // (the ES8712 on the upper byte)
		if (mask & 0xff00)
			es_write((int)((a - 0xd800c0) >> 1), (uint8_t)(data >> 8));
		return;
	}
	if (!(mask & 0xff00))
		return;
	const uint8_t v = (uint8_t)(data >> 8);
	switch (a) {
	case 0xd80088: bank_w(v); break;
	case 0xd8008a: eeprom_w(v); break;
	case 0xd8008e: es_reset(); break;   // (es8712_reset_w: the device's reset)
	case 0xd800a0: case 0xd800a2: oki_write(&s_oki, v); break;
	default: break;
	}
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	io_w16(a & 0xfffffe, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x1fffff, s_rom, 0x200000, 1, 0);
	m68k_bus_map(0xc00000, 0xc03fff, b.tmap, sizeof(b.tmap), 1, 0);   // (writes through tmap_w)
	m68k_bus_map(0xd00000, 0xd00fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0xff0000, 0xffffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- frame (from line 0; MAME's scanline timer at the start of each line) ----
static void sound_line(void)
{
	int n = rbx_line_cycles(&b.out_frac, OUT_RATE, FRAME_MHZ, LINES);
	for (int i = 0; i < n; i++) {
		msm5205_advance(&s_msm, 640000 / OUT_RATE);
		if (b.oki_phase++ % 4 == 0)
			b.oki_cur = oki_sample(&s_oki);
		rbx_audio_put(s_msm.signal * 8 + b.oki_cur);   // (MSM6585: a 12-bit DAC, 1.0; the OKI 0.30)
	}
}

static void gp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line > VBEND && line <= VBSTART)
			record_line(line - 1);   // (update_partial(vpos - 1))
		if (line == VBSTART) {
			vblank_capture();
			memcpy(b.spr_buf, b.spr, sizeof(b.spr_buf));   // (the sprite chip's vblank)
			m68k_bus_hold_irq(1);
		} else if (line >= VBEND && line < VBSTART)
			m68k_bus_hold_irq(4);
		const int c = rbx_line_cycles(&b.cpu_frac, CPU_HZ, FRAME_MHZ, LINES);
		s_cyc_base += m68k_execute(c);
		sound_line();
	}
}

static void gp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_vf->fb, 0, VIS_W * VIS_H * sizeof(uint16_t));
	video_restart();
	map_mem();
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	s_cyc_base = 0;
	oki_reset(&s_oki);
	s_oki.bank = 0;
	msm5205_reset(&s_msm);
	s_msm.prescaler = 40;   // (MSM6585, S40)
	es_reset();
}

static int gp_supported(const char *machine) { return !strcmp(machine, "gcpinbal"); }

static void gp_exit(void)
{
	rbx_video_wait_idle();
	if (s_bp)
		eepser_nv_save(&s_eeprom);
	rbx_gfx_free(&s_bg);
	rbx_gfx_free(&s_fg);
	rbx_gfx_free(&s_spr);
	for (int i = 0; i < 2; i++) {
		vframe_t *f = i ? s_vs : s_vf;
		if (f) {
			free(f->fb);
			free(f->log);
			free(f);
		}
	}
	s_vf = s_vs = NULL;
	free(s_shadow); s_shadow = NULL;
	free(s_pri_emu); s_pri_emu = NULL;
	free(s_pri_rt); s_pri_rt = NULL;
	free(s_shown_pal); s_shown_pal = NULL;
	free(s_bp); s_bp = NULL;
}

static int gp_init(const rbx_game *g)
{
	uint32_t bs = 0, fs = 0, ss = 0, os = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_es_rom = rbx_region("essnd", &s_es_size);
	const uint8_t *bg = rbx_region("bg0", &bs), *fg = rbx_region("fg0", &fs), *sp = rbx_region("spritegen", &ss);
	const uint8_t *oki = rbx_region("oki", &os);
	if (!s_rom || s_rom_size < 0x200000 || !s_es_rom || !bg || !fg || !sp || !oki) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(*s_bp));
	int vok = 1;
	for (int i = 0; i < 2; i++) {
		vframe_t *f = calloc(1, sizeof(vframe_t));
		if (f) {
			f->fb = calloc(VIS_W * VIS_H, sizeof(uint16_t));
			f->log = calloc(LOG_N, sizeof(tlog_t));
			f->ldone = VIS_H;
		}
		if (i) s_vs = f; else s_vf = f;
		vok = vok && f && f->fb && f->log;
	}
	s_shadow = calloc(0x2000, sizeof(uint16_t));
	s_pri_emu = calloc(VIS_W, 1);
	s_pri_rt = calloc(VIS_W, 1);
	s_shown_pal = calloc(NPAL, sizeof(uint32_t));
	if (!s_bp || !vok || !s_shadow || !s_pri_emu || !s_pri_rt || !s_shown_pal) {
		rbx_fail("%s: out of memory", g->set);
		gp_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{
		static const uint32_t pk[4] = { 0, 1, 2, 3 }, sp4[4] = { 48, 16, 32, 0 };
		uint32_t x16[16], y16[16], x8[8], y8[8], sx[16], sy[16];
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)i * 4;    // gfx_16x16x4_packed_msb
			y16[i] = (uint32_t)i * 64;
			sx[i] = (uint32_t)i;         // layout_16x16x4 (excellent_spr)
			sy[i] = (uint32_t)i * 64;
		}
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)i * 4;     // gfx_8x8x4_packed_msb
			y8[i] = (uint32_t)i * 32;
		}
		const rbx_gfx_layout lb = { 16, 16, 4, pk, x16, y16, 1024 };
		const rbx_gfx_layout lf = { 8, 8, 4, pk, x8, y8, 256 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp4, sx, sy, 1024 };
		if (rbx_gfx_decode(&s_bg, &lb, bg, bs) || rbx_gfx_decode(&s_fg, &lf, fg, fs) || rbx_gfx_decode(&s_spr, &ls, sp, ss)) {
			rbx_fail("%s: out of memory", g->set);
			gp_exit();
			return -1;
		}
	}
	s_port_dsw = rbx_port_find("DSW");
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	oki_init(&s_oki, 1056000, 1, oki, os, 77);   // (0.30)
	msm5205_init(&s_msm, 640000, MSM5205_S48_4B, es_vck);
	s_msm.prescaler = 40;
	eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, CPU_HZ);
	eepser_nv_load(&s_eeprom, g->set);
	if (rbx_audio_setup(OUT_RATE) || rbx_video_setup(VIS_W, VIS_H, NPAL)) {
		rbx_fail("%s: out of memory", g->set);
		gp_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	gp_reset();
	return 0;
}

static int gp_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "gcpinbal", &b, (uint32_t)offsetof(struct gp_state, state_end));
	rc |= rbx_state_io(ctx, "cyc", &s_cyc_base, sizeof(s_cyc_base));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	msm5205_t m = s_msm;
	rc |= rbx_state_io(ctx, "msm", &m, (uint32_t)offsetof(msm5205_t, vck));
	rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
	rc |= rbx_state_io(ctx, "fb", s_vf->fb, VIS_W * VIS_H * sizeof(uint16_t));   // (as before: redrawn before it is shown)
	if (!rc && load) {
		m.vck = es_vck;
		s_msm = m;
		s_oki.bank = (uint32_t)b.oki_bank * 0x40000;
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_set_line(3, b.es_irq);
		m68k_bus_update_irq();
		video_restart();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gp_save(void *ctx) { return gp_state(ctx, 0); }
static int gp_load(void *ctx) { return gp_state(ctx, 1); }

const rbx_driver rbx_drv_gcpinbal = { "Excellent System ES-9209B", gp_init, gp_exit, gp_reset, gp_frame, gp_save,
                                      gp_load, gp_supported, gp_render, NULL };
