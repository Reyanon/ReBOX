/*  Limenko Power System 2: Dynamite Bomber, Legend of Heroes, Super Bubble 2003, To Heart House, and Spotty (Prince Co.).
    Ported from MAME 0.289 src/mame/misc/limenko.cpp (BSD-3-Clause, copyright-holders: Pierpaolo Prazzoli, Tomasz
    Slanina).
    Main CPU: Hyperstone E1-32XN / GMS30C2232 at 80 MHz (cpu/e132xs, the x4 parts). Video: three 128x64 tilemaps of
    8x8 8bpp tiles (bg opaque, md and fg with pen 0 clear, fg over the sprites below it), sprites drawn when the game
    writes the buffer register (8..64 pixel blocks of 8bpp data, two priorities), xBGR555 palette. Here the sprite list is
    recorded at that write and drawn by render() (the same pixels: MAME's sprite bitmap is made of that list only).
    Sound: the QS1000 (its 8052 reading a latch on P1, a bank of its program ROM over its data space); Spotty: an
    AT89C4051 driving an OKI M6295 through its ports. 93C46 EEPROM (16-bit). MAME's idle speedups are kept (the speedup
    word's page reads through the callbacks).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/e132xs/e132xs.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../sound/okim6295.h"
#include "../../sound/qs1000.h"
#include "../../machine/eepromser.h"

#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 80000000   // 20 MHz x4
#define QS_CLOCK 24000000
#define FRAME_MHZ 60000
#define LINES 240            // set_size(384, 240), vblank time 0
#define VIS_W 384
#define VIS_H 240

enum { LM_PA_MAIN = RBX_PA_DRV, LM_PA_SND, LM_PA_CAPTURE, LM_PA_END };
static const char *const s_pa_names[] = { "e1-32x", "sound", "capture" };

enum { G_LIMENKO, G_HRTHOUSE, G_SPOTTY };

static e132xs_t s_cpu;
static eepser_t s_eeprom;
static qs1000_t s_qs;
static mcs51_t s_acpu;
static okim6295_t s_oki;
static uint8_t *s_ram, *s_vid, *s_low;     // main RAM 2 MB, 0x80000000-0x8001ffff, the 0x40000000 page's RAM
static uint8_t s_iram[0x2000];
static uint8_t *s_rom, *s_data, *s_gfx, *s_qcpu, *s_gfxbuf;
static uint32_t s_rom_size, s_data_size, s_gfx_size, s_qcpu_size, s_gfx_tiles;
static int s_kind;
static uint32_t s_spd_addr, s_spd_pc;
static int s_port_in0, s_port_in1, s_port_in2;
static uint32_t s_sprbit_mask;
static int s_line;

static struct {
	uint32_t spriteram_bit, prev_sprites_count;
	uint32_t latch, latch_pending, qsbank;
	uint8_t audio_p1, audio_p3;
	uint64_t cpu_frac, qs_frac, aud_frac, acpu_frac;
	// the sprite list of the last buffer write (MAME's sprite bitmap is drawn from it); n < 0: none
	int32_t spr_n;
	uint32_t spr[0x800];   // (up to the end of the sprite RAM from its lower half: 0x800 words)
} s_st;

typedef struct {
	uint32_t fg[0x2000], md[0x2000], bg[0x2000];   // host values (tilemap entries)
	uint16_t pal[0x1000];
	uint32_t vreg[5];
	int32_t spr_n;
	uint32_t spr[0x800];   // (up to the end of the sprite RAM from its lower half: 0x800 words)
} lm_snap;
static lm_snap *s_snap;
static uint16_t *s_sbuf;    // the sprite bitmap's visible part (render)
static uint8_t *s_spri, *s_pri;

static inline uint32_t vid32(uint32_t off) { return *(const uint32_t *)(s_vid + off); }

// ---- EEPROM ----
static int64_t now(void) { return e132xs_total_cycles(&s_cpu); }

// ---- sound ----
// The QS1000 (its 8052 and voices) runs as a job on the rbx_aux worker from a queue of the emulation's lines and latch
// writes, in their order: the main CPU never reads the sound side, so its samples are the same as made in place. The
// job owns s_qs and s_st.latch / latch_pending / qsbank; the frame's end syncs and outputs its samples (Spotty's sound
// CPU stays in place)
enum { QQ_LINE, QQ_LATCH };
typedef struct { int32_t kind, a, b; } qq_op;
#define QQ_N 2048
#define QQ_OUT 4096
static qq_op s_qq[QQ_N];
static unsigned s_qq_w, s_qq_r;
static int s_qq_lines;
static int32_t s_qq_l[QQ_OUT], s_qq_r_out[QQ_OUT];
static int s_qq_n;

static void qq_job(void)
{
	static int32_t l[256], r[256];
	unsigned rd = s_qq_r;
	const unsigned w = __atomic_load_n(&s_qq_w, __ATOMIC_ACQUIRE);
	for (; rd != w; rd++) {
		const qq_op *o = &s_qq[rd % QQ_N];
		if (o->kind == QQ_LATCH) {
			s_st.latch = (uint32_t)o->a;
			s_st.latch_pending = 1;
			qs1000_set_irq(&s_qs, 1);
			continue;
		}
		qs1000_run(&s_qs, o->a);
		const int na = o->b;
		memset(l, 0, (size_t)na * sizeof(int32_t));
		memset(r, 0, (size_t)na * sizeof(int32_t));
		qs1000_render(&s_qs, l, r, na);
		for (int i = 0; i < na && s_qq_n < QQ_OUT; i++, s_qq_n++) {
			s_qq_l[s_qq_n] = l[i] >> 12;
			s_qq_r_out[s_qq_n] = r[i] >> 12;
		}
	}
	__atomic_store_n(&s_qq_r, rd, __ATOMIC_RELEASE);
}

static void qq_put(int kind, int a, int b)
{
	if (s_qq_w - __atomic_load_n(&s_qq_r, __ATOMIC_ACQUIRE) >= QQ_N - 1) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
	qq_op *o = &s_qq[s_qq_w % QQ_N];
	o->kind = kind;
	o->a = a;
	o->b = b;
	__atomic_store_n(&s_qq_w, s_qq_w + 1, __ATOMIC_RELEASE);
}

static void qq_drain(void)   // (all queued done, the samples out)
{
	rbx_aux_kick();
	rbx_aux_sync();
	for (int i = 0; i < s_qq_n; i++)
		rbx_audio_put_stereo(s_qq_l[i], s_qq_r_out[i]);
	s_qq_n = 0;
	s_qq_lines = 0;
}

static void latch_w(uint8_t v)
{
	if (s_kind != G_SPOTTY) {
		qq_put(QQ_LATCH, v, 0);
		return;
	}
	s_st.latch = v;
	s_st.latch_pending = 1;
}
static uint8_t qs_p1_in(void *user) { (void)user; return (uint8_t)s_st.latch; }
static void qs_p3_out(void *user, uint8_t data)
{
	(void)user;
	s_st.qsbank = data & 7;   // .... .xxx - Data ROM bank (64kB)
	if (!(data & 0x20) && s_st.latch_pending) {   // ..x. .... - /IRQ clear (acknowledge_w)
		s_st.latch_pending = 0;
		qs1000_set_irq(&s_qs, 0);
	}
}
static uint8_t qs_xdata_r(void *user, uint16_t a)
{
	(void)user;   // (8 entries of 0x10000 from the ROM's 0x100)
	const uint32_t o = 0x100 + s_st.qsbank * 0x10000 + (uint32_t)(a - 0x100);
	return o < s_qcpu_size ? s_qcpu[o] : 0;
}

// spotty: the AT89C4051's ports
static uint8_t acpu_port_in(void *user, int port)
{
	(void)user;
	if (port == 1)
		return s_st.audio_p1;
	if (port == 3)
		return (uint8_t)((s_st.latch_pending ? 0 : 1) << 2);
	return 0xff;
}
static void acpu_port_out(void *user, int port, uint8_t data)
{
	(void)user;
	if (port == 1) {
		s_st.audio_p1 = data;
		return;
	}
	if (port != 3)
		return;
	const uint8_t p3 = s_st.audio_p3;
	if ((p3 & 1) && !(data & 1) && !(data & 0x80))
		s_st.audio_p1 = oki_read(&s_oki);
	if ((p3 & 2) && !(data & 2) && !(data & 0x80))
		oki_write(&s_oki, s_st.audio_p1);
	if ((p3 & 8) && !(data & 8)) {   // the latch read (its pending flag cleared)
		s_st.audio_p1 = (uint8_t)s_st.latch;
		s_st.latch_pending = 0;
	}
	s_st.audio_p3 = data;
}

// ---- video: the sprite buffer write ----
static void spriteram_buffer_w(void)
{
	s_st.spriteram_bit ^= 1;
	// draw_sprites: the list (prev_sprites_count + 1 entries) from the spriteram half now selected
	const uint32_t base = 0x18000 + 0x200 * 2 * 4 * s_st.spriteram_bit;
	int32_t n = (int32_t)(s_st.prev_sprites_count + 1) * 2;
	if (base + (uint32_t)n * 4 > 0x1a000)
		n = (int32_t)((0x1a000 - base) / 4) & ~1;
	for (int32_t i = 0; i < n; i++)
		s_st.spr[i] = vid32(base + (uint32_t)i * 4);
	s_st.spr_n = n;
	s_st.prev_sprites_count = (vid32(0x1ffec) & 0x3ff0000) >> 16;
}

// ---- main CPU bus ----
// The speedup's wait loop (LDW.D L2, [word]; CMPI L2, 0; BE +2; BR +2; BR back to the load: the sets' wait for
// the vblank word) runs ~20K rounds a frame. While the word stays 0 every round is the same (the load, MAME's 50 cycles
// eaten, the compare, two branches), so the rounds that end inside the running segment are taken at once
// (e132xs_skip_rounds: cycles only, the state the same as running them). A round's cycles: the icount between two hits
// in one segment, the same twice in a row (an interrupt taken between them gives another count)
static int32_t s_spd_ic, s_spd_round;
static uint64_t s_spd_skips;      // (rounds taken at once: LM_SKIPSTAT=1 prints them at the end)
static int64_t s_spd_seg;
static void spd_forget(void)
{
	s_spd_seg = -1;
	s_spd_round = 0;
}
static int spd_is_loop(void)
{
	e132xs_t *const c = &s_cpu;
	const uint32_t a = s_spd_pc - 6;
	return s_spd_addr < 0x1000000u && e132xs_read16(c, a) == 0x9112 && e132xs_read16(c, a + 2) == (0xb000 | s_spd_addr >> 16) &&
	       e132xs_read16(c, a + 4) == (s_spd_addr & 0xffff) && e132xs_read16(c, a + 6) == 0x6220 &&
	       e132xs_read16(c, a + 8) == 0xf202 && e132xs_read16(c, a + 10) == 0xfc02 && e132xs_read16(c, a + 12) == 0xfc73;
}
static void spd_skip(void)
{
	e132xs_t *const c = &s_cpu;
	if (*(const uint32_t *)(s_ram + s_spd_addr) != 0 || c->seg_end != s_spd_seg) {
		spd_forget();
		s_spd_seg = c->seg_end;
		s_spd_ic = c->icount;
		return;
	}
	const int32_t d = s_spd_ic - c->icount;
	s_spd_ic = c->icount;
	if (d <= 0 || d > 200 || d != s_spd_round) {
		s_spd_round = d;
		return;
	}
	static int noskip = -1;   // (LM_NOSKIP=1: every round run)
	if (noskip < 0)
		noskip = getenv("LM_NOSKIP") != NULL;
	if (!noskip && spd_is_loop()) {
		s_spd_skips += e132xs_skip_rounds(c, d) / d;
		s_spd_ic = c->icount;
	}
}
static void spd_hit(uint32_t a, int len)
{
	if (a < s_spd_addr + 4 && a + (uint32_t)len > s_spd_addr && e132xs_pc(&s_cpu) == s_spd_pc) {
		if (a == s_spd_addr && len == 4)
			spd_skip();
		e132xs_burn(&s_cpu, 50);
	}
}
static int in_spd_page(uint32_t a) { return s_spd_addr && (a >> 16) == (s_spd_addr >> 16); }

// hrthouse's NVRAM 0x40000000-0x40000fff (the rest of its page unmapped)
static int is_nv(uint32_t a) { return s_kind == G_HRTHOUSE && (a & 0xfffff000u) == 0x40000000u; }

static uint32_t bus_r32(void *user, uint32_t a)
{
	(void)user;
	if (is_nv(a))
		return *(const uint32_t *)(s_low + (a & 0xffc));
	if (in_spd_page(a)) {
		spd_hit(a, 4);
		return *(const uint32_t *)(s_ram + (a & 0x1fffff));
	}
	return 0;
}
static uint16_t bus_r16(void *user, uint32_t a)
{
	(void)user;
	if (is_nv(a))
		return *(const uint16_t *)(s_low + ((a & 0xffe) ^ 2));
	if (in_spd_page(a)) {
		spd_hit(a, 2);
		return *(const uint16_t *)(s_ram + ((a & 0x1fffff) ^ 2));
	}
	return 0;
}
static uint8_t bus_r8(void *user, uint32_t a)
{
	(void)user;
	if (is_nv(a))
		return s_low[(a & 0xfff) ^ 3];
	if (in_spd_page(a)) {
		spd_hit(a, 1);
		return s_ram[(a & 0x1fffff) ^ 3];
	}
	return 0;
}
static void bus_w32(void *user, uint32_t a, uint32_t v)
{
	(void)user;
	if (is_nv(a))
		*(uint32_t *)(s_low + (a & 0xffc)) = v;
	else if ((a & ~3u) == 0x8003e000)
		spriteram_buffer_w();
}
static void bus_w16(void *user, uint32_t a, uint16_t v)
{
	if (is_nv(a))
		*(uint16_t *)(s_low + ((a & 0xffe) ^ 2)) = v;
	else
		bus_w32(user, a, v);
}
static void bus_w8(void *user, uint32_t a, uint8_t v)
{
	if (is_nv(a))
		s_low[(a & 0xfff) ^ 3] = v;
	else
		bus_w32(user, a, v);
}

static uint32_t io_r(void *user, uint32_t o)
{
	(void)user;
	switch (o) {
	case 0x0000: return rbx_port_read(s_port_in0);
	case 0x0200: return rbx_port_read(s_port_in1);
	case 0x0400: {
		uint32_t v = rbx_port_read(s_port_in2) & ~(0x00800000u | s_sprbit_mask);
		v |= (uint32_t)eepser_do_read_93cxx(&s_eeprom, now()) << 23;
		if (s_st.spriteram_bit)
			v |= s_sprbit_mask;
		return v;
	}
	}
	return 0;
}
static void io_w(void *user, uint32_t o, uint32_t v)
{
	(void)user;
	switch (o) {
	case 0x1200: {   // EEPROMOUT (fields in their order: cs, clk, di)
		const int64_t t = now();
		eepser_cs_write(&s_eeprom, (v >> 16) & 1, t);
		eepser_clk_write(&s_eeprom, (v >> 17) & 1, t);
		eepser_di_write(&s_eeprom, (v >> 18) & 1);
		break;
	}
	case 0x1400:
		latch_w((uint8_t)(v >> 16));
		break;
	}
}

// ---- video ----
static void vblank_capture(void)
{
	rbx_video_wait_slot();
	lm_snap *d = &s_snap[rbx_video_post_seq() & 1];
	memcpy(d->fg, s_vid + 0x00000, 0x8000);
	memcpy(d->md, s_vid + 0x08000, 0x8000);
	memcpy(d->bg, s_vid + 0x10000, 0x8000);
	const uint16_t *p = (const uint16_t *)(s_vid + 0x1c000);
	for (int i = 0; i < 0x1000; i++)
		d->pal[i] = p[i ^ 1];
	for (int i = 0; i < 5; i++)
		d->vreg[i] = vid32(0x1ffec + (uint32_t)i * 4);
	d->spr_n = s_st.spr_n;
	if (s_st.spr_n > 0)
		memcpy(d->spr, s_st.spr, (size_t)s_st.spr_n * 4);
	rbx_video_frame_done();
}

static void draw_layer(const uint32_t *ram, uint32_t sreg, int opaque, int fg)
{
	const int sx = (int)(sreg >> 16), sy = (int)(sreg & 0xffff);
	for (int y = 0; y < VIS_H; y++) {
		const int ty = (y + sy) & 511;
		const uint32_t *row = ram + (ty >> 3) * 128;
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		uint8_t *pr = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W;) {   // (a tile's run at a time: its code and color once; the modulo is a library
			const int tx = (x + sx) & 1023;   // call on the Vita's CPU)
			const uint32_t t = row[tx >> 3];
			const uint32_t code = (t & 0x7ffff) % s_gfx_tiles;
			const uint8_t *g = s_gfx + (size_t)code * 64 + (ty & 7) * 8;
			const uint16_t col = (uint16_t)(((t >> 28) & 0xf) << 8);
			int len = 8 - (tx & 7);
			if (len > VIS_W - x)
				len = VIS_W - x;
			for (int px0 = tx & 7, e = x + len; x < e; x++, px0++) {
				const uint8_t px = g[px0];
				if (opaque || px) {
					d[x] = (uint16_t)(col | px);
					if (fg)
						pr[x] = 1;
				}
			}
		}
	}
}

static void draw_single_sprite(int w, int h, uint32_t code, uint32_t color, int fx, int fy, int ox, int oy, uint8_t pri)
{
	const uint16_t pal = (uint16_t)(color << 8);
	const uint8_t *src = s_gfx + code;
	const int xinc = fx ? -1 : 1, yinc = fy ? -1 : 1;
	int xib = fx ? w - 1 : 0, yi = fy ? h - 1 : 0;
	int sx = ox, sy = oy, ex = sx + w, ey = sy + h;
	if (sx < 0) { xib += xinc * -sx; sx = 0; }   // (the visible part of MAME's 512x512 bitmap)
	if (sy < 0) { yi += yinc * -sy; sy = 0; }
	if (ex > VIS_W) ex = VIS_W;
	if (ey > VIS_H) ey = VIS_H;
	if (ex <= sx)
		return;
	for (int y = sy; y < ey; y++, yi += yinc) {
		const uint8_t *s = src + yi * w;
		uint16_t *d = s_sbuf + y * VIS_W;
		uint8_t *p = s_spri + y * VIS_W;
		int xi = xib;
		for (int x = sx; x < ex; x++, xi += xinc) {
			const uint8_t c = s[xi];
			if (c && p[x] < pri) {
				d[x] = (uint16_t)(pal + c);
				p[x] = pri;
			}
		}
	}
}

static void lm_render(void)
{
	const lm_snap *sn = &s_snap[rbx_video_render_seq() & 1];
	for (int i = 0; i < 0x1000; i++) {   // xBGR_555
		const uint16_t c = sn->pal[i];
		const int b = (c >> 10) & 31, g = (c >> 5) & 31, r = c & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2));
	}
	memset(s_pri, 0, VIS_W * VIS_H);
	const uint32_t v0 = sn->vreg[0];
	if (v0 & 4)
		draw_layer(sn->bg, sn->vreg[3], 1, 0);
	else
		for (int y = 0; y < VIS_H; y++)
			memset(rbx_video.bitmap + y * rbx_video.pitch, 0, VIS_W * 2);
	if (v0 & 2)
		draw_layer(sn->md, sn->vreg[2], 0, 0);
	if (v0 & 1)
		draw_layer(sn->fg, sn->vreg[1], 0, 1);
	if (!(v0 & 8) || sn->spr_n <= 0)
		return;
	memset(s_sbuf, 0, VIS_W * VIS_H * 2);
	memset(s_spri, 0, VIS_W * VIS_H);
	for (int i = 0; i + 1 < sn->spr_n; i += 2) {
		const uint32_t a = sn->spr[i], b = sn->spr[i + 1];
		if (!(a & 0x80000000u))
			continue;
		const int x = (int)((a & 0x01ff0000) >> 16);
		const int w = (int)(((a & 0x0e000000) >> 25) + 1) * 8;
		const int fx = (a & 0x10000000) != 0;
		const int y = (int)(a & 0x1ff);
		const int h = (int)(((a & 0xe00) >> 9) + 1) * 8;
		const int fy = (a & 0x1000) != 0;
		const uint32_t code = (b & 0x7ffff) << 6;
		const uint32_t color = (b & 0xf0000000u) >> 28;
		const uint8_t pri = (b & 0x04000000) ? 1 : 2;
		if (code + (uint32_t)(w * h) > s_gfx_size)
			continue;
		draw_single_sprite(w, h, code, color, fx, fy, x, y, pri);
		draw_single_sprite(w, h, code, color, fx, fy, x - 512, y, pri);
		draw_single_sprite(w, h, code, color, fx, fy, x, y - 512, pri);
		draw_single_sprite(w, h, code, color, fx, fy, x - 512, y - 512, pri);
	}
	for (int y = 0; y < VIS_H; y++) {   // copy_sprites
		const uint16_t *s = s_sbuf + y * VIS_W;
		const uint8_t *sp = s_spri + y * VIS_W, *dp = s_pri + y * VIS_W;
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			if (s[x] && dp[x] < sp[x])
				d[x] = s[x];
	}
}

// ---- frame ----
static void lm_reset(void)
{
	if (s_kind != G_SPOTTY) {
		rbx_aux_kick();
		rbx_aux_sync();
		s_qq_n = 0;
		s_qq_lines = 0;
	}
	memset(&s_st, 0, sizeof(s_st));
	s_st.spriteram_bit = 1;
	s_st.spr_n = -1;
	e132xs_reset(&s_cpu);
	spd_forget();
	if (s_kind == G_SPOTTY) {
		mcs51_reset(&s_acpu);
		oki_reset(&s_oki);
	} else {
		qs1000_reset(&s_qs);
		qs1000_set_irq(&s_qs, 0);
	}
	s_line = 0;
}

static void lm_exit(void);

static int lm_init(const rbx_game *g)
{
	s_kind = !strncmp(g->machine, "hrthouse", 8) ? G_HRTHOUSE : !strncmp(g->machine, "spotty", 6) ? G_SPOTTY : G_LIMENKO;
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	s_spd_addr = s_spd_pc = 0;
	if (!strcmp(init, "dynabomb")) { s_spd_addr = 0xe2784; s_spd_pc = 0xc25b8; }
	else if (!strcmp(init, "legendoh")) { s_spd_addr = 0x32ab0; s_spd_pc = 0x23e32; }
	else if (!strcmp(init, "sb2003")) { s_spd_addr = 0x135800; s_spd_pc = 0x26da4; }
	else if (!strcmp(init, "hrthouse")) { s_spd_addr = 0x2639c; s_spd_pc = 0xf538; }
	else if (!strcmp(init, "spotty")) { s_spd_addr = 0x6626c; s_spd_pc = 0x8560; }

	uint32_t gsize;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx", &gsize);
	s_data = rbx_region_opt("maindata", &s_data_size);
	if (!s_rom || !s_gfx || (s_kind != G_HRTHOUSE && !s_data))
		return -1;
	s_gfx_size = gsize;
	s_gfx_tiles = gsize / 64;
	if (s_kind == G_SPOTTY) {   // init_spotty: the 4bpp ROM expanded into the gfx region
		for (uint32_t x = 0; x + 3 < 0x200000 && x + 3 < gsize && x + 1 < s_data_size; x += 4) {
			s_gfx[x + 1] = (s_data[x + 0] & 0xf0) >> 4;
			s_gfx[x + 0] = (s_data[x + 0] & 0x0f) >> 0;
			s_gfx[x + 3] = (s_data[x + 1] & 0xf0) >> 4;
			s_gfx[x + 2] = (s_data[x + 1] & 0x0f) >> 0;
		}
		uint32_t asz, osz;
		uint8_t *a = rbx_region("audiocpu", &asz), *o = rbx_region("oki", &osz);
		if (!a || !o)
			return -1;
		mcs51_init(&s_acpu, a, asz);
		s_acpu.port_in = acpu_port_in;
		s_acpu.port_out = acpu_port_out;
		oki_init(&s_oki, 1000000, 1, o, osz, 256);
	} else {
		uint32_t qsize;
		s_qcpu = rbx_region("qs1000:cpu", &s_qcpu_size);
		uint8_t *q = rbx_region("qs1000", &qsize);
		if (!s_qcpu || !q)
			return -1;
		qs1000_init(&s_qs, QS_CLOCK, s_qcpu, s_qcpu_size, q, qsize);
		s_qs.p1_in = qs_p1_in;
		s_qs.p3_out = qs_p3_out;
		s_qs.xdata_r = qs_xdata_r;
	}
	s_ram = calloc(1, 0x200000);
	s_vid = calloc(1, 0x20000);
	s_low = calloc(1, 0x10000);
	s_snap = calloc(2, sizeof(lm_snap));
	s_sbuf = calloc(VIS_W * VIS_H, 2);
	s_spri = calloc(VIS_W * VIS_H, 1);
	s_pri = calloc(VIS_W * VIS_H, 1);
	if (!s_ram || !s_vid || !s_low || !s_snap || !s_sbuf || !s_spri || !s_pri || e132xs_init(&s_cpu, E132XS_E1X, 0)) {
		rbx_fail("%s: out of memory", g->set);
		lm_exit();
		return -1;
	}
	if (s_kind == G_HRTHOUSE)   // (its NVRAM's first contents: MAME's nvram default, all 0xff)
		memset(s_low, 0xff, 0x1000);
	memset(s_iram, 0, sizeof(s_iram));
	e132xs_swap32(s_rom, s_rom_size);
	if (s_kind == G_LIMENKO)
		e132xs_swap32(s_data, s_data_size);

	e132xs_t *c = &s_cpu;
	e132xs_map(c, 0x00000000, 0x001fffff, s_ram, 0x200000, 1, 1);
	if (s_kind == G_LIMENKO)
		e132xs_map(c, 0x40000000, 0x403fffff, s_data, s_data_size, 1, 0);
	else if (s_kind == G_HRTHOUSE)
		e132xs_map(c, 0x40000000, 0x4000ffff, NULL, 0, 1, 1);   // (the NVRAM, 0x1000 bytes: the callbacks, unmapped after)
	else
		e132xs_map(c, 0x40000000, 0x4000ffff, s_low, 0x10000, 1, 1);
	e132xs_map(c, 0x80000000, 0x8001ffff, s_vid, 0x20000, 1, 1);
	e132xs_map(c, 0xc0000000, 0xdfffffff, s_iram, 0x2000, 1, 1);   // (iram_8k_map)
	if (s_kind == G_SPOTTY)
		e132xs_map(c, 0xfff00000, 0xffffffff, s_rom, s_rom_size, 1, 0);
	else
		e132xs_map(c, 0xffe00000, 0xffffffff, s_rom, s_rom_size, 1, 0);
	if (s_spd_addr) {   // the speedup word's page: reads through the callbacks
		const uint32_t pa = s_spd_addr & ~0xffffu;
		e132xs_map(c, pa, pa + 0xffff, NULL, 0, 1, 0);
		e132xs_map(c, pa, pa + 0xffff, s_ram + pa, 0x10000, 0, 1);
		e132xs_map_jitread(c, pa, pa + 0xffff, s_ram + pa, 0x10000, &s_spd_pc, 1);   // (the JIT: the page's other loads direct)
	}
	c->read8 = bus_r8;
	c->read16 = bus_r16;
	c->read32 = bus_r32;
	c->write8 = bus_w8;
	c->write16 = bus_w16;
	c->write32 = bus_w32;
	c->io_read = io_r;
	c->io_write = io_w;

	eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, CPU_CLOCK);
	eepser_nv_load(&s_eeprom, g->set);
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_in2 = rbx_port_find("IN2");
	s_sprbit_mask = s_kind == G_SPOTTY ? 0x00080000u : 0x80000000u;

	if (rbx_video_setup(VIS_W, VIS_H, 0x1000) ||
	    (s_kind == G_SPOTTY ? rbx_audio_setup(s_oki.rate) : rbx_audio_setup_stereo(QS_CLOCK / QS1000_RATE_DIV))) {
		lm_exit();
		return -1;
	}
	rbx_video_set_depth(2);
	rbx_prof_name(RBX_PA_DRV, s_pa_names, LM_PA_END - RBX_PA_DRV);
	s_qq_w = s_qq_r = 0;
	s_qq_n = s_qq_lines = 0;
	if (s_kind != G_SPOTTY)
		rbx_aux_set_job(qq_job);
	lm_reset();
	return 0;
}

static void lm_exit(void)
{
	if (s_kind != G_SPOTTY)
		rbx_aux_set_job(NULL);
	eepser_nv_save(&s_eeprom);
	if (getenv("LM_SKIPSTAT"))
		rbx_log("limenko: %llu wait loop rounds taken at once", (unsigned long long)s_spd_skips);
	s_spd_skips = 0;
	e132xs_exit(&s_cpu);
	free(s_ram);
	free(s_vid);
	free(s_low);
	free(s_snap);
	free(s_sbuf);
	free(s_spri);
	free(s_pri);
	free(s_gfxbuf);
	s_ram = s_vid = s_low = s_spri = s_pri = s_gfxbuf = NULL;
	s_snap = NULL;
	s_sbuf = NULL;
}

static void snd_line(void)
{
	if (s_kind == G_SPOTTY) {
		mcs51_execute(&s_acpu, rbx_line_cycles(&s_st.acpu_frac, 4000000 / 12, FRAME_MHZ, LINES));
		const int na = rbx_line_cycles(&s_st.aud_frac, s_oki.rate, FRAME_MHZ, LINES);
		for (int i = 0; i < na; i++)
			rbx_audio_put(oki_sample(&s_oki));
		return;
	}
	const int nq = rbx_line_cycles(&s_st.qs_frac, QS_CLOCK / 12, FRAME_MHZ, LINES);
	int na = rbx_line_cycles(&s_st.aud_frac, QS_CLOCK / QS1000_RATE_DIV, FRAME_MHZ, LINES);
	if (na > 256)
		na = 256;
	qq_put(QQ_LINE, nq, na);
	if (++s_qq_lines >= 8) {
		s_qq_lines = 0;
		rbx_aux_kick();
	}
}

static void lm_frame(void)
{
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		rbx_prof_set(LM_PA_MAIN);
		e132xs_execute(&s_cpu, rbx_line_cycles(&s_st.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		rbx_prof_set(LM_PA_SND);
		snd_line();
	}
	if (s_kind != G_SPOTTY) {
		rbx_prof_set(LM_PA_SND);
		qq_drain();
	}
	// vblank at the frame's end (vblank time 0): the screen update, the interrupt (irq0_line_hold)
	rbx_prof_set(LM_PA_CAPTURE);
	vblank_capture();
	e132xs_set_input(&s_cpu, E132XS_INT1, E132XS_HOLD);
	rbx_prof_set(RBX_PA_DRIVER);
}

static int lm_state(void *ctx, int load)
{
	if (s_kind != G_SPOTTY) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
	int rc = rbx_state_io(ctx, "e132xs", &s_cpu, E132XS_STATE_SIZE) || rbx_state_io(ctx, "ram", s_ram, 0x200000) ||
	         rbx_state_io(ctx, "vid", s_vid, 0x20000) || rbx_state_io(ctx, "low", s_low, 0x10000) ||
	         rbx_state_io(ctx, "iram", s_iram, sizeof(s_iram)) || rbx_state_io(ctx, "misc", &s_st, sizeof(s_st)) ||
	         eepser_state(&s_eeprom, ctx, load, "eeprom");
	if (!rc) {
		if (s_kind == G_SPOTTY)
			rc = rbx_state_io(ctx, "acpu", &s_acpu.st, sizeof(s_acpu.st)) ||
			     rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
		else
			rc = qs1000_state(&s_qs, ctx, load);
	}
	if (rc)
		return -1;
	if (load) {
		e132xs_post_load(&s_cpu);
		spd_forget();
	}
	return 0;
}

static int lm_save(void *ctx) { return lm_state(ctx, 0); }
static int lm_load(void *ctx) { return lm_state(ctx, 1); }
static int lm_supported(const char *machine)
{
	return !strncmp(machine, "limenko", 7) || !strncmp(machine, "hrthouse", 8) || !strncmp(machine, "spotty", 6);
}

const rbx_driver rbx_drv_limenko = { "Limenko Power System 2", lm_init, lm_exit, lm_reset, lm_frame, lm_save, lm_load,
                                     lm_supported, lm_render, NULL };
