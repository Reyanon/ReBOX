/*  Tehkan World Cup, Gridiron Fight and Tee'd Off. Ported from MAME 0.289 src/mame/tecmo/tehkanwc.cpp (BSD-3-Clause,
    copyright-holders: Ernesto Corvi, Roberto Fresca).
    Three Z80 at 4.608 MHz: the main and sub CPUs share the video, palette and work RAM at c800-ec02, the sound CPU has
    two YM2149 (the bootleg: AY-3-8910) and an MSM5205 whose ADPCM address the first one's ports set and the second's
    read back. Trackballs read as counters from their reset values. A 512x256 layer of 16x8 tiles, a 32x32 layer of 8x8
    tiles split in two by an attribute bit (behind or in front of the sprites), 256 sprites of 16x16, 768 colours
    (xBGR 444, big-endian). All three CPUs' IRQ at vblank (HOLD_LINE); the main CPU holds the others in reset.
    Not done: Gridiron Fight's formation LEDs (the panel's outputs), the watchdog.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5205u.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 4608000
#define AY_HZ 1536000
#define FPS_MHZ 60606                 // 6.144 MHz / (384 x 264)
#define LINE_CPU 288                  // CPU clocks a line
#define VTOTAL 264
#define VBSTART 240
#define VBEND 16
#define VIS_H (VBSTART - VBEND)

static uint8_t *s_rom, *s_subrom, *s_srom, *s_adpcm;
static uint32_t s_rom_size, s_subrom_size, s_srom_size, s_adpcm_size;
static rbx_gfx s_chr, s_sprg, s_tile;
static z80 s_m, s_sub, s_s;
static ay8910_t s_ay[2];
static msm5205u_t s_msm;
static int s_port[10];   // P1X P1Y P2X P2Y P1BUT P2BUT SYSTEM DSW1 DSW2 DSW3
static uint8_t s_but_mask, s_dsw1_mask;   // (the bits the ports define: MAME reads the others as 0)
static uint8_t *s_subram;   // (8000-c7ff of the sub CPU, 18 KB)
static int32_t s_mix[2048];
static int s_mix_n;

static struct tw_state {
	uint8_t ram[0x800], share[0x800], vram[0x400], cram[0x400], pal[0x600], pal2[0x200], vram2[0x800], spr[0x400];
	uint8_t sram[0x800];
	uint8_t scroll_x[2], scroll_y, flipx, flipy, latch, latch2, sub_reset, snd_reset, toggle;
	uint8_t irq_m, irq_sub, irq_s;
	int32_t track_reset[4];
	uint16_t msm_offs;
	uint64_t frac_a;
	int64_t clk;
	uint8_t state_end;
} t;

static struct {
	uint8_t vram[0x400], cram[0x400], pal[0x600], vram2[0x800], spr[0x400], scroll_x[2], scroll_y, flipx, flipy;
} *s_snap;

// ---- the shared memory (c800-ec02) ----
static int shared_rd(uint16_t a, uint8_t *v)
{
	if (a < 0xc800 || a > 0xec02) return 0;
	if (a < 0xd000) *v = t.share[a & 0x7ff];
	else if (a < 0xd400) *v = t.vram[a & 0x3ff];
	else if (a < 0xd800) *v = t.cram[a & 0x3ff];
	else if (a < 0xde00) *v = t.pal[a - 0xd800];
	else if (a < 0xe000) *v = t.pal2[a & 0x1ff];
	else if (a < 0xe800) *v = t.vram2[a & 0x7ff];
	else if (a < 0xec00) *v = t.spr[a & 0x3ff];
	else *v = 0;
	return 1;
}
static int shared_wr(uint16_t a, uint8_t v)
{
	if (a < 0xc800 || a > 0xec02) return 0;
	if (a < 0xd000) t.share[a & 0x7ff] = v;
	else if (a < 0xd400) t.vram[a & 0x3ff] = v;
	else if (a < 0xd800) t.cram[a & 0x3ff] = v;
	else if (a < 0xde00) t.pal[a - 0xd800] = v;
	else if (a < 0xe000) t.pal2[a & 0x1ff] = v;
	else if (a < 0xe800) t.vram2[a & 0x7ff] = v;
	else if (a < 0xec00) t.spr[a & 0x3ff] = v;
	else if (a < 0xec02) t.scroll_x[a & 1] = v;
	else t.scroll_y = v;
	return 1;
}

// ---- main CPU ----
static uint8_t track_r(int i) { return (uint8_t)(rbx_port_read(s_port[i]) - (uint32_t)t.track_reset[i]); }

static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_rom[a];
	if (a < 0xc800) return t.ram[a & 0x7ff];
	if (a == 0xda00) return 0x80;   // (teedoff_unk_r)
	uint8_t v;
	if (shared_rd(a, &v)) return v;
	switch (a) {
	case 0xf800: return track_r(0);
	case 0xf801: return track_r(1);
	case 0xf802: case 0xf806: return (uint8_t)rbx_port_read(s_port[6]);
	case 0xf803: return (uint8_t)(rbx_port_read(s_port[4]) & s_but_mask);
	case 0xf810: return track_r(2);
	case 0xf811: return track_r(3);
	case 0xf813: return (uint8_t)(rbx_port_read(s_port[5]) & s_but_mask);
	case 0xf820: return t.latch2;
	case 0xf840: return (uint8_t)rbx_port_read(s_port[8]);
	case 0xf850: return (uint8_t)rbx_port_read(s_port[9]);
	case 0xf870: return (uint8_t)(rbx_port_read(s_port[7]) & s_dsw1_mask);
	default: return 0;
	}
}

static void cpu_setup(z80 *z, int which);

static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xc800) { t.ram[a & 0x7ff] = v; return; }
	if (shared_wr(a, v)) return;
	switch (a) {
	case 0xf800: case 0xf801: t.track_reset[a & 1] = (int32_t)(rbx_port_read(s_port[a & 1]) + v); break;
	case 0xf810: case 0xf811: t.track_reset[2 + (a & 1)] = (int32_t)(rbx_port_read(s_port[2 + (a & 1)]) + v); break;
	case 0xf820:   // (sound_command_w: the latch and an NMI pulse)
		t.latch = v;
		z80_gen_nmi(&s_s);
		break;
	case 0xf840:   // (sub_cpu_reset_w: 0 holds the sub CPU in reset)
		if (!v && !t.sub_reset) cpu_setup(&s_sub, 1);
		t.sub_reset = !v;
		break;
	case 0xf850:   // (sound_cpu_reset_w, msm_reset_w)
		if (!v && !t.snd_reset) cpu_setup(&s_s, 2);
		t.snd_reset = !v;
		msm5205u_reset_w(&s_msm, !v);
		break;
	case 0xf860: t.flipx = (v & 0x40) != 0; break;
	case 0xf870: t.flipy = (v & 0x40) != 0; break;
	default: break;
	}
}

// ---- sub CPU ----
static uint8_t sub_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_subrom_size ? s_subrom[a] : 0;
	if (a < 0xc800) return s_subram[a - 0x8000];
	uint8_t v;
	if (shared_rd(a, &v)) return v;
	return 0;
}
static void sub_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xc800) { s_subram[a - 0x8000] = v; return; }
	shared_wr(a, v);
}

// ---- sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_srom_size ? s_srom[a] : 0;
	if (a < 0x4800) return t.sram[a & 0x7ff];
	if (a == 0xc000) return t.latch;
	return 0;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x4000 && a < 0x4800) t.sram[a & 0x7ff] = v;
	else if (a == 0x8001) msm5205u_reset_w(&s_msm, !v);
	else if (a == 0xc000) t.latch2 = v;
}
static uint8_t s_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p == 0) return ay8910_data_r(&s_ay[0]);
	if (p == 2) return ay8910_data_r(&s_ay[1]);
	return 0;
}
static void s_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p > 3) return;
	ay8910_t *ay = &s_ay[p >> 1];
	if (p & 1) ay8910_address_w(ay, v);   // (data_address_w: offset 0 the data, 1 the address)
	else ay8910_data_w(ay, v);
}
static void ay_porta_w(void *u, uint8_t v) { (void)u; t.msm_offs = (uint16_t)((t.msm_offs & 0xff00) | v); }
static void ay_portb_w(void *u, uint8_t v) { (void)u; t.msm_offs = (uint16_t)((t.msm_offs & 0x00ff) | v << 8); }
static uint8_t ay_porta_r(void *u) { (void)u; return (uint8_t)(t.msm_offs & 0xff); }
static uint8_t ay_portb_r(void *u) { (void)u; return (uint8_t)(t.msm_offs >> 8); }

static void adpcm_int(msm5205u_t *m, void *user)
{
	(void)user;
	const uint8_t d = s_adpcm[t.msm_offs & 0x7fff & (s_adpcm_size - 1)];
	if (!t.toggle)
		msm5205u_data_w(m, (d >> 4) & 0x0f);
	else {
		msm5205u_data_w(m, d & 0x0f);
		t.msm_offs++;
	}
	t.toggle ^= 1;
}

// ---- video ----
static uint32_t pal_rgb(const uint8_t *pal, int i)
{
	const unsigned v = (unsigned)pal[i * 2] << 8 | pal[i * 2 + 1];   // (xBGR 444, big-endian)
	const unsigned r = v & 15, g = (v >> 4) & 15, bl = (v >> 8) & 15;
	return (r * 17) << 16 | (g * 17) << 8 | bl * 17;
}

// the fg layer's tiles of one category (attribute bit 5 clear: 1, set: 0), pen 0 clear
static void draw_fg(int cat, uint16_t *bm, int pitch)
{
	const int fx = s_snap->flipx, fy = s_snap->flipy;
	for (int y = VBEND; y < VBSTART; y++) {
		const int ly = fy ? 255 - y : y;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fx ? 255 - x : x;
			const int ti = (ly >> 3) * 32 + (lx >> 3);
			const uint8_t attr = s_snap->cram[ti];
			if (((attr & 0x20) ? 0 : 1) != cat)
				continue;
			const uint32_t code = s_snap->vram[ti] + ((uint32_t)(attr & 0x10) << 4);
			int px = lx & 7, py = ly & 7;
			if (attr & 0x40) px = 7 - px;
			if (attr & 0x80) py = 7 - py;
			const uint8_t pen = s_chr.pix[(size_t)(code % s_chr.count) * 64 + py * 8 + px];
			if (pen)
				d[x] = (uint16_t)((attr & 0x0f) * 16 + pen);
		}
	}
}

static void tw_render(void)
{
	for (int i = 0; i < 768; i++)
		rbx_video.palette[i] = pal_rgb(s_snap->pal, i);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fx = s_snap->flipx, fy = s_snap->flipy;
	const int sx = s_snap->scroll_x[0] + 256 * s_snap->scroll_x[1], sy = s_snap->scroll_y;
	for (int y = VBEND; y < VBSTART; y++) {   // the background: 32x32 tiles of 16x8, opaque
		const int ly = fy ? 255 - ((y - sy) & 255) : (y + sy) & 255;
		uint16_t *d = bm + (y - VBEND) * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = fx ? 511 - ((x + 256 - sx) & 511) : (x + sx) & 511;
			const int ti = (ly >> 3) * 32 + (lx >> 4);
			const uint8_t attr = s_snap->vram2[ti * 2 + 1];
			const uint32_t code = s_snap->vram2[ti * 2] + ((uint32_t)(attr & 0x30) << 4);
			int px = lx & 15, py = ly & 7;
			if (attr & 0x40) px = 15 - px;
			if (attr & 0x80) py = 7 - py;
			d[x] = (uint16_t)(512 + (attr & 0x0f) * 16 + s_tile.pix[(size_t)(code % s_tile.count) * 128 + py * 16 + px]);
		}
	}
	draw_fg(0, bm, pitch);
	for (int offs = 0; offs < 0x400; offs += 4) {
		const uint8_t *s = s_snap->spr + offs;
		const uint8_t attr = s[1];
		const uint32_t code = s[0] + ((uint32_t)(attr & 0x08) << 5);
		const int color = attr & 0x07;
		int flx = (attr >> 6) & 1, fly = (attr >> 7) & 1;
		int px = s[2] + ((attr & 0x20) << 3) - 128, py = s[3];
		if (fx) { px = 240 - px; flx = !flx; }
		if (fy) { py = 240 - py; fly = !fly; }
		const uint8_t *src = s_sprg.pix + (size_t)(code % s_sprg.count) * 256;
		for (int y = 0; y < 16; y++) {
			const int dy = py + y;
			if (dy < VBEND || dy >= VBSTART) continue;
			const uint8_t *row = src + (fly ? 15 - y : y) * 16;
			uint16_t *d = bm + (dy - VBEND) * pitch;
			for (int x = 0; x < 16; x++) {
				const int dx = px + x;
				if (dx < 0 || dx > 255) continue;
				const uint8_t p = row[flx ? 15 - x : x];
				if (p) d[dx] = (uint16_t)(256 + color * 16 + p);
			}
		}
	}
	draw_fg(1, bm, pitch);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t.vram, sizeof(t.vram));
	memcpy(s_snap->cram, t.cram, sizeof(t.cram));
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	memcpy(s_snap->vram2, t.vram2, sizeof(t.vram2));
	memcpy(s_snap->spr, t.spr, sizeof(t.spr));
	memcpy(s_snap->scroll_x, t.scroll_x, 2);
	s_snap->scroll_y = t.scroll_y;
	s_snap->flipx = t.flipx;
	s_snap->flipy = t.flipy;
	rbx_video_frame_done();
}

// ---- frame (from vblank start, as MAME's screen) ----
static void run_cpu(z80 *z, int64_t end, uint8_t *irq, int held)
{
	const unsigned long e = (unsigned long)end;
	if (held) {   // (in reset: no time spent)
		z->cyc = e;
		return;
	}
	if ((long)(z->cyc - e) >= 0)
		return;
	int line = *irq;
	z80_run(z, e, &line, 1);
	*irq = (uint8_t)line;
}

static void hold_irq(z80 *z, uint8_t *irq, int held)
{
	if (held)
		return;
	*irq = 1;
	z80_check_interrupts(z, 1);
	if (!z->int_pending) *irq = 0;
}

static void tw_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t rate = ay8910_rate(&s_ay[0]);
	for (int i = 0; i < VTOTAL; i++) {
		const int64_t end = t.clk + (int64_t)(i + 1) * LINE_CPU;
		run_cpu(&s_m, end, &t.irq_m, 0);
		run_cpu(&s_sub, end, &t.irq_sub, t.sub_reset);
		run_cpu(&s_s, end, &t.irq_s, t.snd_reset);
		const int n = rbx_line_cycles(&t.frac_a, AY_HZ, FPS_MHZ, VTOTAL);
		int32_t buf[2][32];
		memset(buf, 0, sizeof(buf));
		const int k = ay8910_render(&s_ay[0], (uint32_t)n, buf[0], 32);
		ay8910_render(&s_ay[1], (uint32_t)n, buf[1], 32);
		for (int j = 0; j < k; j++)
			buf[0][j] += buf[1][j];
		msm5205u_render(&s_msm, buf[0], k, rate, 115);   // (0.45)
		for (int j = 0; j < k && s_mix_n < 2048; j++)
			s_mix[s_mix_n++] = buf[0][j];
	}
	t.clk += (int64_t)VTOTAL * LINE_CPU;
	vblank_capture();
	hold_irq(&s_m, &t.irq_m, 0);
	hold_irq(&s_sub, &t.irq_sub, t.sub_reset);
	hold_irq(&s_s, &t.irq_s, t.snd_reset);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z, int which)
{
	const unsigned long cyc = z->cyc;
	z80_init(z);
	z->cyc = cyc;
	z->read_byte = which == 0 ? m_rd : which == 1 ? sub_rd : s_rd;
	z->write_byte = which == 0 ? m_wr : which == 1 ? sub_wr : s_wr;
	z->port_in = which == 2 ? s_in : NULL;
	z->port_out = which == 2 ? s_out : NULL;
	z->userdata = NULL;
	z->int_data = 0xff;
}

static void tw_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	memset(s_subram, 0, 0x4800);
	memset(&s_m, 0, sizeof(s_m));
	memset(&s_sub, 0, sizeof(s_sub));
	memset(&s_s, 0, sizeof(s_s));
	cpu_setup(&s_m, 0);
	cpu_setup(&s_sub, 1);
	cpu_setup(&s_s, 2);
	for (int c = 0; c < 2; c++)
		ay8910_reset(&s_ay[c]);
	msm5205u_reset(&s_msm);
	s_mix_n = 0;
}

static int tw_supported(const char *m) { (void)m; return 1; }

static void tw_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr); rbx_gfx_free(&s_sprg); rbx_gfx_free(&s_tile);
	free(s_snap); s_snap = NULL;
	free(s_subram); s_subram = NULL;
}

static const uint32_t s_nib_x[8] = { 4, 0, 12, 8, 20, 16, 28, 24 };   // (low nibble first)

static int decode(rbx_gfx *g, int w, int h, const uint8_t *rom, uint32_t len)
{
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xo[16], yo[16];
	for (int i = 0; i < 8; i++) {
		xo[i] = s_nib_x[i];
		xo[i + 8] = 256u + s_nib_x[i];
		yo[i] = (uint32_t)i * 32;
		yo[i + 8] = 512u + (uint32_t)i * 32;
	}
	const uint32_t inc = w == 8 ? 256u : h == 16 ? 1024u : 512u;
	const rbx_gfx_layout l = { w, h, 4, planes, xo, yo, inc };
	return rbx_gfx_decode(g, &l, rom, len);
}

static int tw_init(const rbx_game *g)
{
	uint32_t cs = 0, ss = 0, ts = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_subrom = rbx_region("sub", &s_subrom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	s_adpcm = rbx_region("adpcm", &s_adpcm_size);
	const uint8_t *c = rbx_region("gfx1", &cs), *sp = rbx_region("gfx2", &ss), *tl = rbx_region("gfx3", &ts);
	if (!s_rom || s_rom_size < 0xc000 || !s_subrom || !s_srom || !s_adpcm || s_adpcm_size < 0x8000 || !c || !sp || !tl) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_snap = calloc(1, sizeof(*s_snap));
	s_subram = calloc(1, 0x4800);
	if (!s_snap || !s_subram || decode(&s_chr, 8, 8, c, cs) || decode(&s_sprg, 16, 16, sp, ss) ||
	    decode(&s_tile, 16, 8, tl, ts)) {
		rbx_fail("%s: out of memory", g->set);
		tw_exit();
		return -1;
	}
	static const char *const tags[10] = { "P1X", "P1Y", "P2X", "P2Y", "P1BUT", "P2BUT", "SYSTEM", "DSW1", "DSW2", "DSW3" };
	for (int i = 0; i < 10; i++)
		s_port[i] = rbx_port_find(tags[i]);
	const int dsw4 = !strcmp(g->set, "tehkanwcd") || !strcmp(g->set, "tehkanwch");   // (INPUT_PORTS tehkanwcd)
	s_but_mask = dsw4 ? 0x2f : 0x20;
	s_dsw1_mask = dsw4 ? 0xff : 0x0f;
	const int ym = strcmp(g->machine, "tehkanwcb") != 0;
	for (int i = 0; i < 2; i++) {   // (0.25 each)
		ay8910_init(&s_ay[i], ym ? AY8910_TYPE_YM2149 : AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 64, 4, 0);
		s_ay[i].user = NULL;
	}
	s_ay[0].port_a_write = ay_porta_w;
	s_ay[0].port_b_write = ay_portb_w;
	s_ay[1].port_a_read = ay_porta_r;
	s_ay[1].port_b_read = ay_portb_r;
	msm5205u_init(&s_msm, 384000, MSM5205_S48_4B, adpcm_int, NULL);
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(256, VIS_H, 768)) {
		rbx_fail("%s: out of memory", g->set);
		tw_exit();
		return -1;
	}
	tw_reset();
	return 0;
}

static int tw_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "tw", &t, (uint32_t)offsetof(struct tw_state, state_end));
	rc |= rbx_state_io(ctx, "subram", s_subram, 0x4800);
	z80 *zs[3] = { &s_m, &s_sub, &s_s };
	static const char *const tag[3] = { "main", "sub", "snd" };
	for (int i = 0; i < 3; i++) {
		z80 z = *zs[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			const z80 keep = *zs[i];
			z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
			z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
			*zs[i] = z;
		}
	}
	static const char *const at[2] = { "ay0", "ay1" };
	for (int c = 0; c < 2; c++)
		rc |= rbx_state_io(ctx, at[c], &s_ay[c], ay8910_state_size());
	rc |= rbx_state_io(ctx, "msm", &s_msm, MSM5205_STATE_SIZE);
	return rc ? -1 : 0;
}
static int tw_save(void *ctx) { return tw_state(ctx, 0); }
static int tw_load(void *ctx) { return tw_state(ctx, 1); }

const rbx_driver rbx_drv_tehkanwc = { "Tehkan World Cup", tw_init, tw_exit, tw_reset, tw_frame, tw_save, tw_load,
                                      tw_supported, tw_render, NULL };
