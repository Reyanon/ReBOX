/*  Toki (Modular System bootleg): a 68000 with two 16x16 tilemaps, an 8x8 text layer and 16x16 sprites (buffered at
    the VBLANK), a Z80 with two YM2203s and an MSM5205 whose VCK interrupts the Z80; 1024 colours (xBGR 444 on an 8-bit
    bus). Ported from MAME 0.289 src/mame/seibu/toki_ms.cpp (BSD-3-Clause, copyright-holders: David Haywood, Angelo
    Salese).
    This file is part of ReBOX. GPL-2.0-or-later.

    The CPUs interleaved a scanline at a time.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/msm5205.h"
#include "../../video/gfxlayout.h"
#include "../machine/smix.h"
#include "../video/seibu_draw.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

// set_raw(20_MHz_XTAL / 3, 426, 0, 256, 272, 16, 240): 6666666.67 / (426 * 272) = 57.535 Hz
#define FRAME_MHZ 57535
#define LINES 272
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define CPU_CLOCK 10000000
#define SND_CLOCK 4000000
#define YM_CLOCK 1000000
#define MSM_CLOCK 384000
#define NPENS 0x401
#define PEN_BLACK 0x400

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static rbx_gfx s_gtx, s_gspr, s_gbk1, s_gbk2;
static int s_port[3];
static z80 s_snd;
static msm5205_t s_msm;
static smix_t *s_mix;
#define YM_BUF 8192
typedef struct { int16_t off, slice, cnt[2]; } ym_line_t;
static ym_line_t *s_ym_line;   // [LINES]
static int32_t *s_ym_buf;      // [YM_BUF]

typedef struct {
	uint16_t ram[0x10000 / 2];   // 0x60000-0x6ffff (bk1 0x6e800, bk2 0x6f000, text 0x6f800)
	uint16_t spr[0x400 / 2];     // 0x71000
	uint16_t sprbuf[0x400 / 2];
	uint16_t scroll[8];          // 0x73000
	uint8_t pal[0x800];          // 0x70000 (bytes)
	uint8_t zram[2][0x800];
	uint8_t latch, adpcm_data, zirq;
	uint64_t main_frac, snd_frac, ym_frac, msm_frac;
	uint8_t state_end;
} board_t;
static board_t *s_bp;   // (calloc at the init: ADR-040)
#define b (*s_bp)

typedef struct {
	uint16_t bk1[0x400], bk2[0x400], tx[0x400], spr[0x200], scroll[8];
	uint32_t pal[NPENS];
} snap_t;
static snap_t *s_snapp;
#define s_snap (*s_snapp)

// ---- the sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return s_zrom[a];   // (0x8000-0xbfff: the sound bank, never switched: its first entry)
	if (a < 0xc800) return b.zram[0][a & 0x7ff];
	if (a >= 0xd000 && a < 0xd800) return b.zram[1][a & 0x7ff];
	if (a == 0xdfff) return b.latch;
	if (a == 0xe008 || a == 0xe009) return rbx_ym_read(0, a & 1);
	if (a == 0xe00a || a == 0xe00b) return rbx_ym_read(1, a & 1);
	return 0xff;
}

static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a == 0x8000) {   // adpcm_w
		msm5205_reset_w(&s_msm, (v >> 4) & 1);
		b.adpcm_data = v & 0xf;
	} else if (a >= 0xc000 && a < 0xc800)
		b.zram[0][a & 0x7ff] = v;
	else if (a >= 0xd000 && a < 0xd800)
		b.zram[1][a & 0x7ff] = v;
	else if (a == 0xe000 || a == 0xe001)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0xe002 || a == 0xe003)
		rbx_ym_write(1, a & 1, v);
}

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

static void adpcm_int(void)
{
	msm5205_data_w(&s_msm, b.adpcm_data);
	b.zirq = 1;   // (HOLD_LINE)
}

// ---- the main CPU's devices ----
static uint16_t r16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x70000 && a < 0x70800)
		return (uint16_t)(b.pal[a & 0x7fe] << 8 | b.pal[(a & 0x7fe) | 1]);
	switch (a) {
	case 0xc0000: return (uint16_t)rbx_port_read(s_port[0]);
	case 0xc0002: return (uint16_t)rbx_port_read(s_port[1]);
	case 0xc0004: return (uint16_t)(rbx_port_read(s_port[2]) & 0xff);   // (MAME: the high byte no field covers reads 0)
	default: return 0;
	}
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = r16(a & ~1u);
	return (uint8_t)((a & 1) ? v : v >> 8);
}

static void w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x70000 && a < 0x70800) {   // palette_w (umask16 0xffff: a byte an address)
		if (mask & 0xff00) b.pal[a & 0x7fe] = (uint8_t)(v >> 8);
		if (mask & 0x00ff) b.pal[(a & 0x7fe) | 1] = (uint8_t)v;
	} else if (a >= 0x73000 && a < 0x73010) {
		uint16_t *p = &b.scroll[(a & 0xf) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
	} else if (a == 0xc000e && (mask & 0x00ff))
		b.latch = (uint8_t)v;
}

static void w16(uint32_t a, uint16_t v) { w16m(a, v, 0xffff); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		w16m(a & ~1u, v, 0x00ff);
	else
		w16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- the drawing ----
static void tile_layer(const uint16_t *ram, const rbx_gfx *g, uint16_t cbase, int sx, int sy, int transpen)
{
	for (int r = 0; r < VIS_H; r++)
		sd_tile_row(rbx_video.bitmap + r * rbx_video.pitch, NULL, 0, ram, 32, 4, 511, (r + VIS_Y0 + sy) & 511, sx, g, 0,
		            0, cbase, transpen, VIS_W);
}

static void draw_sprites(void)
{
	const sd_target tg = { rbx_video.bitmap, rbx_video.pitch, 0, VIS_Y0, VIS_W, VIS_H, NULL };
	const int bank_size = 0x400 / 4;
	for (int offs = bank_size - 2; offs >= 2; offs -= 2) {
		const uint16_t *lo = &s_snap.spr[offs], *hi = &s_snap.spr[offs + bank_size];
		const int y = 240 - (lo[0] & 0xff);
		int x = lo[1] >> 8;
		if (!(hi[0] & 0x8000))
			x -= 256;
		const int flipx = (lo[1] & 0x40) != 0;
		uint32_t tile = (uint32_t)(lo[0] >> 8) | (uint32_t)(lo[1] & 0x0f) << 8;
		if (lo[1] & 0x20)
			tile |= 0x1000;
		const uint32_t color = (hi[0] & 0x0f00) >> 8;
		sd_transpen(&tg, &s_gspr, tile, color * 16, flipx, 0, x, y, 15);
	}
}

static void tk_render(void)
{
	memcpy(rbx_video.palette, s_snap.pal, sizeof(s_snap.pal));
	const uint16_t *sc = s_snap.scroll;
	const int sx1 = (0x33 - sc[0]) & 0x1ff, sy1 = (511 - sc[1]) & 0x1ff;
	const int sx2 = (0x31 - sc[2]) & 0x1ff, sy2 = (511 - sc[3]) & 0x1ff;
	for (int r = 0; r < VIS_H; r++) {
		uint16_t *d = rbx_video.bitmap + r * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = PEN_BLACK;
	}
	if (sc[4] & 1) {
		tile_layer(s_snap.bk2, &s_gbk2, 0x300, sx2, sy2, -1);
		tile_layer(s_snap.bk1, &s_gbk1, 0x200, sx1, sy1, 15);
	} else {
		tile_layer(s_snap.bk1, &s_gbk1, 0x200, sx1, sy1, -1);
		tile_layer(s_snap.bk2, &s_gbk2, 0x300, sx2, sy2, 15);
	}
	draw_sprites();
	for (int r = 0; r < VIS_H; r++)   // the text layer (256x256, code | 0x1000)
		sd_tile_row(rbx_video.bitmap + r * rbx_video.pitch, NULL, 0, s_snap.tx, 32, 3, 255, (r + VIS_Y0) & 255, 0, &s_gtx,
		            0x1000, 0, 0x100, 15, VIS_W);
}

static inline int pal4(int v) { return v << 4 | v; }

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap.bk1, b.ram + (0xe800 >> 1), sizeof(s_snap.bk1));
	memcpy(s_snap.bk2, b.ram + (0xf000 >> 1), sizeof(s_snap.bk2));
	memcpy(s_snap.tx, b.ram + (0xf800 >> 1), sizeof(s_snap.tx));
	memcpy(s_snap.spr, b.sprbuf, sizeof(s_snap.spr));
	memcpy(s_snap.scroll, b.scroll, sizeof(s_snap.scroll));
	for (int i = 0; i < 0x400; i++) {   // xBGR 444 over an 8-bit bus
		const int r = b.pal[i] & 15, g = b.pal[i] >> 4, bl = b.pal[i | 0x400] & 15;
		s_snap.pal[i] = (uint32_t)pal4(r) << 16 | (uint32_t)pal4(g) << 8 | (uint32_t)pal4(bl);
	}
	s_snap.pal[PEN_BLACK] = 0;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void tk_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z80_init(&s_snd);
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = z_in;
	s_snd.port_out = z_out;
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	msm5205_reset(&s_msm);
	s_mix->n = 0;
	s_mix->frac = 0;
}

static void tk_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	rbx_gfx_free(&s_gtx);
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gbk1);
	rbx_gfx_free(&s_gbk2);
	free(s_bp);
	s_bp = NULL;
	free(s_snapp);
	s_snapp = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_ym_line);
	s_ym_line = NULL;
	free(s_ym_buf);
	s_ym_buf = NULL;
}

// descramble_16x16tiles: bitswap<20>(i, 19,18,17,16,15,12,11,10,9,8,7,6,5,14,13,4,3,2,1,0)
static int descramble(uint8_t *src, uint32_t len)
{
	static const int bits[20] = { 19, 18, 17, 16, 15, 12, 11, 10, 9, 8, 7, 6, 5, 14, 13, 4, 3, 2, 1, 0 };
	uint8_t *buf = (uint8_t *)malloc(len);
	if (!buf)
		return -1;
	for (uint32_t i = 0; i < len; i++)
		buf[sd_bitswap(i, 20, bits)] = src[i];
	memcpy(src, buf, len);
	free(buf);
	return 0;
}

static int tk_init(const rbx_game *g)
{
	uint32_t ts, ss, s3, s4;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	const uint8_t *tx = rbx_region("gfx1", &ts), *sp = rbx_region("sprites", &ss);
	uint8_t *g3 = rbx_region("gfx3", &s3), *g4 = rbx_region("gfx4", &s4);
	if (!s_rom || s_rom_size < 0x60000 || !s_zrom || s_zrom_size < 0x10000 || !tx || !sp || !g3 || !g4) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = calloc(1, sizeof(board_t));
	s_snapp = calloc(1, sizeof(snap_t));
	s_mix = calloc(1, sizeof(*s_mix));
	s_ym_line = calloc(LINES, sizeof(*s_ym_line));
	s_ym_buf = calloc(YM_BUF, sizeof(*s_ym_buf));
	if (!s_bp || !s_snapp || !s_mix || !s_ym_line || !s_ym_buf || descramble(g3, s3) || descramble(g4, s4)) {
		rbx_fail("%s: out of memory", g->set);
		tk_exit();
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	{   // tiles16x16x4_layout, tiles8x8x4_layout (planes 0, 8, 16, 24 of a 32-bit row)
		static const uint32_t pl[4] = { 0, 8, 16, 24 };
		static const uint32_t x16[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 512, 513, 514, 515, 516, 517, 518, 519 };
		static const uint32_t y16[16] = { 0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448, 480 };
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 };
		const rbx_gfx_layout l16 = { 16, 16, 4, pl, x16, y16, 1024 }, l8 = { 8, 8, 4, pl, x8, y16, 256 };
		if (rbx_gfx_decode(&s_gtx, &l8, tx, ts) || rbx_gfx_decode(&s_gspr, &l16, sp, ss) ||
		    rbx_gfx_decode(&s_gbk1, &l16, g3, s3) || rbx_gfx_decode(&s_gbk2, &l16, g4, s4)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			tk_exit();
			return -1;
		}
	}
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 38;   // (0.15 the SSG channels, 0.10 the FM)
	yc.gain[3] = 26;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1) || rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1) ||
	    rbx_audio_setup(48000) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		tk_exit();
		return -1;
	}
	smix_init(s_mix, 48000, FRAME_MHZ, LINES);
	msm5205_init(&s_msm, MSM_CLOCK, MSM5205_S48_4B, adpcm_int);
	static const char *const names[3] = { "DSW", "INPUTS", "SYSTEM" };
	for (int i = 0; i < 3; i++)
		s_port[i] = rbx_port_find(names[i]);
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	m68k_bus_map(0x000000, 0x05ffff, s_rom, 0x60000, 1, 0);
	m68k_bus_map(0x060000, 0x06ffff, b.ram, sizeof(b.ram), 1, 1);
	m68k_bus_map(0x071000, 0x0713ff, b.spr, sizeof(b.spr), 1, 1);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	tk_reset();
	return 0;
}

static void tk_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {   // the VBLANK: the screen (MAME's frame_update first), the sprite buffer, IRQ 1
			capture();
			memcpy(b.sprbuf, b.spr, sizeof(b.sprbuf));   // (vblank_copy_rising)
			m68k_bus_hold_irq(1);
		}
		m68k_execute(rbx_line_cycles(&b.main_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		int irq = b.zirq;
		s_snd.int_data = 0xff;
		z80_run(&s_snd, s_snd.cyc + (unsigned long)rbx_line_cycles(&b.snd_frac, SND_CLOCK, FRAME_MHZ, LINES), &irq, 1);
		b.zirq = (uint8_t)irq;
		smix_begin(s_mix);
		const uint32_t yc = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		ym_line_t *yl = &s_ym_line[line];
		yl->off = (int16_t)s_mix->n;
		yl->slice = (int16_t)s_mix->slice;
		for (int i = 0; i < 2; i++)
			yl->cnt[i] = (int16_t)rbx_ym_advance(i, yc, s_mix->tmp, SMIX_TMP);
		msm5205_advance(&s_msm, (uint32_t)rbx_line_cycles(&b.msm_frac, MSM_CLOCK, FRAME_MHZ, LINES));
		smix_level(s_mix, msm5205_output(&s_msm) * 64 / 256);   // (0.25)
		smix_end(s_mix);
	}
	for (int i = 0; i < 2; i++) {   // the frame's YM samples into the lines' slices
		int total = 0;
		for (int line = 0; line < LINES; line++)
			total += s_ym_line[line].cnt[i];
		if (total > YM_BUF)
			total = YM_BUF;
		memset(s_ym_buf, 0, sizeof(int32_t) * (size_t)total);
		rbx_ym_async_take(i, s_ym_buf, total);
		int pos = 0;
		for (int line = 0; line < LINES; line++) {
			const ym_line_t *yl = &s_ym_line[line];
			const int cnt = pos + yl->cnt[i] <= total ? yl->cnt[i] : total - pos;
			smix_stretch(s_mix->out + yl->off, yl->slice, s_ym_buf + pos, cnt);
			pos += cnt;
		}
	}
	smix_flush(s_mix);
}

static int tk_state(void *ctx, int load)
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
	int rc = rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "tokims", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	z80 c = s_snd;
	rc |= rbx_state_io(ctx, "tokims_snd", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "tokims_msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		c.read_byte = snd_read;
		c.write_byte = snd_write;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = NULL;
		c.op_rom = NULL;
		s_snd = c;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int tk_save(void *ctx) { return tk_state(ctx, 0); }
static int tk_load(void *ctx) { return tk_state(ctx, 1); }
static int tk_supported(const char *m) { return !strcmp(m, "tokims"); }

const rbx_driver rbx_drv_tokims = { "Seibu Toki (Modular System)", tk_init, tk_exit, tk_reset, tk_frame, tk_save, tk_load,
                                    tk_supported, tk_render, NULL };
