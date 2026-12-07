/*  Jaleco Sky Fox / Exerizer. Ported from MAME 0.289 src/mame/jaleco/skyfox.cpp (BSD-3-Clause, copyright-holders:
    Luca Elia) and the compute_res_net of src/emu/video/resnet.cpp (BSD-3-Clause, copyright-holders: Couriersud).
    A Z80 at 4 MHz without interrupts (it polls the vblank bit; the coins are on its NMI), 256 sprites of 8x8, 16x16 or
    32x32 x 8 bits over a background of stars drawn from a ROM; a 256-colour PROM palette. Sound: a Z80 at 1.79 MHz
    polling the latch, two YM2203 (0.80). 320 x 224 (ROT90) at 62.65 Hz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 4000000
#define SND_CLOCK (14318181 / 8)
#define LINES 256
#define VBL_LINE 240
#define VBL_END 24      // (vblank_time 2500 us: about 40 lines, into the next frame)
#define VIS_X 0x60
#define VIS_Y 16
#define VIS_W 320
#define VIS_H 224
#define FRAME_MHZ 62650u
#define TTL_VOL 0.05   // (resnet.h)
#define TTL_VOH 4.0

static uint8_t *s_rom, *s_zrom, *s_spr, *s_bgrom;
static uint32_t s_rom_size, s_zrom_size, s_spr_size, s_bgrom_size;
static int s_port_in, s_port_dsw0, s_port_dsw1, s_port_dsw2, s_port_coins;
static z80 s_main, s_snd;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t s_pal[256];

static struct sf_state {
	uint8_t ram[0x2000];   // c000-dfff (sprites at d000, the stars' RAM at d400)
	uint8_t zram[0x800];
	uint8_t bg_ctrl, latch, vblank, coin_line;
	uint64_t main_frac, snd_frac, ym_frac;
	unsigned long main_end, snd_end;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t spr[0x400];
	uint8_t bgram[0x100];
	uint8_t bg_ctrl;
} *s_snap;

// ---- the main CPU ----
static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xe000)
		return b.ram[a - 0xc000];
	switch (a) {
	case 0xe000: return (uint8_t)rbx_port_read(s_port_in);
	case 0xe001: return (uint8_t)rbx_port_read(s_port_dsw0);
	case 0xe002: return (uint8_t)((rbx_port_read(s_port_dsw1) & 0xfe) | (b.vblank ? 0 : 1));   // (bit 0: vblank, active low)
	case 0xf001: return (uint8_t)rbx_port_read(s_port_dsw2);
	default: return 0;
	}
}
static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xe000)
		b.ram[a - 0xc000] = v;
	else if (a == 0xe008)
		b.bg_ctrl = v;
	else if (a == 0xe009)
		b.latch = v;
}
static uint8_t m_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void m_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x8800)
		return b.zram[a - 0x8000];
	switch (a) {
	case 0xa000: case 0xa001: return rbx_ym_read(0, a & 1);
	case 0xc000: case 0xc001: return rbx_ym_read(1, a & 1);
	case 0xb000: return b.latch;
	default: return 0;
	}
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800)
		b.zram[a - 0x8000] = v;
	else if (a == 0xa000 || a == 0xa001)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0xc000 || a == 0xc001)
		rbx_ym_write(1, a & 1, v);
}

static void z_hook(void)
{
	s_main.read_byte = m_rd;
	s_main.write_byte = m_wr;
	s_main.port_in = m_in;
	s_main.port_out = m_out;
	s_snd.read_byte = s_rd;
	s_snd.write_byte = s_wr;
	s_snd.port_in = m_in;
	s_snd.port_out = m_out;
}

// ---- video ----
// one 8x8 element at (sx, sy) in the 512 x 256 screen, pen 0xff transparent
static void put8(uint32_t code, int flipx, int flipy, int sx, int sy, uint16_t *bm, int pitch)
{
	const uint32_t n = s_spr_size / 64;
	if (!n)
		return;
	if (code >= n)
		code %= n;
	const uint8_t *src = s_spr + code * 64;
	for (int y = 0; y < 8; y++) {
		const int dy = sy + y - VIS_Y;
		if (dy < 0 || dy >= VIS_H)
			continue;
		const uint8_t *row = src + (flipy ? 7 - y : y) * 8;
		uint16_t *d = bm + dy * pitch;
		for (int x = 0; x < 8; x++) {
			const int dx = sx + x - VIS_X;
			if (dx < 0 || dx >= VIS_W)
				continue;
			const uint8_t pix = row[flipx ? 7 - x : x];
			if (pix != 0xff)
				d[dx] = pix;
		}
	}
}

static void sf_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = 0xff;
	const uint8_t ctrl = s_snap->bg_ctrl;
	// the stars
	const int blinking = ctrl & 0x8, pattern = (ctrl & 0x6) >> 1;
	if (s_bgrom_size >= 0x8000)
		for (int i = 0; i < 0x1000; i++) {
			const int ro = 0xe0 + (i & 0xf) * 2;
			const int pos = s_snap->bgram[ro + 1] * 2 + ((s_snap->bgram[ro] & 0x80) ? 1 : 0);
			const int offs = (i * 2) % 0x2000 + pattern * 0x2000;
			const int pen = s_bgrom[offs];
			const int x = (s_bgrom[offs + 1] * 2 + pos + 0x5b) % 512 - VIS_X;
			const int y = ((i >> 4) + 1) % 256 - VIS_Y;
			if (((ctrl >> 4) & 3) != (pen & 3) || !blinking)
				if (x >= 0 && x < VIS_W && y >= 0 && y < VIS_H)
					bm[y * pitch + x] = (uint16_t)pen;
		}
	// the sprites
	const int shift = (ctrl & 0x80) ? (4 - 1) : 4;
	for (int offs = 0; offs < 0x400; offs += 4) {
		const uint8_t *s = s_snap->spr + offs;
		int code = s[3] << 8 | s[2];
		int flipx = code & 0x2, flipy = code & 0x4;
		int y = s[0];
		int x = s[1] << 1 | (code & 1);
		const int high_code = ((code >> 4) & 0x7f0) + ((code & 0x8000) >> shift);
		int low_code, n;
		switch (code & 0x88) {
		case 0x88: n = 4; low_code = 0; break;
		case 0x08: n = 2; low_code = (code & 0x20) >> 2 | (code & 0x10) >> 3; break;
		default: n = 1; low_code = (code >> 4) & 0xf; break;
		}
		if (ctrl & 1) {   // flipscreen
			x = 512 - x - n * 8;
			y = 256 - y - n * 8;
			flipx = !flipx;
			flipy = !flipy;
		}
		const int xstart = flipx ? n - 1 : 0, xend = flipx ? -1 : n, xinc = flipx ? -1 : 1;
		const int ystart = flipy ? n - 1 : 0, yend = flipy ? -1 : n, yinc = flipy ? -1 : 1;
		code = low_code + high_code;
		for (int dy = ystart; dy != yend; dy += yinc) {
			for (int dx = xstart; dx != xend; dx += xinc, code++) {
				put8((uint32_t)code, flipx, flipy, dx * 8 + x, dy * 8 + y, bm, pitch);
				put8((uint32_t)code, flipx, flipy, dx * 8 + x, dy * 8 + y - 256, bm, pitch);   // (wraparound y)
			}
			if (n == 2)
				code += 2;
		}
	}
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.ram + 0x1000, sizeof(s_snap->spr));
	memcpy(s_snap->bgram, b.ram + 0x1400, sizeof(s_snap->bgram));
	s_snap->bg_ctrl = b.bg_ctrl;
	rbx_video_frame_done();
}

// ---- frame ----
static void sf_frame(void)
{
	static int32_t tmp[2048];
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_END)
			b.vblank = 0;
		if (line == VBL_LINE) {
			capture();
			b.vblank = 1;
			const int coin = (rbx_port_read(s_port_coins) & 3) != 3;   // (a coin asserts the NMI)
			if (coin && !b.coin_line)
				z80_gen_nmi(&s_main);
			b.coin_line = (uint8_t)coin;
		}
		int none = 0;
		b.main_end += (unsigned long)rbx_line_cycles(&b.main_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_main, b.main_end, &none, 0);
		b.snd_end += (unsigned long)rbx_line_cycles(&b.snd_frac, SND_CLOCK, FRAME_MHZ, LINES);
		none = 0;
		z80_run(&s_snd, b.snd_end, &none, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, SND_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		rbx_ym_advance(1, clocks, tmp, 2048);
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	rbx_ym_async_take(1, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void sf_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct sf_state, state_end));
	z80_init(&s_main);
	z80_init(&s_snd);
	z_hook();
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	s_mix_n = 0;
}

static int sf_supported(const char *machine) { return !strcmp(machine, "skyfox:skyfox"); }

static void sf_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

// compute_res_net, RES_NET_VCC_5V | RES_NET_VIN_TTL_OUT, no bias / ground resistor, no amplifier
static int res_net(int inputs)
{
	static const double r[4] = { 1200, 680, 220, 110 };
	double rtotal = 0, v = 0;
	for (int i = 0; i < 4; i++)
		if (!((inputs >> i) & 1)) {
			rtotal += 1.0 / r[i];
			v += TTL_VOL / r[i];
		}
	const int open = rtotal != 0 && v / rtotal > TTL_VOH;
	for (int i = 0; i < 4; i++)
		if (((inputs >> i) & 1) && !open) {
			rtotal += 1.0 / (r[i] + 50);
			v += TTL_VOH / (r[i] + 50);
		}
	rtotal = 1.0 / rtotal;
	v *= rtotal;
	if (v < 0)
		v = 0;
	const int o = (int)(v * 255 / 5.0 + 0.4);
	return o > 255 ? 255 : o;
}

static int sf_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct sf_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_spr = rbx_region("sprites", &s_spr_size);
	s_bgrom = rbx_region("tiles", &s_bgrom_size);
	uint32_t psize = 0;
	const uint8_t *prom = rbx_region("proms", &psize);
	if (!s_rom || !s_zrom || !s_spr || !s_bgrom || !prom || psize < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		sf_exit();
		return -1;
	}
	{	// init_skyfox: cut each 32x32x8 tile in 16 8x8x8 tiles
		uint8_t buf[32 * 32];
		for (uint32_t o = 0; o + 1024 <= s_spr_size; o += 1024) {
			const uint8_t *rom = s_spr + o;
			for (int i = 0; i < 32 * 32; i++)
				buf[i] = rom[(i % 8) + ((i / 8) % 8) * 32 + ((i / 64) % 4) * 8 + (i / 256) * 256];
			memcpy(s_spr + o, buf, sizeof(buf));
		}
	}
	for (int i = 0; i < 256; i++)
		s_pal[i] = (uint32_t)(res_net(prom[i] & 15) << 16 | res_net(prom[0x100 + i] & 15) << 8 | res_net(prom[0x200 + i] & 15));
	s_port_in = rbx_port_find("INPUTS");
	s_port_dsw0 = rbx_port_find("DSW0");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_coins = rbx_port_find("COINS");
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = SND_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 205;   // (0.80)
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1) || rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1)) {
		rbx_fail("%s: out of memory", g->set);
		sf_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		sf_exit();
		return -1;
	}
	sf_reset();
	return 0;
}

static int sf_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "skyfox", &b, (uint32_t)offsetof(struct sf_state, state_end));
	z80 m = s_main, s = s_snd;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "snd", &s, sizeof(s));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load) {
		s_main = m;
		s_snd = s;
		z_hook();
	}
	return rc ? -1 : 0;
}

static int sf_save(void *ctx) { return sf_state(ctx, 0); }
static int sf_load(void *ctx) { return sf_state(ctx, 1); }

const rbx_driver rbx_drv_skyfox = { "Jaleco Sky Fox", sf_init, sf_exit, sf_reset, sf_frame, sf_save, sf_load,
                                    sf_supported, sf_render, NULL };
