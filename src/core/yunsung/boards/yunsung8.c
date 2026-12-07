/*  Yun Sung 8 bit hardware: Cannon Ball, Magix / Rock, Rock Tris. Ported from MAME 0.289
    src/mame/yunsung/yunsung8.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    A Z80B at 8 MHz (IRQ asserted at vblank, cleared by port 7), ROM banked 0x4000 at 8000; a Z80A at 4 MHz (IRQ from
    the sound latch) with a YM3812 at 4 MHz and an MSM5205 at 400 kHz (4 bits, 1/96) fed through an LS157 from a
    byte latch, the nibble switching and an NMI at every other VCK (adpcm_int). Two 64x32 tilemaps of 8x8 tiles:
    8bpp background (8 colours of 256) and a 4bpp text layer (64 colours of 16, pen 0 clear), both switchable off
    (bits 4 / 5 of the bank register). Palette, colour and tile RAMs are in two banks chosen by port 0 (MAME views):
    as MAME, a bank's reads come from one copy and its writes go to the other (paletteram_w<Which> writes
    paletteram[Which ^ 1]), bank 0's writes being the text layer and pens 000-3ff, bank 1's the background and pens
    400-7ff. 2048 colours xBBBBBGGGGGRRRRR. Screen 8 MHz, 512 x 262, visible 384 x 240 from (64, 8).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/msm5205.h"
#include "../../sound/rbx_ym.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_HZ 8000000
#define SND_HZ 4000000
#define YM_HZ 4000000
#define MSM_HZ 400000
#define HTOTAL 512
#define VTOTAL 262
#define VIS_X 64
#define VIS_Y 8
#define VIS_W 384
#define VIS_H 240
#define FPS_MHZ 59637   // 8 MHz / (512 * 262)

static uint8_t *s_rom, *s_srom, *s_bgfx, *s_text;
static uint32_t s_rom_size, s_srom_size, s_bg_q, s_tx_h, s_bg_n, s_tx_n;
static z80 s_main, s_snd;
static msm5205_t s_msm;
static int s_port[5];   // SYSTEM P1 P2 DSW1 DSW2
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct y8_state {
	uint8_t pal[2][0x800], color[2][0x800], tile[2][0x1000];
	uint8_t ram[0x2000], sram[0x800];
	uint8_t bank, sbank, vbank, layers, flip;
	uint8_t latch, latch_pending, adpcm_byte, toggle;
	int irq;
	uint64_t frac_m, frac_s, frac_y;
	int64_t clk_m, clk_s;
	uint32_t msm_acc;
	uint8_t state_end;
} t;

static struct { uint8_t pal[2][0x800], color[2][0x800], tile[2][0x1000], layers, flip; } *s_snap;

// ---- main CPU ----
static void bankswitch_w(uint8_t v)
{
	t.layers = v & 0x30;
	t.bank = v & 7;
}

static uint8_t main_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0xff;
	if (a < 0xc000) return s_rom[((uint32_t)t.bank * 0x4000 + (a & 0x3fff)) % s_rom_size];
	if (a < 0xc800) return t.pal[(t.vbank >> 1) & 1][a & 0x7ff];
	if (a < 0xd000) return t.color[t.vbank & 1][a & 0x7ff];
	if (a < 0xe000) return t.tile[t.vbank & 1][a & 0xfff];
	return t.ram[a & 0x1fff];
}

static void main_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) {
		if (a == 0x0001) bankswitch_w(v);
		return;
	}
	if (a < 0xc000) return;
	if (a < 0xc800) { t.pal[((t.vbank >> 1) & 1) ^ 1][a & 0x7ff] = v; return; }
	if (a < 0xd000) { t.color[(t.vbank & 1) ^ 1][a & 0x7ff] = v; return; }
	if (a < 0xe000) { t.tile[(t.vbank & 1) ^ 1][a & 0xfff] = v; return; }
	t.ram[a & 0x1fff] = v;
}

static uint8_t main_in(z80 *z, uint8_t p)
{
	(void)z;
	return p < 5 ? (uint8_t)rbx_port_read(s_port[p]) : 0xff;
}

static void main_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0: t.vbank = v & 3; break;   // (videobank_w: bit 1 the palette, bit 0 the tiles)
	case 1: bankswitch_w(v); break;
	case 2: t.latch = v; t.latch_pending = 1; break;
	case 6: t.flip = v & 1; break;
	case 7: t.irq = 0; break;
	default: break;
	}
}

// ---- sound CPU ----
static void msm_data(void) { msm5205_data_w(&s_msm, (uint8_t)(t.toggle ? t.adpcm_byte >> 4 : t.adpcm_byte & 0x0f)); }

// (adpcm_int: every VCK the LS157 switches nibble, its select also being the NMI line)
static void adpcm_int(void)
{
	t.toggle ^= 1;
	msm_data();
	if (t.toggle)
		z80_gen_nmi(&s_snd);
}

static uint8_t snd_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_srom_size ? s_srom[a] : 0xff;
	if (a < 0xc000) return s_srom[((uint32_t)t.sbank * 0x4000 + (a & 0x3fff)) % s_srom_size];
	if (a >= 0xf000 && a < 0xf800) return t.sram[a & 0x7ff];
	if (a == 0xf800) {
		t.latch_pending = 0;
		return t.latch;
	}
	return 0xff;
}

static void snd_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf000 && a < 0xf800) { t.sram[a & 0x7ff] = v; return; }
	switch (a) {
	case 0xe000:   // (sound_bankswitch_w)
		msm5205_reset_w(&s_msm, v & 0x20);
		t.sbank = v & 7;
		break;
	case 0xe400: t.adpcm_byte = v; msm_data(); break;   // (ls157 ba_w)
	case 0xec00: case 0xec01: rbx_ym_write(0, a & 1, v); break;
	default: break;
	}
}

static uint8_t snd_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void snd_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
static void y8_render(void)
{
	for (int i = 0; i < 0x800; i++) {   // (pens 000-3ff from paletteram[1], 400-7ff from paletteram[0])
		const uint8_t *p = s_snap->pal[i < 0x400 ? 1 : 0] + (i & 0x3ff) * 2;
		const unsigned c = p[0] | p[1] << 8, r = c & 31, g = (c >> 5) & 31, b = (c >> 10) & 31;
		rbx_video.palette[i] = (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, fl = s_snap->flip, lc = (~s_snap->layers) >> 4;
	const uint8_t *bt = s_snap->tile[0], *bc = s_snap->color[0], *ft = s_snap->tile[1], *fc = s_snap->color[1];
	for (int y = 0; y < VIS_H; y++) {
		const int ly = fl ? 255 - (y + VIS_Y) : y + VIS_Y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = fl ? 511 - (x + VIS_X) : x + VIS_X;
			const int i = (ly >> 3) * 64 + (lx >> 3), px = lx & 7, py = ly & 7;
			uint16_t pen = 0;
			if (lc & 1) {   // background: 8bpp, column x from quarter x & 3, byte x >> 2
				const uint32_t code = (uint32_t)(bt[i * 2] | bt[i * 2 + 1] << 8) % s_bg_n;
				pen = (uint16_t)((bc[i] & 7) * 256 + s_bgfx[(px & 3) * s_bg_q + code * 16 + py * 2 + (px >> 2)]);
			}
			if (lc & 2) {   // text: 4bpp, columns 0-1 from the second half, 2-3 from the first, low nibble first
				const uint32_t code = (uint32_t)(ft[i * 2] | ft[i * 2 + 1] << 8) % s_tx_n;
				const uint8_t b = s_text[((px >> 1) & 1 ? 0 : s_tx_h) + code * 16 + py * 2 + (px >> 2)];
				const int p = (b >> ((px & 1) * 4)) & 15;
				if (p)
					pen = (uint16_t)((fc[i] & 0x3f) * 16 + p);
			}
			d[x] = pen;
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->pal, t.pal, sizeof(t.pal));
	memcpy(s_snap->color, t.color, sizeof(t.color));
	memcpy(s_snap->tile, t.tile, sizeof(t.tile));
	s_snap->layers = t.layers;
	s_snap->flip = t.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void y8_frame(void)
{
	static int32_t tmp[64];
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t yr = rbx_ym_rate(0);
	for (int line = 0; line < VTOTAL; line++) {
		if (line == VIS_Y + VIS_H) {   // irq0_line_assert at vblank
			vblank_capture();
			t.irq = 1;
		}
		t.clk_m += rbx_line_cycles(&t.frac_m, MAIN_HZ, FPS_MHZ, VTOTAL);
		z80_run(&s_main, (unsigned long)t.clk_m, &t.irq, 0);
		t.clk_s += rbx_line_cycles(&t.frac_s, SND_HZ, FPS_MHZ, VTOTAL);
		int sirq = t.latch_pending;
		z80_run(&s_snd, (unsigned long)t.clk_s, &sirq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t.frac_y, YM_HZ, FPS_MHZ, VTOTAL);
		int n;
		int32_t *out;
		if (s_mix_n + 64 <= s_mix_cap) {
			out = s_mix + s_mix_n;
			n = rbx_ym_advance(0, clocks, out, s_mix_cap - s_mix_n);
			s_mix_n += n;
		} else {
			out = tmp;
			n = rbx_ym_advance(0, clocks, tmp, 64);
		}
		for (int i = 0; i < n; i++) {   // the MSM5205 at the YM's rate (0.80)
			t.msm_acc += MSM_HZ;
			const uint32_t k = t.msm_acc / yr;
			t.msm_acc -= k * yr;
			msm5205_advance(&s_msm, k);
			out[i] += msm5205_output(&s_msm) * 8 / 5;
		}
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_bind(void)
{
	s_main.read_byte = main_rd; s_main.write_byte = main_wr; s_main.port_in = main_in; s_main.port_out = main_out;
	s_main.userdata = NULL; s_main.read_map = NULL; s_main.op_rom = NULL;
	s_snd.read_byte = snd_rd; s_snd.write_byte = snd_wr; s_snd.port_in = snd_in; s_snd.port_out = snd_out;
	s_snd.userdata = NULL; s_snd.read_map = NULL; s_snd.op_rom = NULL;
}

static void y8_reset(void)
{
	rbx_video_wait_idle();
	memset(&t, 0, sizeof(t));
	z80_init(&s_main);
	z80_init(&s_snd);
	s_main.int_data = 0xff;
	s_snd.int_data = 0xff;
	cpu_bind();
	rbx_ym_reset(0);
	msm5205_reset(&s_msm);
	msm_data();
	s_mix_n = 0;
}

static int y8_supported(const char *m) { return !strcmp(m, "yunsung8"); }

static void y8_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
}

static int y8_init(const rbx_game *g)
{
	uint32_t bs = 0, ts = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	s_bgfx = rbx_region("bgfx", &bs);
	s_text = rbx_region("text", &ts);
	if (!s_rom || !s_srom || !s_bgfx || !s_text || bs < 64 || ts < 32) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bg_q = bs / 4;
	s_bg_n = s_bg_q / 16;
	s_tx_h = ts / 2;
	s_tx_n = s_tx_h / 16;
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3812;
	yc.clock = YM_HZ;
	yc.gain[0] = 256;
	if (!s_snap || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		y8_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 0x800)) {
		rbx_fail("%s: out of memory", g->set);
		y8_exit();
		return -1;
	}
	msm5205_init(&s_msm, MSM_HZ, MSM5205_S96_4B, adpcm_int);
	static const char *const tags[5] = { "SYSTEM", "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	y8_reset();
	return 0;
}

static int y8_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "y8", &t, (uint32_t)offsetof(struct y8_state, state_end));
	z80 m = s_main, s = s_snd;
	rc |= rbx_state_io(ctx, "y8_main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "y8_snd", &s, sizeof(s));
	rc |= rbx_state_io(ctx, "y8_msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	if (!rc && load) {
		s_main = m;
		s_snd = s;
		cpu_bind();
	}
	rc |= rbx_ym_state(0, ctx, load);
	return rc ? -1 : 0;
}
static int y8_save(void *ctx) { return y8_state(ctx, 0); }
static int y8_load(void *ctx) { return y8_state(ctx, 1); }

const rbx_driver rbx_drv_yunsung8 = { "Yun Sung 8-bit", y8_init, y8_exit, y8_reset, y8_frame, y8_save, y8_load,
                                      y8_supported, y8_render, NULL };
