/*  Atari Cloak & Dagger. Ported from MAME src/mame/atari/cloak.cpp (BSD-3-Clause, copyright-holders: Dan Boris,
    Mirko Buffoni) and MAME's compute_resistor_weights (src/emu/video/resnet.cpp, BSD-3-Clause, Couriersud).
    Two 6502s (1 MHz, IRQ 4 times a frame; 1.25 MHz, twice) sharing 2 KB; a 32 x 32 tilemap of 8x8x4 tiles, a double
    256 x 256 bitmap drawn by the second CPU's graphic processor (address auto-steps), 8x16x4 sprites; 64 colours from
    RAM (9 bits: the write address's bit 6 is red's high bit); two POKEYs (their ALLPOT the START / DSW ports); 512
    bytes of battery RAM. 256 x 232 of 256 lines at 60 Hz, the vblank the frame's first 2.5 ms. The screen drawn up
    to each bitmap swap (MAME's partial update at clearbmp_w).
    Not done: the POKEYs' op-amp low-pass output, flip screen (cocktail).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/pokey.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_Y0 24
#define VIS_H (256 - VIS_Y0)
#define LINES 256
#define FRAME_MHZ 60000
#define VBLANK_LINES 38            // (2500 us of a 60 Hz frame of 256 lines: 38.4)

static uint8_t *s_rom, *s_srom, *s_chr, *s_sprg;
static uint32_t s_rom_size, s_srom_size, s_chr_size, s_sprg_size;
static uint8_t *s_tiles, *s_sprites;   // a byte a pixel
static int s_port_p1, s_port_p2, s_port_sys, s_port_start, s_port_dsw;
static double s_w[3];

static struct ck_state {
	uint8_t ram[0x400], vram[0x400], shared[0x800], nvram[0x200], spr[0x100];
	uint8_t sram[0x800];           // the second CPU's RAM (0x0000-0x07ff but the graphic processor's 0x08-0x0f)
	uint16_t pal[0x40];
	uint8_t latch[8], bm_sel, bm_x, bm_y;
	int64_t snd_done;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static uint8_t *s_bitmap[2];       // 256 x 256 each (on the heap; saved)
static m6502_t s_cpu[2];
static pokey_t s_pokey[2];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int16_t *s_tmp;
static char s_nv_path[512];
static int s_line, s_next_line;
static uint8_t *s_lbuf;
static struct {
	uint8_t lbuf[VIS_W * LINES];
	uint16_t pal[0x40];
} *s_snap;

// MAME compute_resistor_weights(0, 255, -1.0, 3, { 10k, 4.7k, 2.2k }, w, 0 (pull-down), 1000 (pull-up)): each
// resistor's output alone, scaled so that all on gives 255
static void weights(void)
{
	static const double r[3] = { 10000, 4700, 2200 };
	double sum = 0;
	for (int k = 0; k < 3; k++) {
		double r0 = 1.0 / 1e12, r1 = 1.0 / 1000;   // (no pull-down; the 1k pull-up)
		for (int j = 0; j < 3; j++) {
			if (j == k) r1 += 1.0 / r[j];
			else r0 += 1.0 / r[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		s_w[k] = r0 / (r1 + r0);
		sum += s_w[k];
	}
	for (int k = 0; k < 3; k++)
		s_w[k] = s_w[k] * 255.0 / sum;
}
static int combine(int b0, int b1, int b2) { return (int)(s_w[0] * b0 + s_w[1] * b1 + s_w[2] * b2 + 0.5); }

// ---- sound (the POKEYs at 1.25 MHz, run with the second CPU's clock: the same) ----
static void snd_sync(void)
{
	const int64_t now = s_cpu[1].cycles;
	if (now <= b.snd_done)
		return;
	const uint32_t clocks = (uint32_t)(now - b.snd_done);
	b.snd_done = now;
	int n = 0;
	for (int i = 0; i < 2; i++) {
		const int k = pokey_advance(&s_pokey[i], clocks, s_tmp, s_mix_cap - s_mix_n);
		for (int j = 0; j < k; j++)
			s_mix[s_mix_n + j] += s_tmp[j] / 2;
		n = k;
	}
	s_mix_n += n;
}

// ---- the screen ----
static void draw_lines(int y0, int y1)
{
	const uint8_t *bmp = s_bitmap[!b.bm_sel];
	for (int y = y0; y < y1; y++) {
		uint8_t *d = s_lbuf + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {   // the tilemap (colour 0)
			const uint32_t code = b.vram[(y >> 3) * 32 + (x >> 3)];
			d[x] = s_tiles[code * 64 + (uint32_t)(y & 7) * 8 + (uint32_t)(x & 7)];
		}
		for (int x = 0; x < VIS_W; x++) {   // the bitmap, 6 pixels to the left
			const uint8_t pen = bmp[(y << 8) | x] & 7;
			if (pen)
				d[(x - 6) & 0xff] = (uint8_t)(0x10 | ((x & 0x80) >> 4) | pen);
		}
		for (int offs = 0x100 / 4 - 1; offs >= 0; offs--) {
			const int code = b.spr[offs + 64] & 0x7f, flipx = (b.spr[offs + 64] & 0x80) != 0;
			const int sx = b.spr[offs + 192], sy = 240 - b.spr[offs];
			const int row = y - sy;
			if (row < 0 || row >= 16)
				continue;
			const uint8_t *g = s_sprites + (uint32_t)code * 128 + (uint32_t)row * 8;
			for (int k = 0; k < 8; k++) {
				const int dx = sx + k;
				if (dx >= VIS_W)
					break;
				const uint8_t pen = g[flipx ? 7 - k : k];
				if (pen)
					d[dx] = (uint8_t)(32 + pen);
			}
		}
	}
}
static void partial(int upto)   // (lines up to upto, inclusive)
{
	upto++;
	if (upto > LINES)
		upto = LINES;
	if (upto > s_next_line) {
		draw_lines(s_next_line, upto);
		s_next_line = upto;
	}
}
static void ck_render(void)
{
	for (int i = 0; i < 0x40; i++) {
		const uint16_t p = (uint16_t)~s_snap->pal[i];
		const int r = combine((p >> 6) & 1, (p >> 7) & 1, (p >> 8) & 1);
		const int g = combine((p >> 3) & 1, (p >> 4) & 1, (p >> 5) & 1);
		const int bl = combine(p & 1, (p >> 1) & 1, (p >> 2) & 1);
		rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * rbx_video.pitch;
		const uint8_t *s = s_snap->lbuf + (y + VIS_Y0) * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

// ---- the CPUs ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t allpot0(void *ctx) { (void)ctx; return portv(s_port_start); }
static uint8_t allpot1(void *ctx) { (void)ctx; return portv(s_port_dsw); }
static uint8_t m_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if ((a & 0xf800) == 0x1000 || (a & 0xf800) == 0x1800) {
		snd_sync();
		return pokey_read(&s_pokey[(a >> 11) & 1], a & 0x0f);
	}
	switch (a & 0xfe00) {
	case 0x2000: return portv(s_port_p1);
	case 0x2200: return portv(s_port_p2);
	case 0x2400:   // SYSTEM: bit 0 the vblank (active low)
		if (s_port_sys >= 0)
			rbx_port_custom(s_port_sys, 0x01, s_line < VBLANK_LINES ? 1 : 0);
		return portv(s_port_sys);
	}
	return 0xff;
}
static void m_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x400) { b.ram[a] = v; return; }
	if (a < 0x800) { b.vram[a - 0x400] = v; return; }
	if (a < 0x1000) { b.shared[a - 0x800] = v; return; }
	if ((a & 0xf800) == 0x1000 || (a & 0xf800) == 0x1800) {
		snd_sync();
		pokey_write(&s_pokey[(a >> 11) & 1], a & 0x0f, v);
		return;
	}
	if (a >= 0x2800 && a < 0x2a00) { b.nvram[a - 0x2800] = v; return; }
	if (a >= 0x3000 && a < 0x3100) { b.spr[a - 0x3000] = v; return; }
	if (a >= 0x3200 && a < 0x3280) { b.pal[a & 0x3f] = (uint16_t)(((a & 0x40) << 2) | v); return; }
	if (a >= 0x3800 && a < 0x3808) { b.latch[a & 7] = v >> 7; return; }
	if (a == 0x3c00) m6502_set_irq(&s_cpu[0], 0);
}
static void adjust_xy(int offset)
{
	switch (offset) {
	case 0: b.bm_x--; b.bm_y++; break;
	case 1: b.bm_y--; break;
	case 2: b.bm_x--; break;
	case 4: b.bm_x++; b.bm_y++; break;
	case 5: b.bm_y++; break;
	case 6: b.bm_x++; break;
	}
}
static uint8_t s_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x08 && a < 0x10) {   // graph_processor_r
		const uint8_t r = s_bitmap[!b.bm_sel][(b.bm_y << 8) | b.bm_x];
		adjust_xy(a & 7);
		return r;
	}
	return 0xff;
}
static void s_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x08 && a < 0x10) {   // graph_processor_w
		switch (a & 7) {
		case 3: b.bm_x = v; break;
		case 7: b.bm_y = v; break;
		default:
			s_bitmap[b.bm_sel][(b.bm_y << 8) | b.bm_x] = v & 0x0f;
			adjust_xy(a & 7);
			break;
		}
		return;
	}
	if (a < 0x800) { b.sram[a] = v; return; }
	if (a < 0x1000) { b.shared[a - 0x800] = v; return; }
	if (a == 0x1000) { m6502_set_irq(&s_cpu[1], 0); return; }
	if (a == 0x1200) {   // clearbmp_w (the screen drawn up to now first)
		partial(s_line);
		b.bm_sel = v & 1;
		if (v & 2)
			memset(s_bitmap[b.bm_sel], 0, 256 * 256);
	}
}

// ---- the frame ----
static void ck_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if ((line & 63) == 0)   // (irq0_line_hold at 240 Hz / 120 Hz)
			m6502_set_irq(&s_cpu[0], 1);
		if ((line & 127) == 0)
			m6502_set_irq(&s_cpu[1], 1);
		const uint64_t f = (uint64_t)b.frame * LINES + (uint64_t)line + 1;
		m6502_run_until(&s_cpu[0], (int64_t)(f * 1000000 * 1000 / FRAME_MHZ / LINES));
		m6502_run_until(&s_cpu[1], (int64_t)(f * 1250000 * 1000 / FRAME_MHZ / LINES));
	}
	partial(LINES - 1);   // (the screen updated at the vblank's start: the frame's end)
	rbx_video_wait_idle();
	memcpy(s_snap->lbuf, s_lbuf, sizeof(s_snap->lbuf));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	rbx_video_frame_done();
	s_next_line = 0;
	snd_sync();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void ck_reset(void)
{
	uint8_t nv[0x200];
	memcpy(nv, b.nvram, sizeof(nv));
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memcpy(b.nvram, nv, sizeof(nv));
	memset(s_bitmap[0], 0, 256 * 256);
	memset(s_bitmap[1], 0, 256 * 256);
	for (int c = 0; c < 2; c++) {
		m6502_t *cp = &s_cpu[c];
		m6502_init(cp, M6502_NMOS);
		cp->irq_hold = 1;
		cp->read = c ? s_read : m_read;
		cp->write = c ? s_write : m_write;
		for (int p = 0x08; p < 0x10; p++)
			cp->rpage[p] = b.shared + (p - 0x08) * 256;
	}
	for (int p = 0; p < 4; p++)
		s_cpu[0].rpage[p] = s_cpu[0].wpage[p] = b.ram + p * 256;
	for (int p = 4; p < 8; p++)
		s_cpu[0].rpage[p] = b.vram + (p - 4) * 256;
	s_cpu[0].rpage[0x28] = b.nvram;
	s_cpu[0].rpage[0x29] = b.nvram + 256;
	s_cpu[0].rpage[0x30] = b.spr;
	for (int p = 0x40; p < 0x100; p++)
		s_cpu[0].rpage[p] = s_rom + p * 256;
	for (int p = 1; p < 8; p++)   // (page 0: the graphic processor at 0x08-0x0f, through the handlers)
		s_cpu[1].rpage[p] = s_cpu[1].wpage[p] = b.sram + p * 256;
	for (int p = 0x20; p < 0x100; p++)
		s_cpu[1].rpage[p] = s_srom + p * 256;
	m6502_reset(&s_cpu[0]);
	m6502_reset(&s_cpu[1]);
	for (int i = 0; i < 2; i++)
		pokey_reset(&s_pokey[i]);
	s_next_line = 0;
	s_mix_n = 0;
}
// the second CPU's page 0 (0x0000-0x0007 and 0x0010-0x00ff RAM around the graphic processor)
static uint8_t s_read0(void *ctx, uint16_t a) { return (a < 0x100 && (a < 0x08 || a >= 0x10)) ? b.sram[a] : s_read(ctx, a); }

static void ck_exit(void)
{
	if (s_nv_path[0] && s_bp) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(b.nvram, 1, sizeof(b.nvram), f);
			fclose(f);
		}
	}
	s_nv_path[0] = 0;
	free(s_tiles);
	s_tiles = NULL;
	free(s_sprites);
	s_sprites = NULL;
	free(s_bitmap[0]);
	free(s_bitmap[1]);
	s_bitmap[0] = s_bitmap[1] = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_lbuf);
	s_lbuf = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

// charlayout / spritelayout: planes { 0, 1, 2, 3 } (a nibble), x { 0x8000, 0x8004, 0, 4, 0x8008, 0x800c, 8, 12 },
// rows of 16 bits
static void decode(const uint8_t *g, uint32_t size, uint8_t *o, uint32_t n, int h)
{
	static const uint32_t xo[8] = { 0x8000, 0x8004, 0, 4, 0x8008, 0x800c, 8, 12 };
	for (uint32_t t = 0; t < n; t++)
		for (int y = 0; y < h; y++)
			for (int x = 0; x < 8; x++) {
				const uint32_t bit = t * (uint32_t)h * 16 + (uint32_t)y * 16 + xo[x];
				const uint32_t at = bit >> 3;
				const uint8_t v = at < size ? g[at] : 0;
				o[(t * (uint32_t)h + (uint32_t)y) * 8 + (uint32_t)x] = (uint8_t)((bit & 4) ? (v & 15) : (v >> 4));
			}
}

static int ck_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct ck_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("slave", &s_srom_size);
	s_chr = rbx_region("chars", &s_chr_size);
	s_sprg = rbx_region("sprites", &s_sprg_size);
	if (!s_rom || s_rom_size < 0x10000 || !s_srom || s_srom_size < 0x10000 || !s_chr || !s_sprg) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_tiles = (uint8_t *)malloc(256 * 64);
	s_sprites = (uint8_t *)malloc(128 * 128);
	s_bitmap[0] = (uint8_t *)calloc(256 * 256, 1);
	s_bitmap[1] = (uint8_t *)calloc(256 * 256, 1);
	s_lbuf = (uint8_t *)calloc(VIS_W * LINES, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_tiles || !s_sprites || !s_bitmap[0] || !s_bitmap[1] || !s_lbuf || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		ck_exit();
		return -1;
	}
	decode(s_chr, s_chr_size, s_tiles, 256, 8);
	decode(s_sprg, s_sprg_size, s_sprites, 128, 16);
	weights();
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_start = rbx_port_find("START");
	s_port_dsw = rbx_port_find("DSW");
	for (int i = 0; i < 2; i++)
		pokey_init(&s_pokey[i], 1250000);
	s_pokey[0].allpot_r = allpot0;
	s_pokey[1].allpot_r = allpot1;
	const uint32_t rate = pokey_rate(&s_pokey[0]);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int16_t *)calloc((size_t)s_mix_cap, sizeof(int16_t));
	if (!s_mix || !s_tmp || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 0x40)) {
		rbx_fail("%s: out of memory", g->set);
		ck_exit();
		return -1;
	}
	memset(b.nvram, 0, sizeof(b.nvram));   // (DEFAULT_ALL_0)
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(b.nvram, 1, sizeof(b.nvram), f) != sizeof(b.nvram))
					memset(b.nvram, 0, sizeof(b.nvram));
				fclose(f);
			}
		}
	}
	ck_reset();
	s_cpu[1].read = s_read0;
	return 0;
}

static int ck_state(void *ctx, int load)
{
	m6502_t c0 = s_cpu[0], c1 = s_cpu[1];
	const uint32_t cs = (uint32_t)offsetof(m6502_t, cycles) + sizeof(c0.cycles);
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502a", &c0, cs);
	rc |= rbx_state_io(ctx, "m6502b", &c1, cs);
	rc |= rbx_state_io(ctx, "cloak", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "bitmap0", s_bitmap[0], 256 * 256);
	rc |= rbx_state_io(ctx, "bitmap1", s_bitmap[1], 256 * 256);
	rc |= pokey_state(&s_pokey[0], ctx, load, "pokey1");
	rc |= pokey_state(&s_pokey[1], ctx, load, "pokey2");
	if (!rc && load) {
		memcpy(&s_cpu[0], &c0, cs);
		memcpy(&s_cpu[1], &c1, cs);
		s_next_line = 0;
	}
	return rc ? -1 : 0;
}

static int ck_save(void *ctx) { return ck_state(ctx, 0); }
static int ck_load(void *ctx) { return ck_state(ctx, 1); }
static int ck_supported(const char *machine) { return !strcmp(machine, "cloak"); }

const rbx_driver rbx_drv_cloak = { "Atari Cloak & Dagger", ck_init, ck_exit, ck_reset, ck_frame, ck_save, ck_load,
                                   ck_supported, ck_render, NULL };
