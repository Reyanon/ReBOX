/*  Jaleco D-Day (DD-8416 / DD-8417). Ported from MAME 0.289 src/mame/jaleco/dday.cpp (BSD-3-Clause,
    copyright-holders: Pierpaolo Prazzoli, Tomasz Slanina, Angelo Salese) and src/devices/machine/i8257.cpp
    (BSD-3-Clause, copyright-holders: Curt Coder, Carl).
    A Z80 at 3 MHz (NMI at vblank when enabled) with an i8257 DMA controller (channel 0 memory to a latch, channel 1 the
    latch to memory: a copy, the CPU held meanwhile), a scrolling 32x32 background of 8x8x2 tiles (in two categories,
    one under the sprites), 16x16x2 sprites and an 8x8x2 foreground (opaque at the side edges), 512 PROM colours,
    a terrain ROM banked at a000. Sound: a Z80 at 3 MHz (NMI at vblank when enabled, IRQ from the main CPU) with two
    AY-3-8910 (the latch on port A). 256 x 224 (ROT90) at 60 Hz.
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

#define CPU_CLOCK 3000000
#define AY_CLOCK 1500000
#define LINES 256
#define VBL_LINE 240
#define VIS_Y 16
#define VIS_W 256
#define VIS_H 224
#define FRAME_MHZ 60000u
#define DMA_MAX 0x8000   // (bytes in one go: a transfer without a stop at its count ends there)

static uint8_t *s_rom, *s_zrom, *s_terrain, *s_prom;
static uint32_t s_rom_size, s_zrom_size, s_terrain_size;
static rbx_gfx s_gspr, s_gfg, s_gbg;
static int s_port_p1, s_port_p2, s_port_sys, s_port_dsw1, s_port_dsw2;
static z80 s_main, s_snd;
static ay8910_t s_ay1, s_ay2;
static int32_t s_mix[2048], s_mix2[2048];
static int s_mix_n, s_mix2_n;
static uint32_t s_pal[0x200];

static const uint8_t prot_data[0x10] = {
	0x02, 0x02, 0x02, 0x02,
	0x02, 0x00, 0x02, 0x00,
	0x02, 0x02, 0x02, 0x00,
	0x03, 0x01, 0x00, 0x03
};

struct dma_ch { uint16_t address, count; uint8_t mode; };

static struct dd_state {
	uint8_t ram[0x2000];   // 8000-9fff: RAM, sprites at 9000, the foreground at 9400, the background at 9800
	uint8_t zram[0x400];
	struct dma_ch ch[4];
	uint8_t dma_msb, dma_mode, dma_status, dma_request, dma_last, dma_latch, dma_temp, pad;
	uint8_t char_bank, bgadr, flip, prot_addr, latch;
	uint8_t main_nmi_en, snd_nmi_en, main_nmi, snd_nmi, snd_irq_clock, snd_irq, main_irq;
	uint64_t main_frac, snd_frac, ay_frac;
	unsigned long main_end, snd_end;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t vram[0x1000];   // 9000-9fff
	uint8_t char_bank, flip;
} *s_snap;

static uint8_t m_rd(void *u, uint16_t a);
static void m_wr(void *u, uint16_t a, uint8_t v);

// ---- the i8257 (set_reverse_rw_mode; dreq 0 and 1 together) ----
static int dma_next(void)
{
	int pri[4] = { 0, 1, 2, 3 };
	if (b.dma_mode & 0x10) {   // rotating priority
		int last = b.dma_last;
		for (int c = 3; c >= 0; c--) {
			pri[c] = last;
			if (--last < 0)
				last = 3;
		}
	}
	for (int i = 0; i < 4; i++)
		if (((b.dma_request & b.dma_mode) >> pri[i]) & 1) {
			b.dma_last = (uint8_t)pri[i];
			return pri[i];
		}
	return -1;
}

static void dma_run(void)
{
	int n = 0, c;
	while (n < DMA_MAX && (c = dma_next()) >= 0) {
		struct dma_ch *ch = &b.ch[c];
		const int tc = ch->count == 0;
		if (ch->mode == 1)          // write: the I/O device to memory
			m_wr(NULL, ch->address, c == 1 ? b.dma_latch : 0);
		else if (ch->mode == 2) {   // read: memory to the I/O device
			b.dma_temp = m_rd(NULL, ch->address);
			if (c == 0)
				b.dma_latch = b.dma_temp;
		}
		if (tc) {
			b.dma_status |= (uint8_t)(1 << c);
			if (b.dma_mode & 0x40)   // TC stop
				b.dma_mode &= (uint8_t)~(1 << c);
		}
		ch->count = (uint16_t)((ch->count - 1) & 0x3fff);
		ch->address++;
		n++;
	}
	if (n)
		s_main.cyc += (unsigned long)(n * 4 + 2);   // (the CPU held: S1..S4 a byte)
}

static uint8_t dma_r(int o)
{
	uint8_t d = 0;
	if (!(o & 8)) {
		const struct dma_ch *ch = &b.ch[(o >> 1) & 3];
		if (!(o & 1))
			d = b.dma_msb ? (uint8_t)(ch->address >> 8) : (uint8_t)ch->address;
		else if (b.dma_msb)
			d = (uint8_t)((ch->count >> 8) | (ch->mode ? (ch->mode == 1 ? 0x80 : 0x40) : 0));
		else
			d = (uint8_t)ch->count;
		b.dma_msb ^= 1;
	} else if (o == 8) {
		d = b.dma_status;
		b.dma_status &= 0xf0;
	}
	return d;
}

static void dma_w(int o, uint8_t v)
{
	if (!(o & 8)) {
		struct dma_ch *ch = &b.ch[(o >> 1) & 3];
		if (!(o & 1))
			ch->address = b.dma_msb ? (uint16_t)(v << 8 | (ch->address & 0xff)) : (uint16_t)((ch->address & 0xff00) | v);
		else if (b.dma_msb) {
			ch->count = (uint16_t)(((v & 0x3f) << 8) | (ch->count & 0xff));
			ch->mode = (uint8_t)(v >> 6);
			if (ch->mode)
				ch->mode = ch->mode == 1 ? 2 : 1;
		} else
			ch->count = (uint16_t)((ch->count & 0xff00) | v);
		b.dma_msb ^= 1;
	} else if (o == 8)
		b.dma_mode = v;
	if (b.dma_mode & b.dma_request & 0x0f)
		dma_run();
}

// ---- the main CPU ----
static uint8_t m_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xa000)
		return b.ram[a - 0x8000];
	if (a < 0xe000) {
		const uint32_t o = (uint32_t)b.bgadr * 0x4000 + (a - 0xa000);
		return o < s_terrain_size ? s_terrain[o] : 0;
	}
	if (a <= 0xe008)
		return dma_r(a - 0xe000);
	switch (a) {
	case 0xf000: return (uint8_t)rbx_port_read(s_port_p1);
	case 0xf080: return (uint8_t)rbx_port_read(s_port_p2);
	case 0xf100: return (uint8_t)((rbx_port_read(s_port_sys) & 0x9f) | prot_data[b.prot_addr & 15] << 5);
	case 0xf180: return (uint8_t)rbx_port_read(s_port_dsw1);
	case 0xf200: return (uint8_t)rbx_port_read(s_port_dsw2);
	default: return 0;
	}
}
static void m_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0xa000) {
		b.ram[a - 0x8000] = v;
		return;
	}
	if (a >= 0xe000 && a <= 0xe008) {
		dma_w(a - 0xe000, v);
		return;
	}
	switch (a) {
	case 0xf000: b.latch = v; break;
	case 0xf080: b.char_bank = v & 1; break;
	case 0xf081: b.flip = v & 1; break;
	case 0xf083:   // dreq 0 and 1
		b.dma_request = (uint8_t)((b.dma_request & ~3) | ((v & 1) ? 3 : 0));
		if (b.dma_mode & b.dma_request & 0x0f)
			dma_run();
		break;
	case 0xf084: b.bgadr = (uint8_t)((b.bgadr & 0xfe) | (v & 1)); break;
	case 0xf085: b.bgadr = (uint8_t)((b.bgadr & 0xfd) | ((v & 1) << 1)); break;
	case 0xf086:
		b.bgadr = (uint8_t)((b.bgadr & 0xfb) | ((v & 1) << 2));
		if (b.bgadr > 2)
			b.bgadr = 0;
		break;
	case 0xf100:   // (a 7474 to the sound CPU's IRQ: the falling edge)
		if (!(v & 1) && b.snd_irq_clock)
			b.snd_irq = 1;
		b.snd_irq_clock = v & 1;
		break;
	case 0xf101:
		b.main_nmi_en = v & 1;
		if (!b.main_nmi_en)
			b.main_nmi = 0;
		break;
	case 0xf102: case 0xf103: case 0xf104: case 0xf105: {
		const int o = a - 0xf102;
		b.prot_addr = (uint8_t)((b.prot_addr & ~(1 << o)) | ((v & 1) << o));
		break;
	}
	}
}
static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound CPU ----
static uint8_t s_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x2000)
		return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x2400)
		return b.zram[a - 0x2000];
	if (a == 0x3000)
		return ay8910_data_r(&s_ay1);
	if (a == 0x5000)
		return ay8910_data_r(&s_ay2);
	return 0;
}
static void s_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x2000 && a < 0x2400)
		b.zram[a - 0x2000] = v;
	else if (a == 0x3000)
		ay8910_data_w(&s_ay1, v);
	else if (a == 0x4000)
		ay8910_address_w(&s_ay1, v);
	else if (a == 0x5000)
		ay8910_data_w(&s_ay2, v);
	else if (a == 0x6000)
		ay8910_address_w(&s_ay2, v);
	else if (a == 0x7000) {
		b.snd_nmi_en = v & 1;
		if (!b.snd_nmi_en)
			b.snd_nmi = 0;
	}
}
static uint8_t ay1_a_r(void *u) { (void)u; return b.latch; }

static void hooks(void)
{
	s_main.read_byte = m_rd;
	s_main.write_byte = m_wr;
	s_main.port_in = no_in;
	s_main.port_out = no_out;
	s_snd.read_byte = s_rd;
	s_snd.write_byte = s_wr;
	s_snd.port_in = no_in;
	s_snd.port_out = no_out;
	s_ay1.port_a_read = ay1_a_r;
}

// ---- video ----
// one 8x8 tile layer pass: cat -1 = the foreground (pen 0 transparent but where opaque), 0 / 1 = the background tiles
// of that category (1 opaque, 0 pen 0 transparent)
static void draw_bg(uint16_t *bm, int pitch, int cat)
{
	const uint8_t *bg = s_snap->vram + 0x800;
	const int scrollx = bg[0];
	for (int y = 0; y < VIS_H; y++) {
		const int ty = y + VIS_Y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int sx = s_snap->flip ? 255 - x : x, sy = s_snap->flip ? 255 - ty : ty;
			const int tx = (sx + scrollx) & 255;
			const int idx = (sy >> 3) * 32 + (tx >> 3);
			const uint8_t attr = bg[idx + 0x400];
			if ((attr >> 7) != cat)
				continue;
			uint32_t code = bg[idx] + ((attr & 0x08) << 5);
			if (code >= s_gbg.count)
				code %= s_gbg.count;
			const uint8_t pix = s_gbg.pix[code * 64 + (sy & 7) * 8 + (tx & 7)];
			if (cat || pix)
				d[x] = (uint16_t)(0x100 + ((attr & 7) | ((attr & 0x40) >> 3)) * 4 + pix);
		}
	}
}

static void draw_fg(uint16_t *bm, int pitch)
{
	const uint8_t *fg = s_snap->vram + 0x400;
	const uint32_t bank = (uint32_t)s_snap->char_bank << 8;
	for (int y = 0; y < VIS_H; y++) {
		const int ty = y + VIS_Y;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int sx = s_snap->flip ? 255 - x : x, sy = s_snap->flip ? 255 - ty : ty;
			const int idx = (sy >> 3) * 32 + (sx >> 3);
			uint32_t code = fg[idx] + bank;
			if (code >= s_gfg.count)
				code %= s_gfg.count;
			const uint8_t pix = s_gfg.pix[code * 64 + (sy & 7) * 8 + (sx & 7)];
			if (pix || x <= 16 || x >= 239) {   // (the opaque edges, visarea min_x..+16 and max_x-16..max_x)
				const uint8_t color = s_prom[0x400 | ((idx >> 2) & 0xe0) | (idx & 0x1f)];
				d[x] = (uint16_t)((color * 4 + pix) & 0x1ff);
			}
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	const uint8_t *spr = s_snap->vram;
	for (int i = 0; i < 0x400; i += 4) {
		const uint8_t flags = spr[i + 2];
		const int y = (uint8_t)(256 - spr[i] - 8);
		uint32_t code = spr[i + 1];
		int x = (uint8_t)(spr[i + 3] - 8);
		int xflip = flags >> 7;
		const int yflip = (int)(code >> 7);
		const uint16_t base = (uint16_t)((flags & 0xf) * 4);
		code = (code & 0x7f) | ((flags & 0x30) << 3);
		if (s_snap->flip) {
			x = (uint8_t)(256 - 16 - x);
			xflip ^= 1;
		}
		if (code >= s_gspr.count)
			code %= s_gspr.count;
		const uint8_t *p = s_gspr.pix + code * 256;
		for (int r = 0; r < 16; r++) {
			const int dy = y + r - VIS_Y;
			if (dy < 0 || dy >= VIS_H)
				continue;
			const uint8_t *row = p + (yflip ? 15 - r : r) * 16;
			uint16_t *d = bm + dy * pitch;
			for (int c = 0; c < 16; c++) {
				const int dx = x + c;
				if (dx >= VIS_W)
					break;
				const uint8_t pix = row[xflip ? 15 - c : c];
				if (pix)
					d[dx] = (uint16_t)(base + pix);
			}
		}
	}
}

static void dd_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = 0x100;
	if (!s_gbg.count || !s_gfg.count || !s_gspr.count)
		return;
	draw_bg(bm, pitch, 1);
	draw_sprites(bm, pitch);
	draw_bg(bm, pitch, 0);
	draw_fg(bm, pitch);
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.ram + 0x1000, sizeof(s_snap->vram));
	s_snap->char_bank = b.char_bank;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void dd_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE)
			capture();
		b.main_end += (unsigned long)rbx_line_cycles(&b.main_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		int none = 0;
		z80_run(&s_main, b.main_end, &none, 0);
		b.snd_end += (unsigned long)rbx_line_cycles(&b.snd_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		int irq = b.snd_irq;
		z80_run(&s_snd, b.snd_end, &irq, 1);
		b.snd_irq = (uint8_t)irq;
		const uint32_t c = (uint32_t)rbx_line_cycles(&b.ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay1, c, s_mix + s_mix_n, 2048 - s_mix_n);
		s_mix2_n += ay8910_render(&s_ay2, c, s_mix2 + s_mix2_n, 2048 - s_mix2_n);
	}
	// (vblank_time 0: MAME's vblank callback comes at the frame's end, not at the visible area's end)
	if (b.main_nmi_en && !b.main_nmi) {   // (ASSERT_LINE: one NMI until the enable drops it)
		b.main_nmi = 1;
		z80_gen_nmi(&s_main);
	}
	if (b.snd_nmi_en && !b.snd_nmi) {
		b.snd_nmi = 1;
		z80_gen_nmi(&s_snd);
	}
	const int n = s_mix_n < s_mix2_n ? s_mix_n : s_mix2_n;
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i] + s_mix2[i]);
	memmove(s_mix, s_mix + n, sizeof(int32_t) * (size_t)(s_mix_n - n));
	memmove(s_mix2, s_mix2 + n, sizeof(int32_t) * (size_t)(s_mix2_n - n));
	s_mix_n -= n;
	s_mix2_n -= n;
	memset(s_mix + s_mix_n, 0, sizeof(int32_t) * (size_t)(2048 - s_mix_n));   // (ay8910_render adds)
	memset(s_mix2 + s_mix2_n, 0, sizeof(int32_t) * (size_t)(2048 - s_mix2_n));
}

static void dd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(struct dd_state, state_end));
	b.dma_last = 3;
	z80_init(&s_main);
	z80_init(&s_snd);
	s_main.int_data = s_snd.int_data = 0xff;
	ay8910_reset(&s_ay1);
	ay8910_reset(&s_ay2);
	hooks();
	memset(s_mix, 0, sizeof(s_mix));
	memset(s_mix2, 0, sizeof(s_mix2));
	s_mix_n = s_mix2_n = 0;
}

static int dd_supported(const char *machine) { return !strcmp(machine, "dday:dday"); }

static void dd_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_gspr);
	rbx_gfx_free(&s_gfg);
	rbx_gfx_free(&s_gbg);
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int dd_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct dd_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_terrain = rbx_region("terrain", &s_terrain_size);
	uint32_t s1 = 0, s2 = 0, s3 = 0, ps = 0;
	uint8_t *gfx1 = rbx_region("gfx1", &s1);
	const uint8_t *gfx2 = rbx_region("gfx2", &s2), *gfx3 = rbx_region("gfx3", &s3);
	s_prom = rbx_region("proms", &ps);
	if (!s_rom || !s_zrom || !s_terrain || !gfx1 || s1 != 0x8000 || !gfx2 || !gfx3 || !s_prom || ps < 0x500) {
		rbx_fail("%s: ROM regions missing", g->set);
		dd_exit();
		return -1;
	}
	for (int i = 0; i < 0x200; i++) {   // dday_palette
		const int val = s_prom[i] | (s_prom[i + 0x200] << 4);
		const int bl = 0x47 * ((val >> 6) & 1) + 0x97 * ((val >> 7) & 1);
		const int gg = 0x21 * ((val >> 3) & 1) + 0x47 * ((val >> 4) & 1) + 0x97 * ((val >> 5) & 1);
		const int r = 0x21 * (val & 1) + 0x47 * ((val >> 1) & 1) + 0x97 * ((val >> 2) & 1);
		s_pal[i] = (uint32_t)(r << 16 | gg << 8 | bl);
	}
	{	// init_dday: the sprite ROMs' address lines
		uint8_t *tmp = (uint8_t *)malloc(s1);
		if (!tmp) {
			dd_exit();
			return -1;
		}
		memcpy(tmp, gfx1, s1);
		for (uint32_t o = 0; o < s1; o++)
			gfx1[(o & 0x4007) | (o >> 10 & 0x8) | (o << 1 & 0x3ff0)] = tmp[o];
		free(tmp);
	}
	{
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t xs[16] = { 64, 65, 66, 67, 68, 69, 70, 71, 0, 1, 2, 3, 4, 5, 6, 7 };
		static const uint32_t ys[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 128, 136, 144, 152, 160, 168, 176, 184 };
		const uint32_t ps1[2] = { 0, s1 / 2 * 8 };
		const uint32_t ps2[2] = { s2 / 2 * 8, 0 }, ps3[2] = { s3 / 2 * 8, 0 };   // gfx_8x8x2_planar
		const rbx_gfx_layout ls = { 16, 16, 2, ps1, xs, ys, 256 };
		const rbx_gfx_layout l2 = { 8, 8, 2, ps2, x8, y8, 64 }, l3 = { 8, 8, 2, ps3, x8, y8, 64 };
		if (rbx_gfx_decode(&s_gspr, &ls, gfx1, s1 / 2) || rbx_gfx_decode(&s_gfg, &l2, gfx2, s2 / 2)
		    || rbx_gfx_decode(&s_gbg, &l3, gfx3, s3 / 2)) {
			rbx_fail("%s: out of memory", g->set);
			dd_exit();
			return -1;
		}
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	ay8910_init(&s_ay1, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 128, 4, 0);   // (0.5)
	ay8910_init(&s_ay2, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 128, 4, 0);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || rbx_audio_setup(ay8910_rate(&s_ay1)) || rbx_video_setup(VIS_W, VIS_H, 0x200)) {
		rbx_fail("%s: out of memory", g->set);
		dd_exit();
		return -1;
	}
	dd_reset();
	return 0;
}

static int dd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "dday", &b, (uint32_t)offsetof(struct dd_state, state_end));
	rc |= rbx_state_io(ctx, "ay1", &s_ay1, ay8910_state_size());
	rc |= rbx_state_io(ctx, "ay2", &s_ay2, ay8910_state_size());
	z80 m = s_main, s = s_snd;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "snd", &s, sizeof(s));
	int32_t n[2] = { s_mix_n, s_mix2_n };
	rc |= rbx_state_io(ctx, "mixn", n, sizeof(n));
	rc |= rbx_state_io(ctx, "mix", s_mix, sizeof(s_mix));
	rc |= rbx_state_io(ctx, "mix2", s_mix2, sizeof(s_mix2));
	if (!rc && load) {
		s_main = m;
		s_snd = s;
		s_mix_n = n[0] >= 0 && n[0] <= 2048 ? n[0] : 0;
		s_mix2_n = n[1] >= 0 && n[1] <= 2048 ? n[1] : 0;
		hooks();
	}
	return rc ? -1 : 0;
}

static int dd_save(void *ctx) { return dd_state(ctx, 0); }
static int dd_load(void *ctx) { return dd_state(ctx, 1); }

const rbx_driver rbx_drv_dday = { "Jaleco D-Day", dd_init, dd_exit, dd_reset, dd_frame, dd_save, dd_load,
                                  dd_supported, dd_render, NULL };
