/*  Sega / Nasco Angel Kids hardware (Angel Kids, Space Position).
    Ported from MAME 0.289 src/mame/sega/angelkds.cpp (BSD-3-Clause, copyright-holders: David Haywood).
    A Z80 at 6 MHz (Space Position: the Sega 317-0005 encrypted Z80), IRQ 0 at VBLANK, 16 ROM banks of 16 KB at 0x8000
    (from an 8255's port C); a sound Z80 at 4 MHz with two YM2203 (the first one's IRQ), four latches each way.
    The screen is split down the middle: each half has its own background tilemap (scroll, bank, enable) and shows the
    sprites enabled for it; one text tilemap over both. Palette RAM xBGR 444. 60 Hz, 256 lines, visible 256 x 240.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../machine/segacrpt.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_HZ 6000000u
#define SND_HZ 4000000u
#define LINES 256
#define VIS_Y0 8
#define VIS_W 256
#define VIS_H 240
#define FRAME_MHZ 60000

static uint8_t *s_rom, *s_bank, *s_snd;
static uint32_t s_rom_size, s_bank_size, s_snd_size;
static uint8_t *s_ops;           // (Space Position: the opcodes, 64 KB; NULL: none)
static rbx_gfx s_tx, s_bg[2], s_spr;
static int s_port[5];
static i8255_t s_ppi[2];
static z80 s_cpu, s_scpu;
static const uint8_t *s_map[256], *s_smap[256];
static int32_t *s_mix;
static int s_mix_cap;
static uint32_t s_mq, s_sq;      // (CPU cycles a tenth of a line, 16.16)

static struct angelkds_state {
	uint8_t ram[0x2000], bgvram[2][0x400], txvram[0x400], spr[0x100], pal[0x200], ram2[0x100];
	uint8_t sram[0x800];
	uint8_t txbank, bgbank[2], bgscroll[2], layer_ctrl, bank;
	uint8_t sound[4], sound2[4];
	int irq, sirq;
	uint64_t tq, stq, ym_frac;
	uint8_t state_end;
} b;

static struct {
	uint8_t bgvram[2][0x400], txvram[0x400], spr[0x100], pal[0x200];
	uint8_t txbank, bgbank[2], bgscroll[2], layer_ctrl;
} *s_snap;

static void set_bank(int bank)
{
	b.bank = (uint8_t)bank;
	const uint32_t base = 0x4000u * (uint32_t)bank;
	for (uint32_t p = 0; p < 0x40; p++)
		s_map[0x80 + p] = base + p * 256 + 256 <= s_bank_size ? s_bank + base + p * 256 : NULL;
	if (s_ops && base + 0x4000 <= s_bank_size)
		memcpy(s_ops + 0x8000, s_bank + base, 0x4000);
}

// ---- the 8255s ----
static uint8_t pin(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff; }
static uint8_t ppi0_pa(void *u) { (void)u; return pin(0); }
static uint8_t ppi0_pb(void *u) { (void)u; return pin(1); }
static uint8_t ppi0_pc(void *u) { (void)u; return 0xff; }
static void ppi0_pc_w(void *u, uint8_t v)   // cpu_bank_w
{
	(void)u;
	if ((v & 0x0f) != b.bank)
		set_bank(v & 0x0f);
}
static uint8_t ppi1_pa(void *u) { (void)u; return pin(2); }
static uint8_t ppi1_pb(void *u) { (void)u; return pin(3); }
static uint8_t ppi1_pc(void *u) { (void)u; return pin(4); }

// ---- the main CPU ----
static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xc000) {
		const uint32_t o = 0x4000u * b.bank + (a - 0x8000u);
		return o < s_bank_size ? s_bank[o] : 0;
	}
	if (a < 0xe000) return b.ram[a - 0xc000];
	if (a < 0xe800) return b.bgvram[(a >> 10) & 1][a & 0x3ff];
	if (a < 0xec00) return b.txvram[a & 0x3ff];
	if (a < 0xed00) return b.spr[a & 0xff];
	if (a < 0xef00) return b.pal[a - 0xed00];
	if (a < 0xf000) return b.ram2[a & 0xff];
	return 0;
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xe000) b.ram[a - 0xc000] = v;
	else if (a < 0xe800) b.bgvram[(a >> 10) & 1][a & 0x3ff] = v;
	else if (a < 0xec00) b.txvram[a & 0x3ff] = v;
	else if (a < 0xed00) b.spr[a & 0xff] = v;
	else if (a < 0xef00) b.pal[a - 0xed00] = v;
	else if (a < 0xf000) b.ram2[a & 0xff] = v;
	else switch (a) {
	case 0xf000: b.bgbank[0] = v; break;
	case 0xf001: b.bgscroll[0] = v; break;
	case 0xf002: b.bgbank[1] = v; break;
	case 0xf003: b.bgscroll[1] = v; break;
	case 0xf004: b.txbank = v; break;
	case 0xf005: b.layer_ctrl = v; break;
	default: break;
	}
}
static uint8_t io_r(z80 *z, uint8_t p)
{
	(void)z;
	if ((p & 0xfc) == 0x40) return i8255_read(&s_ppi[0], p & 3);
	if ((p & 0xfc) == 0x80) return i8255_read(&s_ppi[1], p & 3);
	if ((p & 0xfc) == 0xc0) return b.sound2[p & 3];
	return 0xff;
}
static void io_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if ((p & 0xfc) == 0x40) i8255_write(&s_ppi[0], p & 3, v);
	else if ((p & 0xfc) == 0x80) i8255_write(&s_ppi[1], p & 3, v);
	else if ((p & 0xfc) == 0xc0) b.sound[p & 3] = v;
}

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_snd_size ? s_snd[a] : 0;
	if (a < 0x8800) return b.sram[a - 0x8000];
	return 0;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800) b.sram[a - 0x8000] = v;
}
static uint8_t sio_r(z80 *z, uint8_t p)
{
	(void)z;
	if ((p & 0xfe) == 0x00) return rbx_ym_read(0, p & 1);
	if ((p & 0xfe) == 0x40) return rbx_ym_read(1, p & 1);
	if ((p & 0xfc) == 0x80) return b.sound[p & 3];
	return 0xff;
}
static void sio_w(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if ((p & 0xfe) == 0x00) rbx_ym_write(0, p & 1, v);
	else if ((p & 0xfe) == 0x40) rbx_ym_write(1, p & 1, v);
	else if ((p & 0xfc) == 0x80) b.sound2[p & 3] = v;
}
static void ym_irq(int state) { b.sirq = state; }

// ---- video ----
static void draw_layer(uint16_t *bm, int pitch, const rbx_gfx *g, const uint8_t *vr, uint32_t bank, int scroll,
                       uint32_t base, int trans, int x0, int x1)
{
	for (int y = 0; y < VIS_H; y++) {
		const int ly = y + VIS_Y0;
		const int row = (ly >> 3) * 32, py = (ly & 7) * 8;
		uint16_t *d = bm + y * pitch;
		for (int x = x0; x < x1; x++) {
			const int lx = (x + scroll) & 255;
			const uint32_t code = vr[row + (lx >> 3)] + bank * 0x100;
			const uint8_t p = g->pix[rbx_wrap(code, g->count) * 64 + py + (lx & 7)];
			if (p != trans)
				d[x] = (uint16_t)(base + p);
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch, int enable_n, int x0, int x1)
{
	for (int offs = 0x100 - 4; offs >= 0; offs -= 4) {
		const uint8_t *s = s_snap->spr + offs;
		uint32_t tile = s[0];
		const uint8_t attr = s[1];
		const int ypos = 0xff - s[2], xpos = s[3];
		if (!(attr & 0xc0 & enable_n))
			continue;
		const int flipx = (attr >> 4) & 1, flipy = (attr >> 5) & 1;
		if (attr & 0x08)
			tile += 0x100;
		const uint32_t color = 0x20 + (attr & 3) * 4 * 16u;
		const uint8_t *t = s_spr.pix + rbx_wrap(tile, s_spr.count) * 256;
		for (int k = 0; k < 4; k++) {
			if ((k & 1) && xpos <= 240)
				continue;
			if ((k & 2) && ypos <= 240)
				continue;
			const int sx = xpos - ((k & 1) ? 256 : 0), sy = ypos - ((k & 2) ? 256 : 0) - VIS_Y0;
			for (int yy = 0; yy < 16; yy++) {
				const int y = sy + yy;
				if (y < 0 || y >= VIS_H)
					continue;
				const uint8_t *src = t + (flipy ? 15 - yy : yy) * 16;
				uint16_t *d = bm + y * pitch;
				for (int xx = 0; xx < 16; xx++) {
					const int x = sx + xx;
					const uint8_t p = src[flipx ? 15 - xx : xx];
					if (p != 15 && x >= x0 && x < x1)
						d[x] = (uint16_t)(color + p);
				}
			}
		}
	}
}

static void angelkds_render(void)
{
	for (int i = 0; i < 0x100; i++) {   // (xBGR 444)
		const uint32_t c = s_snap->pal[i] | (uint32_t)s_snap->pal[0x100 + i] << 8;
		rbx_video.palette[i] = (c & 0xf) * 0x11u << 16 | ((c >> 4) & 0xf) * 0x11u << 8 | ((c >> 8) & 0xf) * 0x11u;
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * pitch + x] = 0x3f;
	const uint8_t lc = s_snap->layer_ctrl;
	for (int half = 0; half < 2; half++) {
		const int x0 = half * 128, x1 = x0 + 128;
		if (!(lc & (half ? 0x40 : 0x80)))
			draw_layer(bm, pitch, &s_bg[half], s_snap->bgvram[half], s_snap->bgbank[half], s_snap->bgscroll[half],
			           half * 16, 15, x0, x1);
		draw_sprites(bm, pitch, half ? 0x40 : 0x80, x0, x1);
		if (!(lc & 0x20))
			draw_layer(bm, pitch, &s_tx, s_snap->txvram, s_snap->txbank, 0, 0x30, 0, x0, x1);
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bgvram, b.bgvram, sizeof(b.bgvram));
	memcpy(s_snap->txvram, b.txvram, sizeof(b.txvram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	s_snap->txbank = b.txbank;
	memcpy(s_snap->bgbank, b.bgbank, 2);
	memcpy(s_snap->bgscroll, b.bgscroll, 2);
	s_snap->layer_ctrl = b.layer_ctrl;
	rbx_video_frame_done();
}

// ---- frame ----
static void angelkds_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0;
	int32_t tmp[1024];
	// (MAME's maximum quantum 1/6000 s: the main CPU runs a slice, then the sound CPU to the same time, line by line
	// for the YM2203 timers; a frame is 2560 tenths of a line, VBLANK at line 248)
	int pos = 0;
	while (pos < LINES * 10) {
		int end = (pos / 256 + 1) * 256;
		if (pos < (VIS_Y0 + VIS_H) * 10 && end > (VIS_Y0 + VIS_H) * 10)
			end = (VIS_Y0 + VIS_H) * 10;
		if (pos == (VIS_Y0 + VIS_H) * 10) {
			vblank_capture();
			b.irq = 1;   // (irq0_line_hold)
		}
		b.tq += (uint64_t)s_mq * (uint64_t)(end - pos);
		if ((long)(s_cpu.cyc - (unsigned long)(b.tq >> 16)) < 0)
			z80_run(&s_cpu, (unsigned long)(b.tq >> 16), &b.irq, 1);
		while (pos < end) {
			const int step = end - pos < 10 - pos % 10 ? end - pos : 10 - pos % 10;
			b.stq += (uint64_t)s_sq * (uint64_t)step;
			if ((long)(s_scpu.cyc - (unsigned long)(b.stq >> 16)) < 0)
				z80_run(&s_scpu, (unsigned long)(b.stq >> 16), &b.sirq, 0);
			b.ym_frac += (uint64_t)SND_HZ * 1000 * (uint64_t)step;
			const uint64_t den = (uint64_t)FRAME_MHZ * LINES * 10;
			const uint32_t clocks = (uint32_t)(b.ym_frac / den);
			b.ym_frac -= clocks * den;
			const int k = rbx_ym_advance(0, clocks, s_mix + n, s_mix_cap - n);
			rbx_ym_advance(1, clocks, tmp, 1024);
			n += k;
			pos += step;
		}
	}
	rbx_ym_async_take(0, s_mix, n);
	rbx_ym_async_take(1, s_mix, n);
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static void cpu_setup(z80 *z, int snd)
{
	z->read_byte = snd ? snd_r : cpu_r;
	z->write_byte = snd ? snd_w : cpu_w;
	z->port_in = snd ? sio_r : io_r;
	z->port_out = snd ? sio_w : io_w;
	z->userdata = NULL;
	z->read_map = snd ? s_smap : s_map;
	z->op_rom = snd ? NULL : s_ops;
}

static void angelkds_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_cpu);
	cpu_setup(&s_cpu, 0);
	s_cpu.int_data = 0xff;
	z80_init(&s_scpu);
	cpu_setup(&s_scpu, 1);
	s_scpu.int_data = 0xff;
	set_bank(0);
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	i8255_reset(&s_ppi[0]);   // (mode 0x9b: port C an input, its output the floating 0xff: bank 15)
	i8255_reset(&s_ppi[1]);
}

static int angelkds_supported(const char *machine) { return !strcmp(machine, "angelkds") || !strcmp(machine, "spcpostn"); }

static void angelkds_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	rbx_gfx_free(&s_tx);
	rbx_gfx_free(&s_bg[0]);
	rbx_gfx_free(&s_bg[1]);
	rbx_gfx_free(&s_spr);
	free(s_ops);
	s_ops = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
}

static int angelkds_init(const rbx_game *g)
{
	uint32_t cs = 0, ss = 0, t0 = 0, t1 = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_bank = rbx_region("banked_roms", &s_bank_size);
	s_snd = rbx_region("audiocpu", &s_snd_size);
	const uint8_t *chars = rbx_region("chars", &cs), *spr = rbx_region("sprites", &ss);
	const uint8_t *top = rbx_region("bgtiles_top", &t0), *bot = rbx_region("bgtiles_bottom", &t1);
	if (!s_rom || s_rom_size < 0x8000 || !s_bank || !s_snd || !chars || !spr || ss < 0x10000 || !top || !bot) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!strcmp(g->machine, "spcpostn")) {
		s_ops = calloc(1, 0x10000);
		if (!s_ops) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		segacrpt_decode("317-0005", s_rom, s_ops);
	}
	{
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static const uint32_t cx[8] = { 0, 4, 8, 12, 16, 20, 24, 28 };
		static const uint32_t cy[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		const rbx_gfx_layout lc = { 8, 8, 4, pl, cx, cy, 256 };
		const uint32_t half = ss / 2 * 8;
		const uint32_t sp[4] = { 0, 4, half, half + 4 };
		static const uint32_t sx[16] = { 0, 1, 2, 3, 8, 9, 10, 11, 16, 17, 18, 19, 24, 25, 26, 27 };
		static const uint32_t sy[16] = { 0, 32, 64, 96, 128, 160, 192, 224, 256, 288, 320, 352, 384, 416, 448, 480 };
		const rbx_gfx_layout ls = { 16, 16, 4, sp, sx, sy, 512 };
		if (rbx_gfx_decode(&s_tx, &lc, chars, cs) || rbx_gfx_decode(&s_bg[0], &lc, top, t0) ||
		    rbx_gfx_decode(&s_bg[1], &lc, bot, t1) || rbx_gfx_decode(&s_spr, &ls, spr, ss / 2)) {
			rbx_fail("%s: out of memory", g->set);
			angelkds_exit();
			return -1;
		}
	}
	static const char *const ports[5] = { "I40", "I41", "I80", "I81", "I82" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(ports[i]);
	memset(s_ppi, 0, sizeof(s_ppi));
	s_ppi[0].in_pa = ppi0_pa;
	s_ppi[0].in_pb = ppi0_pb;
	s_ppi[0].in_pc = ppi0_pc;
	s_ppi[0].out_pc = ppi0_pc_w;
	s_ppi[1].in_pa = ppi1_pa;
	s_ppi[1].in_pb = ppi1_pb;
	s_ppi[1].in_pc = ppi1_pc;
	for (int i = 0; i < 2; i++)
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0xff;
	// sound: two YM2203 at 4 MHz, the SSG 0.65, the FM 0.45; the first one's IRQ to the sound CPU
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = SND_HZ;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = 166;
	yc.gain[3] = 115;
	yc.irq = ym_irq;
	int rc = rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1);
	yc.irq = NULL;
	rc = rc || rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!rc) {
		s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
		s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	}
	if (rc || !s_snap || !s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		angelkds_exit();
		return -1;
	}
	s_mq = (uint32_t)(((uint64_t)MAIN_HZ << 16) / (60 * LINES * 10));
	s_sq = (uint32_t)(((uint64_t)SND_HZ << 16) / (60 * LINES * 10));
	memset(s_map, 0, sizeof(s_map));
	memset(s_smap, 0, sizeof(s_smap));
	for (uint32_t p = 0; p < 0x80; p++)   // (Space Position: the data decrypted in place)
		s_map[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x80; p++)
		if (p * 256 + 256 <= s_snd_size)
			s_smap[p] = s_snd + p * 256;
	angelkds_reset();
	return 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int snd, int load)
{
	z80 m = *z;
	const int rc = rbx_state_io(ctx, tag, &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m, snd);
		*z = m;
	}
	return rc;
}

static int angelkds_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "angelkds", &b, (uint32_t)offsetof(struct angelkds_state, state_end));
	rc |= rbx_state_io(ctx, "ppi0", (uint8_t *)&s_ppi[0] + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ppi1", (uint8_t *)&s_ppi[1] + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	rc |= z_state(ctx, "main", &s_cpu, 0, load);
	rc |= z_state(ctx, "snd", &s_scpu, 1, load);
	if (!rc && load)
		set_bank(b.bank);
	return rc ? -1 : 0;
}

static int angelkds_save(void *ctx) { return angelkds_state_io(ctx, 0); }
static int angelkds_load(void *ctx) { return angelkds_state_io(ctx, 1); }

const rbx_driver rbx_drv_angelkds = { "Sega Angel Kids", angelkds_init, angelkds_exit, angelkds_reset, angelkds_frame,
                                      angelkds_save, angelkds_load, angelkds_supported, angelkds_render, NULL };
