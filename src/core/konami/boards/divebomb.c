/*  Konami Kyuukoukabakugekitai - Dive Bomber Squad (a prototype). Ported from MAME src/mame/konami/divebomb.cpp
    (BSD-3-Clause, copyright-holders: David Haywood, Phil Bennett) and the resistor networks of src/lib/util/resnet.cpp
    (BSD-3-Clause, copyright-holders: Couriersud). Three Z80s at 6 MHz (the text layer and sound, the sprites, the two
    K051316s) talking through four latches, run in slices of 4 cycles as MAME's quantum; a 32x32 text tilemap of 2bpp
    8x8 tiles, 16x16 4bpp sprites, two 8bpp K051316s (their ROMs inverted); the palette from 4-bit PROMs through
    2k / 1k / 470 / 220 ohms; six SN76489s at 3 MHz, 0.15 each.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../video/gfxlayout.h"
#include "../../video/k051316.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 6000000u      // (24 MHz / 4)
#define SN_CLOCK 3000000u       // (24 MHz / 8)
#define SN_DIV 32
#define SND_RATE (SN_CLOCK / 2 / SN_DIV)
#define LINES 256
#define FRAME_CYC (CPU_CLOCK / 60)   // (100000)
#define SLICE 4                  // (set_maximum_quantum(clock / 4))
#define EV_LAT 3                 // (a latch access's time: its instruction's end less this, as MAME's I/O cycle)
#define VIS_W 256
#define VIS_H 224
#define NPENS (0xd00 + 1)        // (the PROMs' 0xd00 and the black pen)
#define BLACK_PEN 0xd00
#define MIX_CAP 2048

enum { L_FG2SPR, L_FG2ROZ, L_SPR2FG, L_ROZ2FG };

static const uint8_t *s_rom[3], *s_rozdata;
static uint32_t s_rom_size[3], s_rozdata_size;
static const uint8_t *s_prom_fg, *s_prom_r1, *s_prom_r2, *s_prom_spr;
static uint8_t *s_roz_rom[2];   // (the K051316s' ROMs inverted: ROMREGION_INVERT)
static rbx_gfx s_fg_gfx, s_spr_gfx;
static k051316_t s_k316[2];
static z80 s_z[3];
static const uint8_t *s_map[3][256];
static sn76496_t s_sn[6];
static int32_t *s_mix;
static uint8_t *s_pri;
static int s_port[7];
static uint32_t s_pal[0xd00];

static struct {
	uint8_t fgram[0x800], spriteram[0x800];
	uint8_t ram[3][0x2000];          // (each CPU's e000-ffff)
	uint8_t latch[4], pending[4];    // (the generic latches: their values and data pending)
	// the latch accesses' timers (MAME's synchronize: at the accessing CPU's time, which ends its slice): a write's
	// value and data pending, a read's line change, seen when the time is reached
	uint8_t ev_n, ev_id[16], ev_v[16], ev_w[16];
	uint64_t ev_t[16];
	int32_t irq[3];                  // (the CPUs' IRQ lines: the latches' pending)
	uint8_t roz_enable[2], roz_pal, rozbank;
	uint64_t t;                      // (the slices' end, in CPU cycles)
	uint64_t sn_t;                   // (the SN76489s' time, in CPU cycles)
	uint32_t sn_frac, frame;
	uint8_t state_end;
} d;

// ---- the drawing's snapshot ----
static struct { uint8_t fgram[0x800], spriteram[0x800], roz_enable[2], roz_pal; k051316_t k316[2]; } s_vs;

static void zoom_cb(int chip, int *code, int *color)   // (zoom_callback_1 / 2: the palette select of the drawn frame)
{
	*code |= (*color & 0x03) << 8;
	*color = chip == 0 ? ((s_vs.roz_pal >> 4) & 3) : 4 + (s_vs.roz_pal & 3);
}

static void capture(void)
{
	memcpy(s_vs.fgram, d.fgram, sizeof(s_vs.fgram));
	memcpy(s_vs.spriteram, d.spriteram, sizeof(s_vs.spriteram));
	memcpy(s_vs.roz_enable, d.roz_enable, sizeof(s_vs.roz_enable));
	s_vs.roz_pal = d.roz_pal;
	for (int i = 0; i < 2; i++)
		s_vs.k316[i] = s_k316[i];   // (the configuration too: gfx and the drawing cache are shared)
}

static void spr_draw(uint32_t code, int color, int sx, int sy)   // (transpen, pen 0)
{
	code %= s_spr_gfx.count;
	if (!s_spr_gfx.used[code] || sy >= VIS_H || sy + 16 <= 0 || sx >= VIS_W)
		return;
	const uint8_t *src = s_spr_gfx.pix + code * 256;
	const uint16_t base = (uint16_t)(0xc00 + color * 16);
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < 16; y++) {
		const int yy = sy + y;
		if (yy < 0 || yy >= VIS_H)
			continue;
		uint16_t *o = rbx_video.bitmap + yy * pitch;
		const uint8_t *s = src + y * 16;
		for (int x = 0; x < 16; x++) {
			const int xx = sx + x;
			if (xx < VIS_W && s[x])
				o[xx] = (uint16_t)(base + s[x]);
		}
	}
}

static void db_render(void)   // (screen_update)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	rbx_video.palette[BLACK_PEN] = 0;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *o = rbx_video.bitmap + y * pitch;
		for (int x = 0; x < VIS_W; x++)
			o[x] = BLACK_PEN;
	}
	for (int chip = 1; chip >= 0; chip--)
		if (s_vs.roz_enable[chip]) {
			k051316_t *k = &s_vs.k316[chip];
			k->cb = zoom_cb;
			k051316_zoom_draw(k, rbx_video.bitmap, s_pri, pitch, 0, 0, 0, 0, VIS_W - 1, VIS_H - 1, 0, 0);
		}
	for (int i = 0; i < 0x800; i += 4) {   // (draw_sprites: in order, also 256 lines up)
		const uint8_t *s = s_vs.spriteram + i;
		const uint32_t code = (uint32_t)(s[2] + ((s[1] & 0x0f) << 8));
		const int color = s[1] >> 4;
		spr_draw(code, color, s[0], s[3]);
		spr_draw(code, color, s[0], s[3] - 256);
	}
	for (int y = 0; y < VIS_H; y++) {   // (the text layer: scroll y 16, pen 0 see-through)
		const int my = (y + 16) & 255;
		uint16_t *o = rbx_video.bitmap + y * pitch;
		for (int tx = 0; tx < 32; tx++) {
			const int ti = (my >> 3) * 32 + tx;
			const int attr = s_vs.fgram[ti + 0x400];
			const uint32_t code = (uint32_t)(s_vs.fgram[ti] | (attr & 3) << 8) % s_fg_gfx.count;
			if (!s_fg_gfx.used[code])
				continue;
			const uint8_t *src = s_fg_gfx.pix + code * 64 + (my & 7) * 8;
			const uint16_t base = (uint16_t)(0x800 + (attr >> 4) * 4);
			for (int x = 0; x < 8; x++)
				if (src[x])
					o[tx * 8 + x] = (uint16_t)(base + src[x]);
		}
	}
}

// ---- the palette (decode_proms: compute_resistor_weights(0, 255, -1.0) of 2k, 1k, 470, 220 for each gun) ----
static void make_palette(void)
{
	static const double res[4] = { 2000, 1000, 470, 220 };
	double w[4], sum = 0.0;
	for (int n = 0; n < 4; n++) {
		double r0 = 1.0 / 1e12, r1 = 1.0 / 1e12;
		for (int j = 0; j < 4; j++) {
			if (j == n)
				r1 += 1.0 / res[j];
			else
				r0 += 1.0 / res[j];
		}
		r0 = 1.0 / r0;
		r1 = 1.0 / r1;
		double v = 255.0 * r0 / (r1 + r0);
		w[n] = v < 0 ? 0 : v > 255 ? 255 : v;
		sum += w[n];
	}
	for (int n = 0; n < 4; n++)
		w[n] *= 255.0 / sum;
	struct { const uint8_t *rgn; int size, index, inv; } p[4] = {
		{ s_prom_spr, 0x100, 0xc00, 0 }, { s_prom_fg, 0x400, 0x800, 0 }, { s_prom_r1, 0x400, 0, 1 }, { s_prom_r2, 0x400, 0x400, 1 } };
	for (int k = 0; k < 4; k++)
		for (int i = 0; i < p[k].size; i++) {
			int c[3];
			const uint8_t v[3] = { p[k].rgn[i + p[k].size * 2], p[k].rgn[i + p[k].size], p[k].rgn[i] };
			for (int g = 0; g < 3; g++)
				c[g] = (int)(w[0] * (v[g] & 1) + w[1] * ((v[g] >> 1) & 1) + w[2] * ((v[g] >> 2) & 1) + w[3] * ((v[g] >> 3) & 1) + 0.5);
			s_pal[p[k].index + (p[k].inv ? (i ^ 0xff) : i)] = (uint32_t)(c[0] << 16 | c[1] << 8 | c[2]);
		}
}

// ---- the latches (generic_latch_8: a write seen once the writer's slice is over, a read clears data pending) ----
static void irq_update(void)
{
	d.irq[0] = d.pending[L_SPR2FG] | d.pending[L_ROZ2FG];
	d.irq[1] = d.pending[L_FG2SPR];
	d.irq[2] = d.pending[L_FG2ROZ];
}

// the SN76489s (at half the CPU clock) up to the CPU time t: before a write and at the frame's end
static int s_mix_n;

static void sn_to(uint64_t t)
{
	if (t <= d.sn_t)
		return;
	d.sn_frac += (uint32_t)(t - d.sn_t);
	d.sn_t = t;
	const uint32_t clocks = d.sn_frac / 2;
	d.sn_frac -= clocks * 2;
	int k = 0;
	for (int i = 0; i < 6; i++)
		k = sn76496_render(&s_sn[i], clocks, s_mix + s_mix_n, MIX_CAP - s_mix_n);
	s_mix_n += k;
}

static void ev_add(int id, int write, uint8_t v)
{
	if (d.ev_n < 16) {
		d.ev_id[d.ev_n] = (uint8_t)id;
		d.ev_w[d.ev_n] = (uint8_t)write;
		d.ev_v[d.ev_n] = v;
		d.ev_t[d.ev_n++] = UINT64_MAX;   // (the time set once the CPU's instruction is over)
	}
	z80_break = 1;   // (the CPU's slice ends after this instruction)
}

static void latch_w(int id, uint8_t v) { ev_add(id, 1, v); }

static uint8_t latch_r(int id)
{
	if (d.pending[id]) {   // (set_latch_written(false) at once, the IRQ line's change synchronized)
		d.pending[id] = 0;
		ev_add(id, 0, 0);
	}
	return d.latch[id];
}

// the timers due by d.t, in order; the CPUs take an interrupt before their next instruction
static void ev_fire(void)
{
	int fired = 0, k = 0;
	for (int i = 0; i < d.ev_n; i++) {
		if (d.ev_t[i] <= d.t) {
			if (d.ev_w[i]) {
				d.latch[d.ev_id[i]] = d.ev_v[i];
				d.pending[d.ev_id[i]] = 1;
			}
			fired = 1;
			continue;
		}
		d.ev_id[k] = d.ev_id[i];
		d.ev_w[k] = d.ev_w[i];
		d.ev_v[k] = d.ev_v[i];
		d.ev_t[k++] = d.ev_t[i];
	}
	d.ev_n = (uint8_t)k;
	if (!fired)
		return;
	irq_update();
	for (int i = 0; i < 3; i++)
		if (d.irq[i])
			z80_check_interrupts(&s_z[i], d.irq[i]);
}

// ---- the memory maps ----
static uint8_t fg_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size[0] ? s_rom[0][a] : 0;
	if (a >= 0xc000 && a < 0xc800)
		return d.fgram[a - 0xc000];
	if (a >= 0xe000)
		return d.ram[0][a - 0xe000];
	return 0;
}

static void fg_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800)
		d.fgram[a - 0xc000] = v;
	else if (a >= 0xe000)
		d.ram[0][a - 0xe000] = v;
}

static uint8_t fg_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x10: return latch_r(L_ROZ2FG);
	case 0x20: return latch_r(L_SPR2FG);
	case 0x30: return (uint8_t)rbx_port_read(s_port[4]);
	case 0x31: return (uint8_t)rbx_port_read(s_port[5]);
	case 0x32: return (uint8_t)rbx_port_read(s_port[0]);
	case 0x33: return (uint8_t)rbx_port_read(s_port[1]);
	case 0x34: return (uint8_t)rbx_port_read(s_port[2]);
	case 0x35: return (uint8_t)rbx_port_read(s_port[3]);
	case 0x36: return (uint8_t)rbx_port_read(s_port[6]);
	case 0x37: return (uint8_t)(d.pending[L_ROZ2FG] | d.pending[L_SPR2FG] << 1);   // (fgcpu_comm_flags_r)
	}
	return 0;
}

static void fg_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p <= 0x05) {
		sn_to((uint64_t)((int64_t)d.t + (long)(s_z[0].cyc - (unsigned long)d.t)));
		sn76496_write(&s_sn[p], v);
	}
	else if (p == 0x10)
		latch_w(L_FG2ROZ, v);
	else if (p == 0x20)
		latch_w(L_FG2SPR, v);
}

static uint8_t spr_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size[1] ? s_rom[1][a] : 0;
	if (a >= 0xc000 && a < 0xc800)
		return d.spriteram[a - 0xc000];
	if (a >= 0xe000)
		return d.ram[1][a - 0xe000];
	return 0;
}

static void spr_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800)
		d.spriteram[a - 0xc000] = v;
	else if (a >= 0xe000)
		d.ram[1][a - 0xe000] = v;
}

static uint8_t spr_in(z80 *z, uint8_t p) { (void)z; return p == 0x80 ? latch_r(L_FG2SPR) : 0; }
static void spr_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x80)
		latch_w(L_SPR2FG, v);
}

static void rozbank_set(void)
{
	const uint32_t base = (uint32_t)d.rozbank * 0x4000;
	for (int p = 0; p < 0x40; p++)
		s_map[2][0x80 + p] = base + (uint32_t)p * 256 + 256 <= s_rozdata_size ? s_rozdata + base + p * 256 : NULL;
}

static uint8_t roz_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size[2] ? s_rom[2][a] : 0;
	if (a < 0xc000) {
		const uint32_t o = (uint32_t)d.rozbank * 0x4000 + (a - 0x8000u);
		return o < s_rozdata_size ? s_rozdata[o] : 0;
	}
	if (a < 0xc800)
		return k051316_read(&s_k316[0], a & 0x7ff);
	if (a >= 0xd000 && a < 0xd800)
		return k051316_read(&s_k316[1], a & 0x7ff);
	if (a >= 0xe000)
		return d.ram[2][a - 0xe000];
	return 0;
}

static void roz_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc800)
		k051316_write(&s_k316[0], a & 0x7ff, v);
	else if (a >= 0xd000 && a < 0xd800)
		k051316_write(&s_k316[1], a & 0x7ff, v);
	else if (a >= 0xe000)
		d.ram[2][a - 0xe000] = v;
}

static uint8_t roz_in(z80 *z, uint8_t p) { (void)z; return p == 0x40 ? latch_r(L_FG2ROZ) : 0; }
static void roz_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00) {   // (rozcpu_bank_w: bitswap<8>(data, 4, 5, 6, 7, 3, 2, 1, 0) >> 4)
		d.rozbank = (uint8_t)((v >> 4 & 1) << 3 | (v >> 5 & 1) << 2 | (v >> 6 & 1) << 1 | (v >> 7 & 1));
		rozbank_set();
	} else if (p == 0x10)
		s_k316[1].wrap = !(v & 1);
	else if (p == 0x12)
		d.roz_enable[0] = !(v & 1);
	else if (p == 0x13)
		d.roz_enable[1] = !(v & 1);
	else if (p == 0x14)
		s_k316[0].wrap = !(v & 1);
	else if (p >= 0x20 && p < 0x30)
		k051316_ctrl_w(&s_k316[0], p & 0x0f, v);
	else if (p >= 0x30 && p < 0x40)
		k051316_ctrl_w(&s_k316[1], p & 0x0f, v);
	else if (p == 0x40)
		latch_w(L_ROZ2FG, v);
	else if (p == 0x50)
		d.roz_pal = v;
}

// ---- init / frame ----
static uint8_t (*const s_rd[3])(void *, uint16_t) = { fg_rd, spr_rd, roz_rd };
static void (*const s_wr[3])(void *, uint16_t, uint8_t) = { fg_wr, spr_wr, roz_wr };
static uint8_t (*const s_in[3])(z80 *, uint8_t) = { fg_in, spr_in, roz_in };
static void (*const s_out[3])(z80 *, uint8_t, uint8_t) = { fg_out, spr_out, roz_out };

static void z_setup(int i)
{
	s_z[i].read_byte = s_rd[i];
	s_z[i].write_byte = s_wr[i];
	s_z[i].port_in = s_in[i];
	s_z[i].port_out = s_out[i];
	s_z[i].userdata = NULL;
	s_z[i].read_map = s_map[i];
	s_z[i].op_rom = NULL;
	s_z[i].int_data = 0xff;
}

static void maps_set(void)
{
	memset(s_map, 0, sizeof(s_map));
	for (int i = 0; i < 3; i++) {
		for (uint32_t p = 0; p < 0x80; p++)
			if (p * 256 + 256 <= s_rom_size[i])
				s_map[i][p] = s_rom[i] + p * 256;
		for (int p = 0; p < 0x20; p++)
			s_map[i][0xe0 + p] = d.ram[i] + p * 256;
	}
	for (int p = 0; p < 8; p++) {
		s_map[0][0xc0 + p] = d.fgram + p * 256;
		s_map[1][0xc0 + p] = d.spriteram + p * 256;
		s_map[2][0xc0 + p] = s_k316[0].ram + p * 256;
		s_map[2][0xd0 + p] = s_k316[1].ram + p * 256;
	}
	rozbank_set();
}

static void db_exit(void);
static void db_reset(void);

static int db_init(const rbx_game *g)
{
	static const char *const cpus[3] = { "fgcpu", "spritecpu", "rozcpu" };
	uint32_t fs, ss, r1s, r2s, ps[4];
	for (int i = 0; i < 3; i++)
		s_rom[i] = rbx_region(cpus[i], &s_rom_size[i]);
	s_rozdata = rbx_region("rozcpudata", &s_rozdata_size);
	const uint8_t *fg = rbx_region("fgrom", &fs), *spr = rbx_region("sprites", &ss);
	const uint8_t *r1 = rbx_region("k051316_1", &r1s), *r2 = rbx_region("k051316_2", &r2s);
	s_prom_fg = rbx_region("fg_proms", &ps[0]);
	s_prom_r1 = rbx_region("k051316_1_pr", &ps[1]);
	s_prom_r2 = rbx_region("k051316_2_pr", &ps[2]);
	s_prom_spr = rbx_region("spr_proms", &ps[3]);
	if (!s_rom[0] || !s_rom[1] || !s_rom[2] || !s_rozdata || !fg || !spr || !r1 || !r2 || r1s != 0x40000 || r2s != 0x40000 ||
	    !s_prom_fg || ps[0] < 0xc00 || !s_prom_r1 || ps[1] < 0xc00 || !s_prom_r2 || ps[2] < 0xc00 || !s_prom_spr || ps[3] < 0x300) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	memset(&d, 0, sizeof(d));
	static const uint32_t fg_planes[2] = { 8, 0 }, fg_x[8] = { 0, 1, 2, 3, 4, 5, 6, 7 },
	                      fg_y[8] = { 0, 16, 32, 48, 64, 80, 96, 112 };
	static const rbx_gfx_layout fg_l = { 8, 8, 2, fg_planes, fg_x, fg_y, 128 };
	static const uint32_t sp_planes[4] = { 24, 16, 8, 0 },
	                      sp_x[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 32, 33, 34, 35, 36, 37, 38, 39 },
	                      sp_y[16] = { 0, 64, 128, 192, 256, 320, 384, 448, 512, 576, 640, 704, 768, 832, 896, 960 };
	static const rbx_gfx_layout sp_l = { 16, 16, 4, sp_planes, sp_x, sp_y, 1024 };
	s_mix = (int32_t *)calloc(MIX_CAP, sizeof(int32_t));
	for (int i = 0; i < 2; i++)
		s_roz_rom[i] = (uint8_t *)malloc(0x40000);
	if (!s_mix || !s_roz_rom[0] || !s_roz_rom[1] || rbx_gfx_decode(&s_fg_gfx, &fg_l, fg, fs) ||
	    rbx_gfx_decode(&s_spr_gfx, &sp_l, spr, ss)) {
		rbx_fail("%s: out of memory", g->set);
		db_exit();
		return -1;
	}
	for (uint32_t i = 0; i < 0x40000; i++) {   // (ROMREGION_INVERT)
		s_roz_rom[0][i] = (uint8_t)~r1[i];
		s_roz_rom[1][i] = (uint8_t)~r2[i];
	}
	for (int i = 0; i < 2; i++)
		if (k051316_init_bpp(&s_k316[i], i, 8, s_roz_rom[i], 0x40000, 8, -16, zoom_cb)) {
			rbx_fail("%s: out of memory", g->set);
			db_exit();
			return -1;
		}
	make_palette();
	for (int i = 0; i < 6; i++)
		sn76496_init(&s_sn[i], SN_CLOCK, SN76489_CONFIG, 38, SN_DIV, 0);   // (0.15)
	static const char *const ports[7] = { "DSW1", "DSW2", "DSW3", "DSW4", "IN0", "IN1", "SYSTEM" };
	for (int i = 0; i < 7; i++)
		s_port[i] = rbx_port_find(ports[i]);
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		db_exit();
		return -1;
	}
	s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1);
	if (!s_pri) {
		rbx_fail("%s: out of memory", g->set);
		db_exit();
		return -1;
	}
	db_reset();
	return 0;
}

static void db_exit(void)
{
	for (int i = 0; i < 2; i++) {
		k051316_exit(&s_k316[i]);
		free(s_roz_rom[i]);
		s_roz_rom[i] = NULL;
	}
	rbx_gfx_free(&s_fg_gfx);
	rbx_gfx_free(&s_spr_gfx);
	free(s_mix);
	free(s_pri);
	s_mix = NULL;
	s_pri = NULL;
}

static void db_reset(void)
{
	memset(&d, 0, offsetof(__typeof__(d), state_end));
	s_mix_n = 0;
	for (int i = 0; i < 2; i++)
		k051316_reset(&s_k316[i]);   // (machine_reset: wraparound off, the layers off)
	for (int i = 0; i < 6; i++)
		sn76496_reset(&s_sn[i]);
	for (int i = 0; i < 3; i++) {
		z80_init(&s_z[i]);
		z_setup(i);
	}
	maps_set();
}

// a slice of the three CPUs in MAME's order up to target. A latch access is a timer at its CPU's time (that CPU's slice
// ends there; the CPUs after it run only up to it: target lowered)
static void round_run(uint64_t *target)
{
	for (int i = 0; i < 3; i++) {
		if ((long)(s_z[i].cyc - (unsigned long)*target) >= 0)
			continue;
		const int n0 = d.ev_n;
		z80_run(&s_z[i], (unsigned long)*target, &d.irq[i], 0);
		z80_break = 0;
		if (d.ev_n != n0) {   // (the slice ends: the CPUs after it run up to its time)
			const uint64_t now = (uint64_t)((int64_t)d.t + (long)(s_z[i].cyc - (unsigned long)d.t));
			for (int e = n0; e < d.ev_n; e++)
				d.ev_t[e] = now - EV_LAT;
			if (now < *target)
				*target = now;
		}
	}
}

// the CPUs up to end in MAME's timeslices (the quantum's end or the next timer: no other timer than the vblank's)
static void run_to(uint64_t end)
{
	while (d.t < end) {
		uint64_t target = d.t + SLICE < end ? d.t + SLICE : end;
		for (int e = 0; e < d.ev_n; e++)
			if (d.ev_t[e] < target)
				target = d.ev_t[e] > d.t ? d.ev_t[e] : d.t + 1;
		round_run(&target);
		d.t = target;
		ev_fire();
	}
}

static void db_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	const uint64_t t0 = (uint64_t)d.frame * FRAME_CYC;
	// (the frame from the vblank start, as the machine starts: the NMI of all three CPUs)
	for (int i = 0; i < 3 && d.frame; i++) {   // (none at power on: the CPUs' reset clears it)
		z80_gen_nmi(&s_z[i]);
		z80_check_interrupts(&s_z[i], d.irq[i]);
	}
	run_to(t0 + FRAME_CYC * (LINES - VIS_H) / LINES);   // (the vblank's end: a timer too)
	run_to(t0 + FRAME_CYC);
	rbx_video_wait_idle();   // (the next vblank's start: the snapshot)
	capture();
	rbx_video_frame_done();
	sn_to(t0 + FRAME_CYC);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	d.frame++;
}

static int db_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "db", &d, (uint32_t)offsetof(__typeof__(d), state_end));
	for (int i = 0; i < 2; i++)
		rc |= k051316_state(&s_k316[i], ctx, load, i ? "db_k316b" : "db_k316a");
	for (int i = 0; i < 6; i++) {
		static const char *const tags[6] = { "db_sn0", "db_sn1", "db_sn2", "db_sn3", "db_sn4", "db_sn5" };
		rc |= rbx_state_io(ctx, tags[i], &s_sn[i], sn76496_state_size());
	}
	for (int i = 0; i < 3; i++) {
		static const char *const tags[3] = { "db_z0", "db_z1", "db_z2" };
		z80 z = s_z[i];
		rc |= rbx_state_io(ctx, tags[i], &z, sizeof(z));
		if (!rc && load) {
			s_z[i] = z;
			z_setup(i);
		}
	}
	if (!rc && load)
		maps_set();
	return rc ? -1 : 0;
}

static int db_save(void *ctx) { return db_state(ctx, 0); }
static int db_load(void *ctx) { return db_state(ctx, 1); }
static int db_supported(const char *machine) { return !strcmp(machine, "divebomb"); }

const rbx_driver rbx_drv_divebomb = { "Konami Dive Bomber", db_init, db_exit, db_reset, db_frame, db_save, db_load,
                                      db_supported, db_render, NULL };
