/*  Gaelco first generation 68000 boards (REF 901112 Big Karnak, REF 922804 Maniac Square / Squash / Thunder Hoop /
    Biomechanical Toy / Last KM, the Xor World "flat" prototype). Ported from MAME src/mame/gaelco/gaelco.cpp,
    gaelco.h and gaelco_v.cpp (BSD-3-Clause, copyright-holders: Manuel Abadia).
    68000 (IRQ 6 asserted at vblank, cleared by the INT 6 ACK write), two 32x32 tilemaps of 16x16 tiles with four
    priority categories (split into two pen layers on Big Karnak / Squash / Thunder Hoop), 8x8 / 16x16 sprites,
    xBGR_555 palette; sound: an OKIM6295 with its banked upper 64 KB (REF 922804), a 6809 with a YM3812 and an
    OKIM6295 (Big Karnak), a Z80 with a YM3812 (Xor World); the video RAM encryption of Squash / Thunder Hoop
    (machine/gaelcrpt.c).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m6809/m6809.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/okim6295.h"
#include "../../video/gfxlayout.h"
#include "../machine/gaelcrpt.h"

#include <stdlib.h>
#include <string.h>

#define LINES 512                // set_size(32*16, 32*16)
#define VIS_Y0 16                // set_visarea(0, 319, 16, 255)
#define VIS_H 240
#define VBL_LINE 256

enum { SND_OKI, SND_KARNAK, SND_XORW };
enum { MAP_MANIAC, MAP_KARNAK, MAP_XORW };

// one tilemap draw of screen_update_*: tilemap, pen layer (1: LAYER0, 2: LAYER1), category, priority code
typedef struct { uint8_t tm, layer, cat, pri; } draw_op;

static const draw_op s_draw_maniac[] = {   // screen_update_maniacsq (no layer flags: LAYER0)
	{ 1, 1, 3, 0 }, { 0, 1, 3, 0 }, { 1, 1, 2, 1 }, { 0, 1, 2, 1 },
	{ 1, 1, 1, 2 }, { 0, 1, 1, 2 }, { 1, 1, 0, 4 }, { 0, 1, 0, 4 },
};
static const draw_op s_draw_squash[] = {   // screen_update_squash
	{ 1, 2, 3, 0 }, { 1, 1, 3, 0 }, { 0, 2, 3, 0 }, { 0, 1, 3, 0 },
	{ 1, 2, 2, 1 }, { 1, 1, 2, 1 }, { 0, 2, 2, 1 }, { 0, 1, 2, 1 },
	{ 1, 2, 1, 2 }, { 0, 2, 1, 2 }, { 1, 1, 1, 4 }, { 0, 1, 1, 4 },
	{ 1, 2, 0, 8 }, { 1, 1, 0, 8 }, { 0, 2, 0, 8 }, { 0, 1, 0, 8 },
};
static const draw_op s_draw_karnak[] = {   // screen_update_bigkarnk
	{ 1, 2, 3, 0 }, { 0, 2, 3, 0 }, { 1, 1, 3, 1 }, { 0, 1, 3, 1 },
	{ 1, 2, 2, 1 }, { 0, 2, 2, 1 }, { 1, 1, 2, 2 }, { 0, 1, 2, 2 },
	{ 1, 2, 1, 2 }, { 0, 2, 1, 2 }, { 1, 1, 1, 4 }, { 0, 1, 1, 4 },
	{ 1, 2, 0, 4 }, { 0, 2, 0, 4 }, { 1, 1, 0, 8 }, { 0, 1, 0, 8 },
};

typedef struct {
	const char *machine;
	uint32_t cpu_clock, frame_mhz;
	int snd, map;
	int crypt;                  // gaelcrpt param1 (-1: none; param2 is 0x4228)
	int split;                  // set_transmask(0, 0xff01, 0x00ff): pens 1-7 layer 0, 8-15 layer 1
	int force_high;             // m_sprite_palette_force_high
	int vis_w;
	int spr_dx, spr_dy;         // m_spritexoffset / m_spriteyoffset
	int tm_dx, tm_dy;           // set_scrolldx / set_scrolldy
	const draw_op *draw;
	int ndraw;
} gaelco_cfg;

#define N(a) (int)(sizeof(a) / sizeof(a[0]))
static const gaelco_cfg s_cfgs[] = {
	{ "bigkarnk", 12000000, 58740, SND_KARNAK, MAP_KARNAK, -1, 1, 0x38, 320, 0, 0, 0, 0, s_draw_karnak, N(s_draw_karnak) },
	{ "maniacsq", 12000000, 57420, SND_OKI, MAP_MANIAC, -1, 0, 0x38, 320, 0, 0, 0, 0, s_draw_maniac, N(s_draw_maniac) },
	{ "squash", 10000000, 57420, SND_OKI, MAP_MANIAC, 0x0f, 1, 0x3c, 320, 0, 0, 0, 0, s_draw_squash, N(s_draw_squash) },
	{ "thoop", 12000000, 57420, SND_OKI, MAP_MANIAC, 0x0e, 1, 0x38, 320, 0, 0, 0, 0, s_draw_squash, N(s_draw_squash) },
	{ "xorwflat", 12000000, 57420, SND_XORW, MAP_XORW, -1, 0, 0x38, 256, -80, 9, -208, 8, s_draw_maniac, N(s_draw_maniac) },
};

static const gaelco_cfg *s_cfg;
static uint8_t *s_rom, *s_srom, *s_okirom;
static uint32_t s_rom_size, s_srom_size, s_oki_size;
static uint16_t *s_wram;                  // 64 KB work RAM (calloc: ADR-040)
static uint16_t s_vram[0x1000];           // 0x100000 .. 0x101fff
static uint16_t s_sram[0x1000];           // 0x102000 .. 0x103fff (screen RAM)
static uint16_t s_pal[0x400];
static uint16_t s_spr[0x800];
static uint16_t s_vregs[4];
static uint16_t s_xram[4];                // xorwflat 0x441000 .. 0x441007
static uint8_t s_snd_ram[0x800];          // 6809 0x0000-0x07ff
static uint8_t s_zram[0x2000];            // Z80 0xc000-0xcfff, 0xf800-0xffff
static rbx_gfx s_gfx8;
static uint32_t s_count16;
static uint8_t *s_pri;
static m6809_t s_m6809;
static z80 s_z80;
static okim6295_t s_oki;
static gaelcrpt_t s_crypt;
static int s_port_dsw1, s_port_dsw2, s_port_p1, s_port_p2, s_port_svc;
static int32_t *s_mix;
static int s_mix_cap;
// the resolved draw order: per (tilemap 0 state, tilemap 1 state) the winner (0: pen 0, 1: tilemap 0, 2: tilemap 1)
// and the priority code (state = category * 3 + pen layer, 0 transparent)
static uint8_t s_win[144], s_pcode[144];

static struct {
	uint64_t cpu_frac, snd_frac, ym_frac, oki_frac;
	int64_t snd_target;
	uint32_t okibank;
	uint8_t latch, latch_pending;
	int zline;                  // the Z80's INT line (the latch's data pending)
	int32_t oki_cur;
	uint32_t frame;
	int state_end;
} b;

static struct {
	uint16_t vram[0x1000], pal[0x400], spr[0x800], vregs[4];
} *s_snap;

// ---- sound ----
static uint8_t oki_bank_read(void *user, uint32_t a)
{
	(void)user;
	if (a >= 0x30000)   // 0x30000-0x3ffff: the bank (configure_entries(0, 16, oki, 0x10000))
		a = b.okibank * 0x10000 + (a & 0xffff);
	return s_oki_size ? s_okirom[a % s_oki_size] : 0;
}

static void latch_w(uint8_t v)
{
	b.latch = v;
	b.latch_pending = 1;
	if (s_cfg->snd == SND_KARNAK)
		m6809_set_firq(&s_m6809, 1);
	else
		b.zline = 1;
}
static uint8_t latch_r(void)
{
	b.latch_pending = 0;
	if (s_cfg->snd == SND_KARNAK)
		m6809_set_firq(&s_m6809, 0);
	else
		b.zline = 0;
	return b.latch;
}

static uint8_t snd_read(void *ctx, uint16_t a)   // bigkarnk_snd_map
{
	(void)ctx;
	if (a < 0x800) return s_snd_ram[a];
	if (a >= 0x0c00) return s_srom[a % s_srom_size];
	if (a == 0x800 || a == 0x801) return oki_read(&s_oki);
	if (a == 0xa00 || a == 0xa01) return rbx_ym_read(0, a & 1);
	if (a == 0xb00) return latch_r();
	return 0;
}
static void snd_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x800) s_snd_ram[a] = v;
	else if (a == 0x800 || a == 0x801) oki_write(&s_oki, v);
	else if (a == 0xa00 || a == 0xa01) rbx_ym_write(0, a & 1, v);
}

static uint8_t z_read(void *ud, uint16_t a)   // xorwflat sound_map
{
	(void)ud;
	if (a < 0x8000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0xc000 && a < 0xd000) return s_zram[a - 0xc000];
	if (a >= 0xf800) return s_zram[0x1000 + (a - 0xf800)];
	return 0;
}
static void z_write(void *ud, uint16_t a, uint8_t v)
{
	(void)ud;
	if (a >= 0xc000 && a < 0xd000) s_zram[a - 0xc000] = v;
	else if (a >= 0xf800) s_zram[0x1000 + (a - 0xf800)] = v;
}
static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 0x88 || port == 0x89) return rbx_ym_read(0, port & 1);
	if (port == 0xc0) return latch_r();
	return 0xff;
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (port == 0x88 || port == 0x89) rbx_ym_write(0, port & 1, v);
}
static void z_setup(z80 *z)
{
	z->read_byte = z_read;
	z->write_byte = z_write;
	z->port_in = z_in;
	z->port_out = z_out;
	z->userdata = NULL;
	z->read_map = NULL;
}

static void m6809_map(void)
{
	memset(s_m6809.rpage, 0, sizeof(s_m6809.rpage));
	memset(s_m6809.wpage, 0, sizeof(s_m6809.wpage));
	for (int p = 0; p < 8; p++) {
		s_m6809.rpage[p] = s_snd_ram + p * 256;
		s_m6809.wpage[p] = s_snd_ram + p * 256;
	}
	for (int p = 0x0c; p < 0x100; p++)
		if ((uint32_t)p * 256 + 256 <= s_srom_size)
			s_m6809.rpage[p] = s_srom + p * 256;
	s_m6809.read = snd_read;
	s_m6809.write = snd_write;
	s_m6809.ctx = NULL;
}

// ---- main bus ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (s_cfg->map == MAP_XORW) {
		switch (a) {
		case 0x700000: return (uint16_t)rbx_port_read(s_port_dsw1);
		case 0x700002: return (uint16_t)rbx_port_read(s_port_dsw2);
		case 0x700004: return (uint16_t)rbx_port_read(s_port_p1);
		case 0x700006: return (uint16_t)rbx_port_read(s_port_p2);
		}
		if (a >= 0x700010 && a < 0x700018) return s_vregs[(a >> 1) & 3];
		if (a >= 0x441000 && a < 0x441008) return s_xram[(a >> 1) & 3];
		return 0;
	}
	const int karnak = s_cfg->map == MAP_KARNAK;
	switch (a) {
	case 0x700000: return (uint16_t)rbx_port_read(karnak ? s_port_dsw1 : s_port_dsw2);
	case 0x700002: return (uint16_t)rbx_port_read(karnak ? s_port_dsw2 : s_port_dsw1);
	case 0x700004: return (uint16_t)rbx_port_read(s_port_p1);
	case 0x700006: return (uint16_t)rbx_port_read(s_port_p2);
	case 0x700008: return karnak ? (uint16_t)rbx_port_read(s_port_svc) : 0;
	case 0x70000e: return karnak ? 0 : oki_read(&s_oki);
	}
	return 0;
}
static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void wmask(uint16_t *p, uint16_t v, uint16_t mask) { *p = (uint16_t)((*p & ~mask) | (v & mask)); }

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x100000 && a < 0x104000) {   // (only the encrypted boards reach here: vram_encrypted_w / encrypted_w)
		const int off = (int)((a & 0x1fff) >> 1);
		const uint32_t pc = m68k_get_reg(NULL, M68K_REG_PPC);
		v = gaelcrpt_decrypt(&s_crypt, pc, off, v);
		wmask(a < 0x102000 ? &s_vram[off] : &s_sram[off], v, mask);
		return;
	}
	if (s_cfg->map == MAP_XORW) {
		if (a >= 0x700010 && a < 0x700018) wmask(&s_vregs[(a >> 1) & 3], v, mask);
		else if (a >= 0x441000 && a < 0x441008) wmask(&s_xram[(a >> 1) & 3], v, mask);
		else if (a == 0x70001a) { if (mask & 0xff) latch_w((uint8_t)v); }
		else if (a == 0x70001c) m68k_bus_set_line(6, 0);
		return;
	}
	if (a >= 0x108000 && a < 0x108008) { wmask(&s_vregs[(a >> 1) & 3], v, mask); return; }
	switch (a) {
	case 0x10800c: m68k_bus_set_line(6, 0); break;   // INT 6 ACK / watchdog
	case 0x70000c:   // oki_bankswitch_w
		if (s_cfg->map == MAP_MANIAC && (mask & 0xff))
			b.okibank = v & 0x0f;
		break;
	case 0x70000e:
		if (mask & 0xff) {
			if (s_cfg->map == MAP_KARNAK) latch_w((uint8_t)v);
			else oki_write(&s_oki, (uint8_t)v);
		}
		break;
	}
}
static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	const int sh = a & 1 ? 0 : 8;
	main_write16m(a & ~1u, (uint16_t)(v << sh), (uint16_t)(0xff << sh));
}

// ---- video ----
static void build_draw_table(void)
{
	for (int s0 = 0; s0 < 12; s0++)
		for (int s1 = 0; s1 < 12; s1++) {
			int win = 0, pri = 0;
			for (int i = 0; i < s_cfg->ndraw; i++) {
				const draw_op *d = &s_cfg->draw[i];
				const int s = d->tm ? s1 : s0;
				if (s % 3 == d->layer && s / 3 == d->cat) {
					win = d->tm + 1;
					pri |= d->pri;
				}
			}
			s_win[s0 * 12 + s1] = (uint8_t)win;
			s_pcode[s0 * 12 + s1] = (uint8_t)pri;
		}
}

// one line of tilemap tm: pens with colors into col[], states into st[]
static void tm_line(const uint16_t *vram, int tm, int y, int w, uint16_t *col, uint8_t *st)
{
	const uint16_t *vr = s_snap->vregs;
	const int sx = (tm ? vr[3] : vr[1] + 4) - s_cfg->tm_dx, sy = (tm ? vr[2] : vr[0]) - s_cfg->tm_dy;
	const int ty = (y + sy) & 511;
	const uint16_t *row = vram + tm * 0x800 + (ty >> 4) * 64;
	const int split = s_cfg->split;
	const uint8_t *pix = s_gfx8.pix;
	int x = 0;
	while (x < w) {
		const int tx = (x + sx) & 511;
		const uint16_t *t = row + (tx >> 4) * 2;
		const int data = t[0], data2 = t[1];
		const uint32_t code = rbx_wrap(0x4000u + (uint32_t)(data >> 2), s_count16);
		const int fx = data & 1, fy = (data >> 1) & 1;
		const uint16_t cbase = (uint16_t)((data2 & 0x3f) << 4);
		const int cat3 = ((data2 >> 6) & 3) * 3;
		const int py = fy ? 15 - (ty & 15) : (ty & 15);
		int px0 = tx & 15;
		int n = 16 - px0;
		if (n > w - x) n = w - x;
		for (int i = 0; i < n; i++) {
			const int px = fx ? 15 - (px0 + i) : px0 + i;
			const uint32_t c8 = code * 4 + (uint32_t)((px >> 3) * 2 + (py >> 3));
			const uint8_t pen = pix[c8 * 64 + (py & 7) * 8 + (px & 7)];
			col[x + i] = (uint16_t)(cbase | pen);
			st[x + i] = (uint8_t)(pen ? cat3 + (split && pen >= 8 ? 2 : 1) : 0);
		}
		x += n;
	}
}

static void gaelco_render(void)
{
	for (int i = 0; i < 0x400; i++) {   // xBGR_555
		const uint16_t p = s_snap->pal[i];
		const int r = p & 31, g = (p >> 5) & 31, bl = (p >> 10) & 31;
		rbx_video.palette[i] = (uint32_t)(((r << 3) | (r >> 2)) << 16 | ((g << 3) | (g >> 2)) << 8 | ((bl << 3) | (bl >> 2)));
	}
	const int w = s_cfg->vis_w, pitch = rbx_video.pitch;
	uint16_t col0[512], col1[512];
	uint8_t st0[512], st1[512];
	for (int y = 0; y < VIS_H; y++) {
		tm_line(s_snap->vram, 0, y + VIS_Y0, w, col0, st0);
		tm_line(s_snap->vram, 1, y + VIS_Y0, w, col1, st1);
		uint16_t *d = rbx_video.bitmap + y * pitch;
		uint8_t *pr = s_pri + y * pitch;
		for (int x = 0; x < w; x++) {
			const int k = st0[x] * 12 + st1[x];
			const int win = s_win[k];
			d[x] = win == 1 ? col0[x] : win == 2 ? col1[x] : 0;
			pr[x] = s_pcode[k];
		}
	}
	// draw_sprites
	const uint16_t *spr = s_snap->spr;
	for (int i = 0x800 - 4 - 1; i >= 3; i -= 4) {
		const int sx = spr[i + 2] & 0x01ff;
		const int sy = (240 - (spr[i] & 0x00ff)) & 0x00ff;
		int number = spr[i + 3];
		const int color = (spr[i + 2] & 0x7e00) >> 9;
		const int attr = (spr[i] & 0xfe00) >> 9;
		int priority = (spr[i] & 0x3000) >> 12;
		const int xflip = (attr >> 5) & 1, yflip = (attr >> 6) & 1;
		if (color >= s_cfg->force_high)
			priority = 4;
		uint32_t pri_mask = 0;
		switch (priority) {
		case 0: pri_mask = 0xff00; break;
		case 1: pri_mask = 0xff00 | 0xf0f0; break;
		case 2: pri_mask = 0xff00 | 0xf0f0 | 0xcccc; break;
		case 3: pri_mask = 0xff00 | 0xf0f0 | 0xcccc | 0xaaaa; break;
		default: pri_mask = 0; break;
		}
		int spr_size;
		if (attr & 0x04)
			spr_size = 1;
		else {
			spr_size = 2;
			number &= ~3;
		}
		for (int yy = 0; yy < spr_size; yy++)
			for (int xx = 0; xx < spr_size; xx++) {
				const int ex = xflip ? spr_size - 1 - xx : xx, ey = yflip ? spr_size - 1 - yy : yy;
				rbx_gfx_prio_transpen(&s_gfx8, (uint32_t)(number + ex * 2 + ey), (uint16_t)(color << 4), xflip, yflip,
				                      s_cfg->spr_dx + sx - 0x0f + xx * 8, s_cfg->spr_dy + sy + yy * 8 - VIS_Y0,
				                      rbx_video.bitmap, s_pri, pitch, w, VIS_H, pri_mask);
			}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, s_vram, sizeof(s_vram));
	memcpy(s_snap->pal, s_pal, sizeof(s_pal));
	memcpy(s_snap->spr, s_spr, sizeof(s_spr));
	memcpy(s_snap->vregs, s_vregs, sizeof(s_vregs));
	rbx_video_frame_done();
}

// ---- init / frame ----
static void gaelco_reset(void)
{
	memset(s_wram, 0, 0x10000);
	memset(s_vram, 0, sizeof(s_vram));
	memset(s_sram, 0, sizeof(s_sram));
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_spr, 0, sizeof(s_spr));
	memset(s_vregs, 0, sizeof(s_vregs));
	memset(s_xram, 0, sizeof(s_xram));
	memset(s_snd_ram, 0, sizeof(s_snd_ram));
	memset(s_zram, 0, sizeof(s_zram));
	memset(&b, 0, sizeof(b));
	gaelcrpt_reset(&s_crypt);
	oki_reset(&s_oki);
	if (s_cfg->snd == SND_KARNAK) {
		m6809_init(&s_m6809);
		m6809_map();
		m6809_reset(&s_m6809);
	} else if (s_cfg->snd == SND_XORW) {
		z80_init(&s_z80);
		z_setup(&s_z80);
	}
	if (s_cfg->snd != SND_OKI)
		rbx_ym_reset(0);
	m68k_bus_irq_reset();
	m68k_bus_set_line(6, 0);
	m68k_pulse_reset();
}

static void gaelco_exit(void);

static int gaelco_init(const rbx_game *g)
{
	s_cfg = NULL;
	for (int i = 0; i < N(s_cfgs); i++)
		if (!strcmp(g->machine, s_cfgs[i].machine))
			s_cfg = &s_cfgs[i];
	if (!s_cfg) {
		rbx_fail("%s: machine %s not supported", g->set, g->machine);
		return -1;
	}
	uint32_t gsize;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *gfx = rbx_region("gfx", &gsize);
	s_okirom = NULL;
	s_oki_size = 0;
	s_srom = NULL;
	s_srom_size = 0;
	if (s_cfg->snd != SND_XORW && !(s_okirom = rbx_region("oki", &s_oki_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_cfg->snd != SND_OKI && !(s_srom = rbx_region("audiocpu", &s_srom_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!s_rom || !gfx) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	{	// tilelayout8 (RGN_FRAC(1,4) planes; 16x16 tiles are four 8x8 ones: 4n TL, +1 BL, +2 TR, +3 BR)
		static uint32_t xo[8], yo[8];
		for (int i = 0; i < 8; i++) {
			xo[i] = (uint32_t)i;
			yo[i] = (uint32_t)(i * 8);
		}
		const uint32_t q = gsize / 4 * 8;
		const uint32_t po[4] = { 0, q, 2 * q, 3 * q };
		const rbx_gfx_layout l8 = { 8, 8, 4, po, xo, yo, 8 * 8 };
		if (rbx_gfx_decode(&s_gfx8, &l8, gfx, gsize / 4)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			gaelco_exit();
			return -1;
		}
		s_count16 = s_gfx8.count / 4;
	}
	s_wram = (uint16_t *)calloc(1, 0x10000);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_wram || !s_snap || rbx_video_setup(s_cfg->vis_w, VIS_H, 0x400)) {
		rbx_fail("%s: out of memory", g->set);
		gaelco_exit();
		return -1;
	}
	s_pri = (uint8_t *)calloc(1, (size_t)rbx_video.pitch * VIS_H);
	if (!s_pri) {
		rbx_fail("%s: out of memory", g->set);
		gaelco_exit();
		return -1;
	}
	build_draw_table();
	// sound
	uint32_t rate;
	if (s_cfg->snd != SND_XORW)
		oki_init(&s_oki, 1000000, 1, s_okirom, s_oki_size, 256);   // 1 MHz, pin 7 high, route 1.0
	else
		memset(&s_oki, 0, sizeof(s_oki));
	if (s_cfg->snd == SND_OKI) {
		s_oki.read = oki_bank_read;
		s_oki.user = NULL;
		rate = s_oki.rate;
	} else {
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM3812;
		yc.clock = 4000000;   // 8 MHz / 2 (bigkarnk), 4 MHz (xorwflat); route 1.0, IRQ not connected
		yc.gain[0] = 256;
		if (rbx_ym_init(0, &yc)) {
			rbx_fail("%s: out of memory", g->set);
			gaelco_exit();
			return -1;
		}
		rate = rbx_ym_rate(0);
	}
	s_mix_cap = (int)(rate / 40 + 64);
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rate)) {
		rbx_fail("%s: out of memory", g->set);
		gaelco_exit();
		return -1;
	}
	if (s_cfg->crypt >= 0)
		gaelcrpt_init(&s_crypt, s_cfg->crypt, 0x4228);
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	s_port_svc = rbx_port_find("SERVICE");
	// main CPU
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	const int crypt = s_cfg->crypt >= 0;
	m68k_bus_map(0, s_cfg->map == MAP_KARNAK ? 0x7ffff : 0xfffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x100000, 0x101fff, s_vram, sizeof(s_vram), 1, !crypt);
	m68k_bus_map(0x102000, 0x103fff, s_sram, sizeof(s_sram), 1, !crypt);
	m68k_bus_map(0x200000, 0x2007ff, s_pal, sizeof(s_pal), 1, 1);
	m68k_bus_map(0x440000, 0x440fff, s_spr, sizeof(s_spr), 1, 1);
	if (s_cfg->map == MAP_KARNAK)
		m68k_bus_map(0xff8000, 0xffffff, s_wram, 0x8000, 1, 1);
	else
		m68k_bus_map(0xff0000, 0xffffff, s_wram, 0x10000, 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	gaelco_reset();
	return 0;
}

static void gaelco_exit(void)
{
	if (s_cfg && s_cfg->snd != SND_OKI)
		rbx_ym_exit(0);
	rbx_gfx_free(&s_gfx8);
	free(s_snap);
	s_snap = NULL;
	free(s_wram);
	s_wram = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix);
	s_mix = NULL;
}

static void gaelco_frame(void)
{
	const uint32_t fmhz = s_cfg->frame_mhz;
	rbx_audio.frame_mhz = fmhz;
	int n = 0;
	const uint32_t ym_rate = s_cfg->snd != SND_OKI ? rbx_ym_rate(0) : 0;
	for (int line = 0; line < LINES; line++) {
		if (line == VBL_LINE) {   // irq6_line_assert at vblank
			vblank_capture();
			m68k_bus_set_line(6, 1);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, s_cfg->cpu_clock, fmhz, LINES));
		if (s_cfg->snd == SND_OKI) {
			int k = rbx_line_cycles(&b.oki_frac, s_oki.rate, fmhz, LINES);
			for (; k > 0 && n < s_mix_cap; k--)
				s_mix[n++] = oki_sample(&s_oki);
			continue;
		}
		if (s_cfg->snd == SND_KARNAK) {   // 6809E at 2 MHz
			b.snd_target += rbx_line_cycles(&b.snd_frac, 2000000, fmhz, LINES);
			m6809_run_until(&s_m6809, b.snd_target);
		} else {   // Z80 at 4 MHz, INT from the latch
			const int zc = rbx_line_cycles(&b.snd_frac, 4000000, fmhz, LINES);
			z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &b.zline, 0);
		}
		const int yc = rbx_line_cycles(&b.ym_frac, 4000000, fmhz, LINES);
		const int n0 = n;
		n += rbx_ym_advance(0, (uint32_t)yc, s_mix + n, s_mix_cap - n);
		if (n > s_mix_cap)
			n = s_mix_cap;
		if (s_cfg->snd == SND_KARNAK)
			for (int i = n0; i < n; i++) {   // the OKI held between its samples
				b.oki_frac += s_oki.rate;
				while (b.oki_frac >= ym_rate) {
					b.oki_frac -= ym_rate;
					b.oki_cur = oki_sample(&s_oki);
				}
				s_mix[i] += b.oki_cur;
			}
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	b.frame++;
}

static int gaelco_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	z80 z = s_z80;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "wram", s_wram, 0x10000);
	rc |= rbx_state_io(ctx, "vram", s_vram, sizeof(s_vram));
	rc |= rbx_state_io(ctx, "sram", s_sram, sizeof(s_sram));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "spr", s_spr, sizeof(s_spr));
	rc |= rbx_state_io(ctx, "vregs", s_vregs, sizeof(s_vregs));
	rc |= rbx_state_io(ctx, "xram", s_xram, sizeof(s_xram));
	rc |= rbx_state_io(ctx, "gael", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "crypt", &s_crypt, sizeof(s_crypt));
	rc |= rbx_state_io(ctx, "oki", &s_oki.v, sizeof(s_oki.v));
	rc |= rbx_state_io(ctx, "okicmd", &s_oki.command, sizeof(s_oki.command));
	if (s_cfg->snd == SND_KARNAK) {
		rc |= rbx_state_io(ctx, "m6809", &s_m6809, M6809_STATE_SIZE);
		rc |= rbx_state_io(ctx, "sndram", s_snd_ram, sizeof(s_snd_ram));
	} else if (s_cfg->snd == SND_XORW) {
		rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
		rc |= rbx_state_io(ctx, "zram", s_zram, sizeof(s_zram));
	}
	if (s_cfg->snd != SND_OKI)
		rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		if (s_cfg->snd == SND_XORW) {
			z_setup(&z);
			s_z80 = z;
		}
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int gaelco_save(void *ctx) { return gaelco_state(ctx, 0); }
static int gaelco_load(void *ctx) { return gaelco_state(ctx, 1); }
static int gaelco_supported(const char *machine)
{
	for (int i = 0; i < N(s_cfgs); i++)
		if (!strcmp(machine, s_cfgs[i].machine))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_gaelco = { "Gaelco", gaelco_init, gaelco_exit, gaelco_reset, gaelco_frame, gaelco_save,
                                    gaelco_load, gaelco_supported, gaelco_render, NULL };
