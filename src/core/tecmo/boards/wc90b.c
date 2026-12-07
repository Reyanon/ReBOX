/*  The World Cup '90 bootlegs (Euro League, Worldcup '90 hack, the Gaelco Modular System Euro League). Ported from
    MAME 0.289 src/mame/tecmo/wc90b.cpp (BSD-3-Clause, copyright-holders: Ernesto Corvi).
    Two Z80 at 7.16 MHz (eurogael 8 MHz; both IRQ 0 asserted at vblank, acknowledged by the program), one for the
    tilemaps and inputs, one for the sprites and palette, with shared RAM and 2 KB ROM banks. Sound: a Z80 at 5 MHz
    (its IRQ from the sound latch, an NMI every second MSM5205 sample) with two YM2203 and an MSM5205 (4 kHz, a byte
    gives two nibbles). Video: two 1024 x 512 tilemaps of 16x16x4 and a 512 x 256 text layer of 8x8x4, 16x16x4
    sprites in two priorities; 256 x 224 at 60 Hz; xBGR 444 palette RAM (eurogael xBRG 444).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/msm5205.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224
#define VIS_W 256
#define SND_CLOCK 5000000

static int s_euro;
static uint32_t s_main_clock, s_ym_clock;
static uint8_t *s_rom, *s_srom, *s_zrom;
static uint32_t s_rom_size, s_srom_size, s_zrom_size;
static rbx_gfx s_gchar, s_gtile, s_gspr;
static int s_port[4];
static z80 s_main, s_sub, s_snd;
static msm5205_t s_msm;
static const uint8_t *s_mmap[256], *s_smap[256], *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct {
	uint8_t ram[0x2000], fg[0x1000], bg[0x1000], tx[0x1000], bgscroll[0x1000], shared[0x400];
	uint8_t sram[0x1000], spr[0x800], sram2[0x800], pal[0x800];
	uint8_t zram[0x800];
	uint8_t scrollx[2], scrolly[2], scroll_x_lo;
	uint8_t bank, sbank, zbank, latch, msm_next, toggle;
	int main_irq, sub_irq, snd_irq, snd_nmi;
	uint64_t main_frac, sub_frac, snd_frac, ym_frac;
	uint32_t msm_acc;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t fg[0x1000], bg[0x1000], tx[0x1000], spr[0x800], pal[0x800];
	int fsx, fsy, bsx, bsy, tsx, tsy;
} *s_snap;

static uint8_t z_in(z80 *z, uint8_t port) { (void)z; (void)port; return 0xff; }
static void z_out(z80 *z, uint8_t port, uint8_t v) { (void)z; (void)port; (void)v; }

// ---- banks ----
static void map_banks(void)
{
	for (int p = 0; p < 8; p++) {
		const uint32_t mo = 0x10000 + (uint32_t)t->bank * 0x800 + (uint32_t)p * 256;
		const uint32_t so = 0x10000 + (uint32_t)t->sbank * 0x800 + (uint32_t)p * 256;
		s_mmap[0xf0 + p] = mo + 256 <= s_rom_size ? s_rom + mo : NULL;
		s_smap[0xf0 + p] = so + 256 <= s_srom_size ? s_srom + so : NULL;
	}
	for (int p = 0; p < 0x40; p++) {
		const uint32_t zo = 0x8000 + (uint32_t)t->zbank * 0x4000 + (uint32_t)p * 256;
		s_zmap[0x80 + p] = zo + 256 <= s_zrom_size ? s_zrom + zo : NULL;
	}
}

static uint8_t rom_at(const uint8_t *rom, uint32_t size, uint32_t o) { return o < size ? rom[o] : 0xff; }

// ---- the main CPU ----
static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return rom_at(s_rom, s_rom_size, a);
	if (a < 0xa000) return t->ram[a - 0x8000];
	if (a < 0xb000) return t->fg[a - 0xa000];
	if (a < 0xc000) return 0;
	if (a < 0xd000) return t->bg[a - 0xc000];
	if (a < 0xe000) return s_euro ? t->bgscroll[a - 0xd000] : 0;
	if (a < 0xf000) return t->tx[a - 0xe000];
	if (a < 0xf800) return rom_at(s_rom, s_rom_size, 0x10000 + (uint32_t)t->bank * 0x800 + (a - 0xf000));
	if (a < 0xfc00) return t->shared[a - 0xf800];
	switch (a) {
	case 0xfd00: return (uint8_t)rbx_port_read(s_port[0]);
	case 0xfd02: return (uint8_t)rbx_port_read(s_port[1]);
	case 0xfd06: return (uint8_t)rbx_port_read(s_port[2]);
	case 0xfd08: return (uint8_t)rbx_port_read(s_port[3]);
	case 0xfd0c:
		if (!s_euro) {   // (master_irq_ack_r)
			t->main_irq = 0;
			return 0xff;
		}
		break;
	}
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xa000) { t->ram[a - 0x8000] = v; return; }
	if (a < 0xb000) { t->fg[a - 0xa000] = v; return; }
	if (a < 0xc000) return;
	if (a < 0xd000) { t->bg[a - 0xc000] = v; return; }
	if (a < 0xe000) { if (s_euro) t->bgscroll[a - 0xd000] = v; return; }
	if (a < 0xf000) { t->tx[a - 0xe000] = v; return; }
	if (a < 0xf800) return;
	if (a < 0xfc00) { t->shared[a - 0xf800] = v; return; }
	if (a == 0xfc00) {
		t->bank = v >> 3;
		map_banks();
		return;
	}
	if (s_euro) {
		if (a == 0xfd0c)
			t->main_irq = 0;
		else if (a == 0xfd0e) {
			t->latch = v;
			t->snd_irq = 1;
		}
		return;
	}
	switch (a) {
	case 0xfd00: t->latch = v; t->snd_irq = 1; break;
	case 0xfd04: t->scrolly[0] = v; break;
	case 0xfd06: t->scrollx[0] = v; break;
	case 0xfd08: t->scrolly[1] = v; break;
	case 0xfd0a: t->scrollx[1] = v; break;
	case 0xfd0e: t->scroll_x_lo = v; break;
	}
}

// ---- the sub CPU ----
static uint8_t sub_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return rom_at(s_srom, s_srom_size, a);
	if (a < 0xd000) return t->sram[a - 0xc000];
	if (a < 0xd800) return t->spr[a - 0xd000];
	if (a < 0xe000) return t->sram2[a - 0xd800];
	if (a < 0xe800) return t->pal[a - 0xe000];
	if (a < 0xf000) return rom_at(s_srom, s_srom_size, a);
	if (a < 0xf800) return rom_at(s_srom, s_srom_size, 0x10000 + (uint32_t)t->sbank * 0x800 + (a - 0xf000));
	if (a < 0xfc00) return t->shared[a - 0xf800];
	return 0;
}
static void sub_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xd000) { t->sram[a - 0xc000] = v; return; }
	if (a < 0xd800) { t->spr[a - 0xd000] = v; return; }
	if (a < 0xe000) { t->sram2[a - 0xd800] = v; return; }
	if (a < 0xe800) { t->pal[a - 0xe000] = v; return; }
	if (a < 0xf800) return;
	if (a < 0xfc00) { t->shared[a - 0xf800] = v; return; }
	if (a == 0xfc00) {
		t->sbank = v >> 3;
		map_banks();
	} else if (a == 0xfd0c)
		t->sub_irq = 0;   // (slave_irq_ack_w)
}

// ---- sound ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return rom_at(s_zrom, s_zrom_size, a);
	if (a < 0xc000) return rom_at(s_zrom, s_zrom_size, 0x8000 + (uint32_t)t->zbank * 0x4000 + (a - 0x8000));
	if (a == 0xe800 || a == 0xe801) return rbx_ym_read(0, a & 1);
	if (a == 0xec00 || a == 0xec01) return rbx_ym_read(1, a & 1);
	if (a >= 0xf000 && a < 0xf800) return t->zram[a - 0xf000];
	if (a == 0xf800) {
		t->snd_irq = 0;   // (the latch read clears its pending line)
		return t->latch;
	}
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a == 0xe000) {   // adpcm_control_w
		t->zbank = v & 1;
		map_banks();
		msm5205_reset_w(&s_msm, (v & 0x08) != 0);
	} else if (a == 0xe400)
		t->msm_next = v;
	else if (a == 0xe800 || a == 0xe801)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0xec00 || a == 0xec01)
		rbx_ym_write(1, a & 1, v);
	else if (a >= 0xf000 && a < 0xf800)
		t->zram[a - 0xf000] = v;
}

static void msm_vck(void)   // adpcm_int
{
	t->toggle ^= 1;
	if (t->toggle) {
		msm5205_data_w(&s_msm, (uint8_t)((t->msm_next & 0xf0) >> 4));
		t->snd_nmi = 1;
	} else
		msm5205_data_w(&s_msm, (uint8_t)(t->msm_next & 0x0f));
}

static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = z_in;
	z->port_out = z_out;
	z->read_map = map;
}

// ---- video ----
static void draw_tiles(const uint8_t *vram, const rbx_gfx *g, int big, uint32_t codeadd, uint32_t cbase, int sx, int sy,
                       int opaque)
{
	const int ts = big ? 16 : 8, tsh = big ? 4 : 3;
	const int wmask = (64 << tsh) - 1, hmask = (32 << tsh) - 1;
	for (int y = VIS_Y0; y < VIS_Y0 + VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		const int ty = (y + sy) & hmask;
		const int rowi = (ty >> tsh) * 64;
		for (int x = 0; x < VIS_W;) {
			const int tx = (x + sx) & wmask;
			const int idx = rowi + (tx >> tsh);
			const uint8_t attr = vram[idx], tile = vram[idx + 0x800];
			uint32_t code;
			uint32_t pb;
			if (big) {
				code = ((uint32_t)((attr & 3) + ((attr >> 1) & 4)) << 8 | tile) | codeadd;
				pb = cbase + (uint32_t)(attr >> 4) * 16;
			} else {
				code = tile + ((uint32_t)(attr & 7) << 8);
				pb = cbase + (uint32_t)(attr >> 4) * 16;
			}
			code = rbx_wrap(code, g->count);
			const uint8_t *row = g->pix + code * (uint32_t)(ts * ts) + (ty & (ts - 1)) * ts;
			int fx = tx & (ts - 1), n = ts - fx;
			if (n > VIS_W - x)
				n = VIS_W - x;
			for (int i = 0; i < n; i++) {
				const uint8_t p = row[fx + i];
				if (opaque || p != 15)
					d[x + i] = (uint16_t)(pb + p);
			}
			x += n;
		}
	}
}

static void spr_draw(uint32_t code, uint32_t pb, int fx, int fy, int sx, int sy)
{
	const uint8_t *src = s_gspr.pix + rbx_wrap(code, s_gspr.count) * 256;
	for (int r = 0; r < 16; r++) {
		const int y = sy + r;
		if (y < VIS_Y0 || y >= VIS_Y0 + VIS_H)
			continue;
		const uint8_t *s = src + (fy ? 15 - r : r) * 16;
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		for (int c = 0; c < 16; c++) {
			const int x = sx + c;
			if (x < 0 || x >= VIS_W)
				continue;
			const uint8_t p = s[fx ? 15 - c : c];
			if (p != 15)
				d[x] = (uint16_t)(pb + p);
		}
	}
}

static void draw_sprites(int priority)
{
	const uint8_t *sp = s_snap->spr;
	if (!s_euro) {
		for (int o = 0x800 - 8; o >= 0; o -= 8) {
			if ((~(sp[o + 3] >> 7) & 1) != priority)
				continue;
			const int tilelow = sp[o];
			const uint32_t code = (uint32_t)((sp[o + 3] & 0x3f) << 6) + (uint32_t)((tilelow & 0xfc) >> 2);
			int sx = sp[o + 2];
			if (!(sp[o + 3] & 0x40))
				sx -= 0x100;
			spr_draw(code, (uint32_t)(sp[o + 4] >> 4) * 16, tilelow & 1, tilelow & 2, sx, 240 - sp[o + 1]);
		}
		return;
	}
	for (int o = 0x200 - 4; o >= 4; o -= 4) {
		if (((sp[o + 3] >> 4) & 1) != priority)
			continue;
		const int attr = (sp[o + 3] & 0xf0) >> 4;
		const uint32_t code = (uint32_t)((sp[o + 3] & 0x0f) << 8) + sp[o];
		int sx = sp[o + 2];
		if (!(attr & 2))
			sx -= 0x100;
		spr_draw(code, (uint32_t)((sp[o + 0x200] & 7) | 8) * 16, attr & 4, attr & 8, sx, 240 - sp[o + 1]);
	}
}

static void wc_render(void)
{
	for (int i = 0; i < 1024; i++) {   // (big endian 16-bit words)
		const uint32_t w = (uint32_t)(s_snap->pal[i * 2] << 8 | s_snap->pal[i * 2 + 1]);
		uint32_t r, g, bl;
		if (s_euro) {   // xBRG_444
			r = (w >> 4) & 15; g = w & 15; bl = (w >> 8) & 15;
		} else {        // xBGR_444
			r = w & 15; g = (w >> 4) & 15; bl = (w >> 8) & 15;
		}
		rbx_video.palette[i] = r * 17 << 16 | g * 17 << 8 | bl * 17;
	}
	draw_tiles(s_snap->bg, &s_gtile, 1, 0x800, 0x200 + 0x10 * 16, s_snap->bsx, s_snap->bsy, 1);
	draw_sprites(1);
	draw_tiles(s_snap->fg, &s_gtile, 1, 0, 0x200, s_snap->fsx, s_snap->fsy, 0);
	draw_tiles(s_snap->tx, &s_gchar, 0, 0, 0x100, s_snap->tsx, s_snap->tsy, 0);
	draw_sprites(0);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, t->fg, sizeof(t->fg));
	memcpy(s_snap->bg, t->bg, sizeof(t->bg));
	memcpy(s_snap->tx, t->tx, sizeof(t->tx));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->pal, t->pal, sizeof(t->pal));
	if (!s_euro) {
		s_snap->bsx = 8 * (t->scrollx[1] & 0x7f) + 256 - 4 + (t->scroll_x_lo & 0x07);
		s_snap->bsy = t->scrolly[1] + 1 + ((t->scrollx[1] & 0x80) ? 256 : 0);
		s_snap->fsx = 8 * (t->scrollx[0] & 0x7f) + 256 - 6 + ((t->scroll_x_lo & 0x38) >> 3);
		s_snap->fsy = t->scrolly[0] + 1 + ((t->scrollx[0] & 0x80) ? 256 : 0);
		s_snap->tsx = s_snap->tsy = 0;
	} else {
		s_snap->fsx = (t->fg[0xffc] | t->fg[0xffd] << 8) + 33;
		s_snap->fsy = (t->fg[0xffe] | t->fg[0xfff] << 8) + 1;
		s_snap->bsx = (t->bgscroll[0xf00] | t->bgscroll[0xf01] << 8) + 33;
		s_snap->bsy = (t->bgscroll[0xf02] | t->bgscroll[0xf03] << 8) + 1;
		s_snap->tsx = (t->tx[0xffc] | t->tx[0xffd] << 8) + 33;
		s_snap->tsy = (t->tx[0xffe] | t->tx[0xfff] << 8) + 1;
	}
	rbx_video_frame_done();
}

// ---- init / frame ----
static void wc_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	map_banks();
	z_setup(&s_main, main_read, main_write, s_mmap);
	z_setup(&s_sub, sub_read, sub_write, s_smap);
	z_setup(&s_snd, snd_read, snd_write, s_zmap);
	msm5205_reset(&s_msm);
	rbx_ym_reset(0);
	rbx_ym_reset(1);
	s_mix_n = 0;
}

static void wc_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	rbx_ym_exit(1);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gchar);
	rbx_gfx_free(&s_gtile);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int wc_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_euro = !strcmp(g->machine, "eurogael");
	s_main_clock = s_euro ? 8000000 : 14318181 / 2;
	s_ym_clock = s_euro ? 4000000 : 1250000;
	uint32_t s1 = 0, s2 = 0, s3 = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("sub", &s_srom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *chars = rbx_region("chargfx", &s1), *tiles = rbx_region("tilegfx", &s2), *spr = rbx_region("spritegfx", &s3);
	if (!s_rom || !s_srom || !s_zrom || !chars || !tiles || !spr || s2 != 0x80000) {
		rbx_fail("%s: ROM regions missing", g->set);
		wc_exit();
		return -1;
	}
	{	// init_wc90b: the tile ROM reorganized (bitswap<19>)
		uint8_t *buf = (uint8_t *)malloc(s2);
		if (!buf) {
			rbx_fail("%s: out of memory", g->set);
			wc_exit();
			return -1;
		}
		for (uint32_t i = 0; i < s2; i++) {
			const uint32_t j = (i & 0x7e007) | ((i >> 3) & 0xff) << 5 | ((i >> 11) & 3) << 3;
			buf[j] = tiles[i];
		}
		memcpy(tiles, buf, s2);
		free(buf);
	}
	{	// charlayout (8x8, RGN_FRAC(1,4) planes), spritelayout (16x16, RGN_FRAC(1,4) planes)
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		static const uint32_t x16[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 128, 129, 130, 131, 132, 133, 134, 135 };
		static const uint32_t y16[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120 };
		const uint32_t q1 = s1 / 4 * 8, q2 = s2 / 4 * 8, q3 = s3 / 4 * 8;
		const uint32_t p1[4] = { 0, q1, 2 * q1, 3 * q1 }, p2[4] = { 0, q2, 2 * q2, 3 * q2 };
		const uint32_t p3[4] = { 0, q3, 2 * q3, 3 * q3 };
		const rbx_gfx_layout lc = { 8, 8, 4, p1, x8, y8, 64 };
		const rbx_gfx_layout lt = { 16, 16, 4, p2, x16, y16, 256 }, ls = { 16, 16, 4, p3, x16, y16, 256 };
		if (rbx_gfx_decode(&s_gchar, &lc, chars, s1 / 4) || rbx_gfx_decode(&s_gtile, &lt, tiles, s2 / 4) ||
		    rbx_gfx_decode(&s_gspr, &ls, spr, s3 / 4)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			wc_exit();
			return -1;
		}
	}
	s_snap = calloc(1, sizeof(*s_snap));
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = s_ym_clock;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 102;   // (0.40)
	if (!s_snap || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1) || rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1)) {
		rbx_fail("%s: out of memory", g->set);
		wc_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 1024)) {
		rbx_fail("%s: out of memory", g->set);
		wc_exit();
		return -1;
	}
	msm5205_init(&s_msm, 384000, MSM5205_S96_4B, msm_vck);
	memset(s_mmap, 0, sizeof(s_mmap));
	memset(s_smap, 0, sizeof(s_smap));
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x80; p++) {
		if ((uint32_t)p * 256 + 256 <= s_rom_size)
			s_mmap[p] = s_rom + p * 256;
		if ((uint32_t)p * 256 + 256 <= s_zrom_size)
			s_zmap[p] = s_zrom + p * 256;
	}
	for (int p = 0; p < 0xc0; p++)
		if ((uint32_t)p * 256 + 256 <= s_srom_size)
			s_smap[p] = s_srom + p * 256;
	for (int p = 0xe8; p < 0xf0; p++)
		if ((uint32_t)p * 256 + 256 <= s_srom_size)
			s_smap[p] = s_srom + p * 256;
	static const char *const names[4] = { "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	wc_reset();
	return 0;
}

static void wc_frame(void)
{
	static int32_t tmp[1024];
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint32_t yr = rbx_ym_rate(0);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y0 + VIS_H) {
			vblank_capture();
			s_main.int_data = 0xff;
			s_sub.int_data = 0xff;
			t->main_irq = 1;   // (irq0_line_assert)
			t->sub_irq = 1;
		}
		z80_run(&s_main, s_main.cyc + (unsigned long)rbx_line_cycles(&t->main_frac, s_main_clock, FRAME_MHZ, LINES), &t->main_irq, 0);
		z80_run(&s_sub, s_sub.cyc + (unsigned long)rbx_line_cycles(&t->sub_frac, s_main_clock, FRAME_MHZ, LINES), &t->sub_irq, 0);
		if (t->snd_nmi) {
			t->snd_nmi = 0;
			z80_gen_nmi(&s_snd);
		}
		s_snd.int_data = 0xff;
		z80_run(&s_snd, s_snd.cyc + (unsigned long)rbx_line_cycles(&t->snd_frac, SND_CLOCK, FRAME_MHZ, LINES), &t->snd_irq, 1);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ym_frac, s_ym_clock, FRAME_MHZ, LINES);
		const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		rbx_ym_advance(1, clocks, tmp, 1024);
		for (int i = 0; i < n; i++) {   // (MSM5205 0.20)
			t->msm_acc += s_msm.clock;
			const uint32_t k = t->msm_acc / yr;
			t->msm_acc -= k * yr;
			msm5205_advance(&s_msm, k);
			s_mix[s_mix_n + i] += msm5205_output(&s_msm) * 51 / 256;
		}
		s_mix_n += n;
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	rbx_ym_async_take(1, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map)
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = z_in;
		c.port_out = z_out;
		c.userdata = NULL;
		c.read_map = map;
		*z = c;
	}
	return rc;
}

static int wc_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "wc90b", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "wc_main", &s_main, load, main_read, main_write, s_mmap);
	rc |= z_state(ctx, "wc_sub", &s_sub, load, sub_read, sub_write, s_smap);
	rc |= z_state(ctx, "wc_snd", &s_snd, load, snd_read, snd_write, s_zmap);
	rc |= rbx_state_io(ctx, "wc_msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= rbx_ym_state(1, ctx, load);
	if (!rc && load)
		map_banks();
	return rc ? -1 : 0;
}

static int wc_save(void *ctx) { return wc_state(ctx, 0); }
static int wc_load(void *ctx) { return wc_state(ctx, 1); }
static int wc_supported(const char *machine) { return !strcmp(machine, "wc90b") || !strcmp(machine, "eurogael"); }

const rbx_driver rbx_drv_wc90b = { "Tecmo World Cup '90 bootleg", wc_init, wc_exit, wc_reset, wc_frame, wc_save, wc_load,
                                   wc_supported, wc_render, NULL };
