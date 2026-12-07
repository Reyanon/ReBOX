/*  Under Fire and Chase Bombers, ported from MAME src/mame/taito/undrfire.cpp and undrfire_v.cpp (BSD-3-Clause,
    copyright-holders: Bryan McPhail, David Graves).
    68EC020 20 MHz (Musashi), TC0510NIO I/O, EEPROM 93C46, TC0480SCP tilemaps, TC0620SCC 6bpp tilemaps
    (video/tc0100scn.c tc0620scc_init), 5bpp zoomed 16x16 sprite chunks built into 32x32 / 64x64 sprites through the
    sprite map ROM; sound: Taito EN board (machine/taito_en.c).
    Under Fire: light guns read as 16-bit positions at 0xf00000 (MAME GUNX / GUNY << 6), a frame counter bit on the
    TC0510NIO. Chase Bombers: a 68000 sub CPU (contexts switched each scanline) with shared RAM, ADC0809 steering,
    TC0360PRI layer / sprite priorities (MAME screen_update_cbombers), 17-bit sprite codes (spritemaphi).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/eeprom93c46.h"
#include "../../machine/adc0808.h"
#include "../machine/taito_en.h"
#include "../video/tc0480scp.h"
#include "../video/tc0100scn.h"
#include "../../video/zoomgfx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define RATE_MHZ 60000
#define SCREEN_W 320
#define VIS_Y0 24
#define VIS_Y1 255
#define VIS_H (VIS_Y1 - VIS_Y0 + 1)
#define MAX_SPR 0x4000

static uint8_t *s_rom, *s_sub_rom;
static uint32_t s_rom_size, s_sub_rom_size;
static const uint16_t *s_sprmap;   // (little-endian words: ROM_REGION16_LE)
static const uint8_t *s_sprmaphi;  // (cbombers: bits 16+ of the codes)
static uint32_t s_sprmap_words, s_sprmaphi_size;
static struct {
	uint8_t ram[0x20000];       // 0x200000-0x21ffff
	uint8_t pal[0x10000];       // 0xa00000-0xa0ffff
	uint8_t shared[0x10000];    // cbombers: 0xe00000 (A) / 0x800000 (B)
	uint8_t sub_ram[0x10000];   // cbombers: B 0x400000-0x40ffff
	uint8_t misc[0x1000];       // undrfire 0xb00000-0xb003ff, cbombers 0xc00000-0xc00007
	uint16_t spr[0x2000];       // 0x300000-0x303fff
} *s_m;
static uint8_t s_nio[8], s_pri[16];
static tc0480scp_t *s_scp, *s_snap_scp;
static tc0100scn_t *s_scc, *s_snap_scc;
static zoomgfx_t s_gfx;
static eeprom93c46_t s_eeprom;
static char s_nv_path[512];
static adc0808_t s_adc;
static int s_port[8], s_port_gun[4], s_port_steer;
static int s_cbombers, s_frame_counter;
static uint64_t s_frac[2], s_adc_frac;
static int s_debt[2];
static int s_sub_reset;
static m68k_bus_t s_bus1;
static uint8_t s_ctx[2][1024];
static int s_cur;
static struct {
	uint16_t spr[0x2000];
	uint8_t pal[0x10000];
	uint8_t pri[16];
} *s_snap;
static uint8_t *s_pribuf;

typedef struct { uint32_t code, color; int flipx, flipy, x, y, zx, zy; uint32_t primask; } tempsprite_t;
static tempsprite_t *s_list;

// ---- two CPUs (cbombers) ----
static void cpu_switch(int n)
{
	if (n == s_cur)
		return;
	m68k_get_context(s_ctx[s_cur]);
	m68k_set_context(s_ctx[n]);
	m68k_bus_select(n ? &s_bus1 : NULL);
	s_cur = n;
	m68k_bus_update_irq();
}

static void cpu_hold(int n, int level)
{
	m68k_bus_t *b = n ? &s_bus1 : &m68k_bus;
	b->irq_pending |= 1u << level;
	if (n == s_cur)
		m68k_bus_update_irq();
}

static void cpu_line(int n, int level, int state)
{
	m68k_bus_t *b = n ? &s_bus1 : &m68k_bus;
	if (state)
		b->irq_asserted |= 1u << level;
	else
		b->irq_asserted &= ~(1u << level);
	if (n == s_cur)
		m68k_bus_update_irq();
}

// ---- TC0510NIO: 0-2 INPUTS0-2, 3 EEPROM DO (bit 7) | frame counter (bit 0), 7 SYSTEM ----
static uint8_t nio_read(int o)
{
	switch (o) {
	case 0: case 1: case 2: case 7: return (uint8_t)rbx_port_read(s_port[o]);
	case 3: return (uint8_t)(eeprom_do(&s_eeprom) << 7 | s_frame_counter);
	case 4: return s_nio[4];
	}
	return 0xff;
}

static void nio_write(int o, uint8_t v)
{
	s_nio[o & 7] = v;
	if (o == 3)
		eeprom_write_lines(&s_eeprom, (v >> 4) & 1, (v >> 5) & 1, (v >> 6) & 1);
}

// undrfire_lightgun_r: x, y = GUNX / GUNY << 6 as ((x << 24) & 0xff000000) | ((x << 8) & 0xff0000) | ((y << 8) & 0xff00)
// | ((y >> 8) & 0xff)
static uint32_t lightgun_r(int p)
{
	uint32_t x = (rbx_port_read(s_port_gun[p * 2]) & 0xff) << 6, y = (rbx_port_read(s_port_gun[p * 2 + 1]) & 0xff) << 6;
	return ((x << 24) & 0xff000000u) | ((x << 8) & 0xff0000u) | ((y << 8) & 0xff00u) | ((y >> 8) & 0xffu);
}

static void cpua_ctrl_w(uint32_t data)   // cbombers: lamps, vibration, bit 12 CPU B reset
{
	int hold = !(data & 0x1000);
	if (s_sub_reset && !hold) {
		cpu_switch(1);
		m68k_pulse_reset();
		cpu_switch(0);
	}
	s_sub_reset = hold;
}

static uint8_t dev_read8(uint32_t a)
{
	if (a >= 0x500000 && a <= 0x500007) return nio_read((int)(a & 7));
	if (!s_cbombers) {
		if (a >= 0xf00000 && a <= 0xf00007) return (uint8_t)(lightgun_r((int)((a >> 2) & 1)) >> (8 * (3 - (a & 3))));
	} else {
		if (a >= 0x600000 && a <= 0x600007) {
			uint8_t v = adc0808_data_r(&s_adc);
			cpu_line(0, 5, 0);
			return v;
		}
		if (a >= 0xb00000 && a <= 0xb0000f) return s_pri[a & 15];
	}
	return 0;
}

static void dev_write8(uint32_t a, uint8_t v)
{
	if (a >= 0x500000 && a <= 0x500007) { nio_write((int)(a & 7), v); return; }
	if (s_cbombers) {
		if (a >= 0x600000 && a <= 0x600007) { adc0808_start(&s_adc, (int)(a & 7)); return; }
		if (a >= 0xb00000 && a <= 0xb0000f) { s_pri[a & 15] = v; return; }
	}
	// undrfire 0x400002 motor / lamps, 0xd00000 rotate control
}

static uint16_t a_read16(uint32_t a)
{
	if (a >= 0x830000 && a <= 0x83002f) return tc0480scp_ctrl_r(s_scp, (int)((a - 0x830000) >> 1));
	if (a >= 0x920000 && a <= 0x92000f) return tc0100scn_ctrl_r(s_scc, (int)((a - 0x920000) >> 1));
	return (uint16_t)(dev_read8(a) << 8 | dev_read8(a + 1));
}

static uint8_t a_read8(uint32_t a)
{
	if ((a >= 0x830000 && a <= 0x83002f) || (a >= 0x920000 && a <= 0x92000f)) {
		uint16_t v = a_read16(a & ~1u);
		return (uint8_t)((a & 1) ? v : v >> 8);
	}
	return dev_read8(a);
}

static void a_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x830000 && a <= 0x83002f) { tc0480scp_ctrl_w(s_scp, (int)((a - 0x830000) >> 1), v, mask); return; }
	if (a >= 0x920000 && a <= 0x92000f) { tc0100scn_ctrl_w(s_scc, (int)((a - 0x920000) >> 1), v, mask); return; }
	if (a >= 0x700000 && a <= 0x7007ff) { ten_dpram_w((a - 0x700000) & ~1u, v, mask); return; }
	if (s_cbombers && (a & ~3u) == 0x400000) {   // (a 16-bit write: the other word's bits 0)
		cpua_ctrl_w((a & 2) ? v : (uint32_t)v << 16);
		return;
	}
	if (mask & 0xff00) dev_write8(a, (uint8_t)(v >> 8));
	if (mask & 0x00ff) dev_write8(a + 1, (uint8_t)v);
}

static void a_write16(uint32_t a, uint16_t v) { a_write16m(a, v, 0xffff); }
static void a_write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		a_write16m(a & ~1u, v, 0x00ff);
	else
		a_write16m(a, (uint16_t)(v << 8), 0xff00);
}

static void a_write32(uint32_t a, uint32_t v)
{
	if (s_cbombers && a == 0x400000) {   // (one access: cbombers_cpua_ctrl_w)
		cpua_ctrl_w(v);
		return;
	}
	a_write16(a, (uint16_t)(v >> 16));
	a_write16(a + 2, (uint16_t)v);
}

// ---- CPU B (cbombers): only mapped memory ----
static uint16_t b_read16(uint32_t a) { (void)a; return 0; }
static uint8_t b_read8(uint32_t a) { (void)a; return 0; }
static void b_write16(uint32_t a, uint16_t v) { (void)a; (void)v; }
static void b_write8(uint32_t a, uint8_t v) { (void)a; (void)v; }

// ---- video (MAME undrfire_v.cpp) ----
static void draw_sprites(uint16_t *bm, int pitch, const uint32_t *primasks, const uint8_t *pritable, int x_offs, int y_offs)
{
	const uint16_t *sp = s_snap->spr;
	tempsprite_t *s = s_list;
	for (int offs = 0x1000 - 4; offs >= 0; offs -= 4) {
		uint32_t data = (uint32_t)sp[offs * 2] << 16 | sp[offs * 2 + 1];
		int flipx = (data & 0x00800000) >> 23;
		int zoomx = (data & 0x007f0000) >> 16;
		const uint32_t tilenum = data & (s_cbombers ? 0x0000ffff : 0x00007fff);
		data = (uint32_t)sp[(offs + 2) * 2] << 16 | sp[(offs + 2) * 2 + 1];
		const int priority = (data & 0x000c0000) >> 18;
		uint32_t color = (data & 0x0003fc00) >> 10;
		int x = data & 0x000003ff;
		data = (uint32_t)sp[(offs + 3) * 2] << 16 | sp[(offs + 3) * 2 + 1];
		const int dblsize = (data & 0x00040000) >> 18;
		int flipy = (data & 0x00020000) >> 17;
		int zoomy = (data & 0x0001fc00) >> 10;
		int y = data & 0x000003ff;
		if (!s_cbombers) {
			color |= 0x100 + (priority << 6);   // priority bits select color bank
			color /= 2;                          // as sprites are 5bpp
			flipy = !flipy;
			y = -y & 0x3ff;
			if (!tilenum)
				continue;
			flipy = !flipy;
		} else {
			color |= priority << 6;
			color /= 2;
			flipy = !flipy;
			if (!tilenum)
				continue;
		}
		zoomx += 1;
		zoomy += 1;
		y += y_offs;
		if (x > 0x340) x -= 0x400;
		if (y > 0x340) y -= 0x400;
		x -= x_offs;
		const int dimension = dblsize * 2 + 2;
		const int total_chunks = (dblsize * 3 + 1) << 2;
		const uint32_t map_offset = tilenum << 2;
		for (int chunk = 0; chunk < total_chunks; chunk++) {
			const int j = chunk / dimension, k = chunk % dimension;
			const int px = flipx ? dimension - 1 - k : k;
			const int py = flipy ? dimension - 1 - j : j;
			const uint32_t mo = map_offset + (uint32_t)px + ((uint32_t)py << (dblsize + 1));
			uint32_t code = mo < s_sprmap_words ? s_sprmap[mo] : 0xffff;
			if (s_cbombers)
				code |= (uint32_t)(mo < s_sprmaphi_size ? s_sprmaphi[mo] : 0) << 16;
			else if (code == 0xffff)
				continue;
			const int curx = x + ((k * zoomx) / dimension);
			const int cury = y + ((j * zoomy) / dimension);
			const int zx = x + (((k + 1) * zoomx) / dimension) - curx;
			const int zy = y + (((j + 1) * zoomy) / dimension) - cury;
			if (s >= s_list + MAX_SPR)
				break;
			s->code = code; s->color = color; s->flipx = !flipx; s->flipy = flipy;
			s->x = curx; s->y = cury; s->zx = zx << 12; s->zy = zy << 12;
			s->primask = pritable ? ~1u << pritable[priority] : primasks[priority];
			s++;
		}
	}
	zoomgfx_target t = { bm, s_pribuf, pitch, 0, VIS_Y0, SCREEN_W - 1, VIS_Y1, VIS_Y0, 0 };
	while (s != s_list) {
		s--;
		zoomgfx_draw(&s_gfx, &t, s->code, s->color * 32, s->flipx, s->flipy, s->x, s->y, (uint32_t)s->zx, (uint32_t)s->zy,
		             1, s->primask | 1u << 31);   // (MAME prio_zoom_transpen: pmask | 1 << 31)
	}
}

static void undrfire_render(void)
{
	const uint16_t *pw = (const uint16_t *)s_snap->pal;
	for (int i = 0; i < 16384; i++)   // xRGB_888 (32-bit entries)
		rbx_video.palette[i] = (uint32_t)(pw[2 * i] & 0xff) << 16 | pw[2 * i + 1];
	uint16_t *bm = rbx_video.bitmap;
	int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		memset(bm + y * pitch, 0, SCREEN_W * 2);
	memset(s_pribuf, 0, (size_t)pitch * VIS_H);
	const tc0480scp_t *scp = s_snap_scp;
	const tc0100scn_t *scc = s_snap_scc;
	int priority = tc0480scp_bg_priority(scp);
	int layer[5] = { (priority >> 12) & 15, (priority >> 8) & 15, (priority >> 4) & 15, priority & 15, 4 };
	int scclayer[3];
	scclayer[0] = tc0100scn_bottomlayer(scc);
	scclayer[1] = scclayer[0] ^ 1;
	scclayer[2] = 2;
	if (!s_cbombers) {
		tc0100scn_draw_ex(scc, scclayer[0], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0, TC0100SCN_OPAQUE);
		tc0100scn_draw(scc, scclayer[1], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);
		tc0480scp_draw(scp, layer[0], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 1);
		tc0480scp_draw(scp, layer[1], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 2);
		tc0480scp_draw(scp, layer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 4);
		tc0480scp_draw(scp, layer[3], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 8);
		static const uint32_t road[4] = { 0xfff0, 0xff00, 0x0, 0x0 }, normal[4] = { 0xfffc, 0xfff0, 0xff00, 0x0 };
		// on road levels kludge sprites up 1 priority
		draw_sprites(bm, pitch, (scp->pri_reg & 3) == 3 ? road : normal, NULL, 44, -574);
		tc0100scn_draw(scc, scclayer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);   // TC0620SCC text layer
		tc0480scp_draw(scp, layer[4], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);      // TC0480SCP text layer
		return;
	}
	// cbombers: TC0360PRI priorities, layers drawn by priority value (priority mask 0: pri = value + 1)
	const uint8_t *pr = s_snap->pri;
	uint8_t scp_pri[5], scc_pri[2], spr_pri[4];
	scp_pri[layer[0]] = pr[5] & 0x0f;
	scp_pri[layer[1]] = (pr[5] >> 4) & 0x0f;
	scp_pri[layer[2]] = pr[4] & 0x0f;
	scp_pri[layer[3]] = (pr[4] >> 4) & 0x0f;
	scp_pri[layer[4]] = (pr[6] >> 4) & 0x0f;
	scc_pri[scclayer[0]] = (pr[7] >> 4) & 0x0f;
	scc_pri[scclayer[1]] = pr[7] & 0x0f;
	spr_pri[0] = pr[8] & 0x0f;
	spr_pri[1] = (pr[8] >> 4) & 0x0f;
	spr_pri[2] = pr[9] & 0x0f;
	spr_pri[3] = (pr[9] >> 4) & 0x0f;
	for (int p = 0; p < 16; p++) {
		const uint8_t prival = (uint8_t)(p + 1);
		for (int i = 0; i < 2; i++)
			if (scc_pri[scclayer[i]] == p)
				tc0100scn_draw_ex(scc, scclayer[i], bm, s_pribuf, pitch, VIS_Y0, VIS_H, prival,
				                  (i == 0 ? TC0100SCN_OPAQUE : 0) | TC0100SCN_PRI_SET);
		for (int i = 0; i < 4; i++)
			if (scp_pri[layer[i]] == p)
				tc0480scp_draw_ex(scp, layer[i], bm, s_pribuf, pitch, VIS_Y0, VIS_H, prival, TC0480SCP_PRI_SET);
		if (scp_pri[layer[4]] == p)
			tc0480scp_draw_ex(scp, layer[4], bm, s_pribuf, pitch, VIS_Y0, VIS_H, prival, TC0480SCP_PRI_SET);
	}
	draw_sprites(bm, pitch, NULL, spr_pri, 80, -208);
	tc0100scn_draw(scc, scclayer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, s_m->spr, sizeof(s_m->spr));
	memcpy(s_snap->pal, s_m->pal, sizeof(s_m->pal));
	memcpy(s_snap->pri, s_pri, sizeof(s_pri));
	tc0480scp_copy(s_snap_scp, s_scp);
	tc0100scn_copy(s_snap_scc, s_scc);
	rbx_video_frame_done();
}

// ---- init / frame ----
static void undrfire_reset(void)
{
	memset(s_m, 0, sizeof(*s_m));
	memset(s_nio, 0, sizeof(s_nio));
	memset(s_pri, 0, sizeof(s_pri));
	rbx_video_wait_idle();
	tc0480scp_reset(s_scp);
	tc0100scn_reset(s_scc);
	adc0808_reset(&s_adc);
	ten_reset(1);
	ten_set_reset_line(0);   // (the sound CPU runs from power on)
	for (int n = s_cbombers; n >= 0; n--) {
		m68k_set_context(s_ctx[n]);
		m68k_bus_select(n ? &s_bus1 : NULL);
		s_cur = n;
		m68k_bus_irq_reset();
		m68k_pulse_reset();
		m68k_get_context(s_ctx[n]);
	}
	s_frac[0] = s_frac[1] = s_adc_frac = 0;
	s_debt[0] = s_debt[1] = 0;
	s_sub_reset = 0;
	s_frame_counter = 0;
}

static void undrfire_exit(void);

static int undrfire_init(const rbx_game *g)
{
	if (!s_m && !(s_m = calloc(1, sizeof(*s_m)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_cbombers = !strcmp(g->machine, "cbombers");
	uint32_t ssize = 0, gsize = 0, msize = 0, lsize = 0, hsize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_sub_rom = s_cbombers ? rbx_region("sub", &s_sub_rom_size) : NULL;
	uint8_t *scp_gfx = rbx_region("tc0480scp", &gsize);
	uint8_t *scc_lo = rbx_region("tc0620scc", &lsize), *scc_hi = rbx_region("tc0620scc:hi_gfx", &hsize);
	uint8_t *spr = rbx_region("sprites", &ssize);
	s_sprmap = (const uint16_t *)rbx_region("spritemap", &msize);
	s_sprmap_words = msize / 2;
	s_sprmaphi = s_cbombers ? rbx_region("spritemaphi", &s_sprmaphi_size) : NULL;
	if (!s_rom || (s_cbombers && (!s_sub_rom || !s_sprmaphi)) || !scp_gfx || !scc_lo || !scc_hi || !spr || !s_sprmap) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_sub_rom)
		m68k_bus_swap16(s_sub_rom, s_sub_rom_size);
	s_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_scc = (tc0100scn_t *)calloc(1, sizeof(tc0100scn_t));
	s_snap_scc = (tc0100scn_t *)calloc(1, sizeof(tc0100scn_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_list = (tempsprite_t *)malloc(sizeof(tempsprite_t) * MAX_SPR);
	if (!s_scp || !s_snap_scp || !s_scc || !s_snap_scc || !s_snap || !s_list || tc0480scp_init(s_scp, scp_gfx, gsize) ||
	    tc0620scc_init(s_scc, scc_lo, lsize, scc_hi, hsize) || zoomgfx_decode(&s_gfx, spr, ssize, ZGFX_16x16x5_FRAC5)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		undrfire_exit();
		return -1;
	}
	s_scp->x_offset = 0x24;   // set_offsets(0x24, 0), set_offsets_tx(-1, 0)
	s_scp->y_offset = 0;
	s_scp->text_xoffs = -1;
	s_scp->text_yoffs = 0;
	s_scp->col_base = s_cbombers ? 4096 : 0;
	*s_snap_scp = *s_scp;
	s_snap_scp->owned = NULL;
	s_scc->x_offset = 50;     // set_offsets(50, 8)
	s_scc->y_offset = 8;
	*s_snap_scc = *s_scc;
	s_snap_scc->owned = NULL;
	static const char *const tags[8] = { "INPUTS0", "INPUTS1", "INPUTS2", 0, 0, 0, 0, "SYSTEM" };
	for (int i = 0; i < 8; i++)
		s_port[i] = tags[i] ? rbx_port_find(tags[i]) : -1;
	static const char *const gtags[4] = { "GUNX1", "GUNY1", "GUNX2", "GUNY2" };
	for (int i = 0; i < 4; i++)
		s_port_gun[i] = rbx_port_find(gtags[i]);
	s_port_steer = rbx_port_find("STEER");
	eeprom_init(&s_eeprom);
	uint32_t esize;
	uint8_t *e = rbx_region("eeprom", &esize);
	for (uint32_t i = 0; e && i < 64 && i * 2 + 1 < esize; i++)
		s_eeprom.data[i] = rbx_be16(e + i * 2);
	s_nv_path[0] = 0;
	extern const char *rbx_nvram_dir(void);
	const char *dir = rbx_nvram_dir();
	if (dir) {
		snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
		eeprom_load(&s_eeprom, s_nv_path);
	}
	if (rbx_video_setup(SCREEN_W, VIS_H, 16384)) {
		undrfire_exit();
		return -1;
	}
	s_pribuf = (uint8_t *)calloc((size_t)rbx_video.pitch, VIS_H);
	if (!s_pribuf || m68k_context_size() > sizeof(s_ctx[0])) {
		undrfire_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_get_context(s_ctx[1]);
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_get_context(s_ctx[0]);
	s_cur = 0;
	if (s_cbombers) {   // CPU B
		memset(&s_bus1, 0, sizeof(s_bus1));
		m68k_bus_select(&s_bus1);
		m68k_bus_map(0x000000, 0x03ffff, s_sub_rom, s_sub_rom_size, 1, 0);
		m68k_bus_map(0x400000, 0x40ffff, s_m->sub_ram, sizeof(s_m->sub_ram), 1, 1);
		m68k_bus_map(0x800000, 0x80ffff, s_m->shared, sizeof(s_m->shared), 1, 1);
		s_bus1.read8 = b_read8;
		s_bus1.read16 = b_read16;
		s_bus1.write8 = b_write8;
		s_bus1.write16 = b_write16;
	}
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x1fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x21ffff, s_m->ram, sizeof(s_m->ram), 1, 1);
	m68k_bus_map(0x300000, 0x303fff, s_m->spr, sizeof(s_m->spr), 1, 1);
	m68k_bus_map(0x700000, 0x700fff, ten_dpram(), 0x1000, 1, 0);   // (written through ten_dpram_w)
	m68k_bus_map(0x800000, 0x80ffff, s_scp->ram, sizeof(s_scp->ram), 1, 1);
	m68k_bus_map(0x900000, 0x90ffff, s_scc->ram, 0x10000, 1, 1);
	m68k_bus_map(0xa00000, 0xa0ffff, s_m->pal, sizeof(s_m->pal), 1, 1);
	if (!s_cbombers)
		m68k_bus_map(0xb00000, 0xb003ff, s_m->misc, 0x400, 1, 1);
	else {
		m68k_bus_map(0xc00000, 0xc00007, s_m->misc, 8, 1, 1);
		m68k_bus_map(0xe00000, 0xe0ffff, s_m->shared, sizeof(s_m->shared), 1, 1);
	}
	m68k_bus.read8 = a_read8;
	m68k_bus.read16 = a_read16;
	m68k_bus.write8 = a_write8;
	m68k_bus.write16 = a_write16;
	m68k_bus.write32 = a_write32;
	ten_config tc;
	tc.frame_rate_mhz = RATE_MHZ;
	tc.lines = LINES;
	if (ten_init(&tc)) {
		undrfire_exit();
		return -1;
	}
	undrfire_reset();
	cpu_switch(0);
	return 0;
}

static void undrfire_exit(void)
{
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	ten_exit();
	m68k_bus_select(NULL);
	if (s_scp)
		tc0480scp_exit(s_scp);
	if (s_scc)
		tc0100scn_exit(s_scc);
	free(s_scp);
	free(s_snap_scp);
	s_scp = s_snap_scp = NULL;
	free(s_scc);
	free(s_snap_scc);
	s_scc = s_snap_scc = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_list);
	s_list = NULL;
	free(s_pribuf);
	s_pribuf = NULL;
	zoomgfx_free(&s_gfx);
	free(s_m);
	s_m = NULL;
}

static void run_cpu(int n, int cycles)
{
	if (n == 1 && s_sub_reset) {
		s_debt[1] = 0;
		return;
	}
	int want = cycles - s_debt[n];
	if (want <= 0) {
		s_debt[n] = -want;
		return;
	}
	cpu_switch(n);
	s_debt[n] = m68k_execute(want) - want;
}

static void undrfire_frame(void)
{
	rbx_audio.frame_mhz = RATE_MHZ;
	ten_frame_begin();
	for (int line = 0; line < LINES; line++) {
		run_cpu(0, rbx_line_cycles(&s_frac[0], 20000000, RATE_MHZ, LINES));
		if (s_cbombers) {
			run_cpu(1, rbx_line_cycles(&s_frac[1], 16000000, RATE_MHZ, LINES));
			if (adc0808_advance(&s_adc, rbx_line_cycles(&s_adc_frac, 500000, RATE_MHZ, LINES))) {
				s_adc.sar = s_adc.addr == 0 ? (uint8_t)rbx_port_read(s_port_steer) : 0xff;
				cpu_line(0, 5, 1);   // eoc_ff_callback
			}
		}
		ten_line();
	}
	ten_frame_end();
	vblank_capture();
	if (!s_cbombers)
		s_frame_counter ^= 1;   // undrfire_interrupt
	cpu_hold(0, 4);
	if (s_cbombers)
		cpu_hold(1, 4);
	cpu_switch(0);
}

static int undrfire_state(void *ctx, int load)
{
	if (m68k_context_size() > sizeof(s_ctx[0]))
		return -1;
	cpu_switch(0);
	m68k_get_context(s_ctx[0]);
	uint32_t irq[4] = { m68k_bus.irq_pending, m68k_bus.irq_asserted, s_bus1.irq_pending, s_bus1.irq_asserted };
	uint64_t fr[3] = { s_frac[0], s_frac[1], s_adc_frac };
	int misc[4] = { s_debt[0], s_debt[1], s_sub_reset, s_frame_counter };
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpua", s_ctx[0], m68k_context_size());
	rc |= rbx_state_io(ctx, "cpub", s_ctx[1], m68k_context_size());
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "mem", s_m, sizeof(*s_m));
	rc |= rbx_state_io(ctx, "nio", s_nio, sizeof(s_nio));
	rc |= rbx_state_io(ctx, "pri", s_pri, sizeof(s_pri));
	rc |= rbx_state_io(ctx, "scp", s_scp->ram, sizeof(s_scp->ram));
	rc |= rbx_state_io(ctx, "scpc", s_scp->ctrl, sizeof(s_scp->ctrl));
	rc |= rbx_state_io(ctx, "scc", s_scc->ram, sizeof(s_scc->ram));
	rc |= rbx_state_io(ctx, "sccc", s_scc->ctrl, sizeof(s_scc->ctrl));
	rc |= rbx_state_io(ctx, "eeprom", &s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "adc", &s_adc, sizeof(s_adc));
	rc |= rbx_state_io(ctx, "frac", fr, sizeof(fr));
	rc |= rbx_state_io(ctx, "misc", misc, sizeof(misc));
	rc |= ten_state(ctx, load);
	if (rc)
		return -1;
	if (load) {
		m68k_set_context(s_ctx[0]);
		m68k_bus.irq_pending = irq[0];
		m68k_bus.irq_asserted = irq[1];
		s_bus1.irq_pending = irq[2];
		s_bus1.irq_asserted = irq[3];
		m68k_bus_update_irq();
		s_frac[0] = fr[0];
		s_frac[1] = fr[1];
		s_adc_frac = fr[2];
		s_debt[0] = misc[0];
		s_debt[1] = misc[1];
		s_sub_reset = misc[2];
		s_frame_counter = misc[3];
		tc0480scp_post_load(s_scp);
	}
	return 0;
}

static int undrfire_save(void *ctx) { return undrfire_state(ctx, 0); }
static int undrfire_load(void *ctx) { return undrfire_state(ctx, 1); }
static int undrfire_supported(const char *machine) { return !strcmp(machine, "undrfire") || !strcmp(machine, "cbombers"); }

const rbx_driver rbx_drv_undrfire = { "Under Fire", undrfire_init, undrfire_exit, undrfire_reset, undrfire_frame,
                                      undrfire_save, undrfire_load, undrfire_supported, undrfire_render };
