/*  Ground Effects / Super Ground Effects, ported from MAME src/mame/taito/groundfx.cpp (BSD-3-Clause,
    copyright-holders: Bryan McPhail, David Graves).
    68EC020 20 MHz (Musashi), TC0510NIO I/O, EEPROM 93C46, ADC0809 (wheel, accelerator), TC0480SCP tilemaps, TC0620SCC
    6bpp tilemaps (video/tc0100scn.c tc0620scc_init), 5bpp zoomed 16x16 sprite chunks built through the sprite map ROM,
    sound: Taito EN board (machine/taito_en.c). MAME's rear view mirror clip rectangle hack and its init_groundfx speedup
    (pc 0x1ece reading 0x20b574 with return address 0x1b9a: spin until interrupt) are kept.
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
// m_hack_cliprect.set(69, 250, 24 + 5, 24 + 44)
#define HACK_X0 69
#define HACK_X1 250
#define HACK_Y0 29
#define HACK_Y1 68
#define HACK_H (HACK_Y1 - HACK_Y0 + 1)

static uint8_t *s_rom;
static uint32_t s_rom_size;
static const uint16_t *s_sprmap;   // (little-endian words: ROM_REGION16_LE)
static uint32_t s_sprmap_words;
static struct {
	uint8_t ram[0x20000];       // 0x200000-0x21ffff
	uint8_t pal[0x10000];       // 0xa00000-0xa0ffff
	uint8_t misc[0x400];        // 0xb00000-0xb003ff
	uint16_t spr[0x2000];       // 0x300000-0x303fff
} *s_m;
static uint8_t s_nio[8];
static tc0480scp_t *s_scp, *s_snap_scp;
static tc0100scn_t *s_scc, *s_snap_scc;
static zoomgfx_t s_gfx;
static eeprom93c46_t s_eeprom;
static char s_nv_path[512];
static adc0808_t s_adc;
static int s_port_buttons, s_port_system, s_port_wheel, s_port_accel;
static int s_frame_counter, s_spin, s_debt;
static uint64_t s_frac, s_adc_frac;
static struct {
	uint16_t spr[0x2000];
	uint8_t pal[0x10000];
} *s_snap;
static uint8_t *s_pribuf;
static uint16_t *s_hackbm;
static uint8_t *s_hackpri;

typedef struct { uint32_t code, color; int flipx, flipy, x, y, zx, zy, pri; } tempsprite_t;
static tempsprite_t *s_list;

static inline uint16_t w16(const uint8_t *m, uint32_t o) { return *(const uint16_t *)(m + (o & ~1u)); }

// ---- TC0510NIO: 2 BUTTONS, 3 EEPROM DO (bit 7) | frame counter (bit 0), 7 SYSTEM; 0 / 1 unconnected ----
static uint8_t nio_read(int o)
{
	switch (o) {
	case 0: case 1: return 0;
	case 2: return (uint8_t)rbx_port_read(s_port_buttons);
	case 3: return (uint8_t)(eeprom_do(&s_eeprom) << 7 | s_frame_counter);
	case 4: return s_nio[4];
	case 7: return (uint8_t)rbx_port_read(s_port_system);
	}
	return 0xff;
}

static void nio_write(int o, uint8_t v)
{
	s_nio[o & 7] = v;
	if (o == 3)
		eeprom_write_lines(&s_eeprom, (v >> 4) & 1, (v >> 5) & 1, (v >> 6) & 1);
}

static uint8_t adc_input(int ch)
{
	switch (ch) {
	case 0: case 1: return 0;   // (set_constant(0))
	case 2: return (uint8_t)rbx_port_read(s_port_wheel);
	case 3: return (uint8_t)rbx_port_read(s_port_accel);
	}
	return 0xff;
}

static uint8_t dev_read8(uint32_t a)
{
	if (a >= 0x500000 && a <= 0x500007) return nio_read((int)(a & 7));
	if (a >= 0x600000 && a <= 0x600007) {
		uint8_t v = adc0808_data_r(&s_adc);
		m68k_bus.irq_asserted &= ~(1u << 5);
		m68k_bus_update_irq();
		return v;
	}
	return 0;
}

static void dev_write8(uint32_t a, uint8_t v)
{
	if (a >= 0x500000 && a <= 0x500007) { nio_write((int)(a & 7), v); return; }
	if (a >= 0x600000 && a <= 0x600007) { adc0808_start(&s_adc, (int)(a & 7)); return; }
	// 0x400000 motor control, 0xd00000 rotate control: no effect
}

static uint16_t read16(uint32_t a)
{
	if (a >= 0x20b000 && a <= 0x20bfff) {   // (the RAM page with irq_speedup_r at 0x20b574)
		if (a >= 0x20b574 && a <= 0x20b577 && m68k_get_reg(NULL, M68K_REG_PPC) == 0x1ece) {
			uint32_t sp = m68k_get_reg(NULL, M68K_REG_A7) & 0x1fffe;
			uint32_t ptr = (uint32_t)w16(s_m->ram, sp) << 16 | w16(s_m->ram, (sp + 2) & 0x1ffff);
			if (ptr == 0x1b9a) {
				s_spin = 1;
				m68k_end_timeslice();
			}
		}
		return w16(s_m->ram, a - 0x200000);
	}
	if (a >= 0x830000 && a <= 0x83002f) return tc0480scp_ctrl_r(s_scp, (int)((a - 0x830000) >> 1));
	if (a >= 0x920000 && a <= 0x92000f) return tc0100scn_ctrl_r(s_scc, (int)((a - 0x920000) >> 1));
	return (uint16_t)(dev_read8(a) << 8 | dev_read8(a + 1));
}

static uint8_t read8(uint32_t a)
{
	if ((a >= 0x20b000 && a <= 0x20bfff) || (a >= 0x830000 && a <= 0x83002f) || (a >= 0x920000 && a <= 0x92000f)) {
		uint16_t v = read16(a & ~1u);
		return (uint8_t)((a & 1) ? v : v >> 8);
	}
	return dev_read8(a);
}

static void write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x20b000 && a <= 0x20bfff) {
		uint16_t *p = (uint16_t *)(s_m->ram + ((a - 0x200000) & ~1u));
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0x830000 && a <= 0x83002f) { tc0480scp_ctrl_w(s_scp, (int)((a - 0x830000) >> 1), v, mask); return; }
	if (a >= 0x920000 && a <= 0x92000f) { tc0100scn_ctrl_w(s_scc, (int)((a - 0x920000) >> 1), v, mask); return; }
	if (a >= 0x700000 && a <= 0x7007ff) { ten_dpram_w((a - 0x700000) & ~1u, v, mask); return; }
	if (mask & 0xff00) dev_write8(a, (uint8_t)(v >> 8));
	if (mask & 0x00ff) dev_write8(a + 1, (uint8_t)v);
}

static void write16(uint32_t a, uint16_t v) { write16m(a, v, 0xffff); }
static void write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		write16m(a & ~1u, v, 0x00ff);
	else
		write16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- video (MAME groundfx.cpp) ----
static void draw_sprites(uint16_t *bm, int pitch, int do_hack, int x_offs, int y_offs)
{
	static const uint32_t primasks[4] = { 0xffff, 0xfffc, 0xfff0, 0xff00 };
	const uint16_t *sp = s_snap->spr;
	tempsprite_t *s = s_list;
	for (int offs = 0x1000 - 4; offs >= 0; offs -= 4) {
		uint32_t data = (uint32_t)sp[offs * 2] << 16 | sp[offs * 2 + 1];
		int flipx = (data & 0x00800000) >> 23;
		int zoomx = (data & 0x007f0000) >> 16;
		const uint32_t tilenum = data & 0x00007fff;
		data = (uint32_t)sp[(offs + 2) * 2] << 16 | sp[(offs + 2) * 2 + 1];
		const int priority = (data & 0x000c0000) >> 18;
		uint32_t color = (data & 0x0003fc00) >> 10;
		int x = data & 0x000003ff;
		data = (uint32_t)sp[(offs + 3) * 2] << 16 | sp[(offs + 3) * 2 + 1];
		const int dblsize = (data & 0x00040000) >> 18;
		int flipy = (data & 0x00020000) >> 17;
		int zoomy = (data & 0x0001fc00) >> 10;
		int y = data & 0x000003ff;
		color /= 2;   // as sprites are 5bpp
		y = -y & 0x3ff;
		if (!tilenum)
			continue;
		// (flipy toggled twice)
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
			const uint32_t code = mo < s_sprmap_words ? s_sprmap[mo] : 0xffff;
			if (code == 0xffff)
				continue;
			const int curx = x + ((k * zoomx) / dimension);
			const int cury = y + ((j * zoomy) / dimension);
			const int zx = x + (((k + 1) * zoomx) / dimension) - curx;
			const int zy = y + (((j + 1) * zoomy) / dimension) - cury;
			if (s >= s_list + MAX_SPR)
				break;
			s->code = code; s->color = color; s->flipx = !flipx; s->flipy = flipy;
			s->x = curx; s->y = cury; s->zx = zx << 12; s->zy = zy << 12; s->pri = priority;
			s++;
		}
	}
	const zoomgfx_target full = { bm, s_pribuf, pitch, 0, VIS_Y0, SCREEN_W - 1, VIS_Y1, VIS_Y0, 0 };
	const zoomgfx_target hack = { bm, s_pribuf, pitch, HACK_X0, HACK_Y0, HACK_X1, HACK_Y1, VIS_Y0, 0 };
	while (s != s_list) {
		s--;
		const zoomgfx_target *t = (do_hack && s->pri == 1 && s->y < 100) ? &hack : &full;
		zoomgfx_draw(&s_gfx, t, s->code, 4096 + s->color * 32, s->flipx, s->flipy, s->x, s->y, (uint32_t)s->zx,
		             (uint32_t)s->zy, 1, primasks[s->pri] | 1u << 31);   // (MAME prio_zoom_transpen: pmask | 1 << 31)
	}
}

// a TC0480SCP layer clipped to the mirror rectangle (pen 0 transparent, priority 0)
static void draw_scp_hack(const tc0480scp_t *scp, int layer, uint16_t *bm, int pitch)
{
	for (int r = 0; r < HACK_H; r++)
		for (int x = 0; x < SCREEN_W; x++)
			s_hackbm[r * pitch + x] = 0xffff;   // (not a palette index: 16384 entries)
	tc0480scp_draw(scp, layer, s_hackbm, s_hackpri, pitch, HACK_Y0, HACK_H, 0);
	for (int r = 0; r < HACK_H; r++) {
		const uint16_t *src = s_hackbm + r * pitch;
		uint16_t *d = bm + (HACK_Y0 - VIS_Y0 + r) * pitch;
		for (int x = HACK_X0; x <= HACK_X1; x++)
			if (src[x] != 0xffff)
				d[x] = src[x];
	}
}

static void groundfx_render(void)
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
	tc0100scn_draw_ex(scc, scclayer[0], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0, TC0100SCN_OPAQUE);
	tc0100scn_draw(scc, scclayer[1], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);
	// MAME "BIG HACK": the rear view mirror (anything in the SCC text layer)
	const uint16_t s20 = scp->ram[0x20 / 2], s22 = scp->ram[0x22 / 2];
	if (scc->ram[0x4090 / 2] || scc->ram[0x4092 / 2] || (s20 == 0x24 && s22 == 0x0866)) {
		tc0480scp_draw(scp, layer[1], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 2);
		tc0480scp_draw(scp, layer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 4);
		tc0480scp_draw(scp, layer[3], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 8);
		if (s20 != 0x24 && s22 != 0x0866)   // stupid hack for start of race
			draw_scp_hack(scp, layer[0], bm, pitch);
		draw_sprites(bm, pitch, 1, 44, -574);
	} else {
		tc0480scp_draw(scp, layer[0], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 1);
		tc0480scp_draw(scp, layer[1], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 2);
		tc0480scp_draw(scp, layer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 4);
		tc0480scp_draw(scp, layer[3], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 8);
		tc0100scn_draw(scc, scclayer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);
		draw_sprites(bm, pitch, 0, 44, -574);
	}
	tc0480scp_draw(scp, layer[4], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0);   // TC0480SCP text layer
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, s_m->spr, sizeof(s_m->spr));
	memcpy(s_snap->pal, s_m->pal, sizeof(s_m->pal));
	tc0480scp_copy(s_snap_scp, s_scp);
	tc0100scn_copy(s_snap_scc, s_scc);
	rbx_video_frame_done();
}

// ---- init / frame ----
static void groundfx_reset(void)
{
	memset(s_m, 0, sizeof(*s_m));
	memset(s_nio, 0, sizeof(s_nio));
	rbx_video_wait_idle();
	tc0480scp_reset(s_scp);
	tc0100scn_reset(s_scc);
	adc0808_reset(&s_adc);
	ten_reset(1);
	ten_set_reset_line(0);   // (the sound CPU runs from power on)
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	s_frac = s_adc_frac = 0;
	s_debt = 0;
	s_spin = 0;
	s_frame_counter = 0;
}

static void groundfx_exit(void);

static int groundfx_init(const rbx_game *g)
{
	if (!s_m && !(s_m = calloc(1, sizeof(*s_m)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t ssize = 0, gsize = 0, msize = 0, lsize = 0, hsize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *scp_gfx = rbx_region("tc0480scp", &gsize);
	uint8_t *scc_lo = rbx_region("tc0620scc", &lsize), *scc_hi = rbx_region("tc0620scc:hi_gfx", &hsize);
	uint8_t *spr = rbx_region("sprites", &ssize);
	s_sprmap = (const uint16_t *)rbx_region("spritemap", &msize);
	s_sprmap_words = msize / 2;
	if (!s_rom || !scp_gfx || !scc_lo || !scc_hi || !spr || !s_sprmap) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_scc = (tc0100scn_t *)calloc(1, sizeof(tc0100scn_t));
	s_snap_scc = (tc0100scn_t *)calloc(1, sizeof(tc0100scn_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_list = (tempsprite_t *)malloc(sizeof(tempsprite_t) * MAX_SPR);
	if (!s_scp || !s_snap_scp || !s_scc || !s_snap_scc || !s_snap || !s_list || tc0480scp_init(s_scp, scp_gfx, gsize) ||
	    tc0620scc_init(s_scc, scc_lo, lsize, scc_hi, hsize) || zoomgfx_decode(&s_gfx, spr, ssize, ZGFX_16x16x5_FRAC5R)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		groundfx_exit();
		return -1;
	}
	s_scp->x_offset = 0x24;   // set_offsets(0x24, 0), set_offsets_tx(-1, 0)
	s_scp->y_offset = 0;
	s_scp->text_xoffs = -1;
	s_scp->text_yoffs = 0;
	*s_snap_scp = *s_scp;
	s_snap_scp->owned = NULL;
	s_scc->x_offset = 50;     // set_offsets(50, 8)
	s_scc->y_offset = 8;
	*s_snap_scc = *s_scc;
	s_snap_scc->owned = NULL;
	s_port_buttons = rbx_port_find("BUTTONS");
	s_port_system = rbx_port_find("SYSTEM");
	s_port_wheel = rbx_port_find("WHEEL");
	s_port_accel = rbx_port_find("ACCEL");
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
		groundfx_exit();
		return -1;
	}
	s_pribuf = (uint8_t *)calloc((size_t)rbx_video.pitch, VIS_H);
	s_hackbm = (uint16_t *)calloc((size_t)rbx_video.pitch * HACK_H, 2);
	s_hackpri = (uint8_t *)calloc((size_t)rbx_video.pitch, HACK_H);
	if (!s_pribuf || !s_hackbm || !s_hackpri) {
		groundfx_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x1fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x20afff, s_m->ram, 0xb000, 1, 1);   // (0x20b000 page: irq_speedup_r)
	m68k_bus_map(0x20c000, 0x21ffff, s_m->ram + 0xc000, 0x14000, 1, 1);
	m68k_bus_map(0x300000, 0x303fff, s_m->spr, sizeof(s_m->spr), 1, 1);
	m68k_bus_map(0x700000, 0x700fff, ten_dpram(), 0x1000, 1, 0);   // (written through ten_dpram_w)
	m68k_bus_map(0x800000, 0x80ffff, s_scp->ram, sizeof(s_scp->ram), 1, 1);
	m68k_bus_map(0x900000, 0x90ffff, s_scc->ram, 0x10000, 1, 1);
	m68k_bus_map(0xa00000, 0xa0ffff, s_m->pal, sizeof(s_m->pal), 1, 1);
	m68k_bus_map(0xb00000, 0xb003ff, s_m->misc, sizeof(s_m->misc), 1, 1);
	m68k_bus.read8 = read8;
	m68k_bus.read16 = read16;
	m68k_bus.write8 = write8;
	m68k_bus.write16 = write16;
	ten_config tc;
	tc.frame_rate_mhz = RATE_MHZ;
	tc.lines = LINES;
	if (ten_init(&tc)) {
		groundfx_exit();
		return -1;
	}
	groundfx_reset();
	return 0;
}

static void groundfx_exit(void)
{
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	ten_exit();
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
	free(s_hackbm);
	s_hackbm = NULL;
	free(s_hackpri);
	s_hackpri = NULL;
	zoomgfx_free(&s_gfx);
	free(s_m);
	s_m = NULL;
}

static void groundfx_frame(void)
{
	rbx_audio.frame_mhz = RATE_MHZ;
	ten_frame_begin();
	for (int line = 0; line < LINES; line++) {
		int cycles = rbx_line_cycles(&s_frac, 20000000, RATE_MHZ, LINES);
		if (s_spin)
			s_debt = 0;
		else {
			int want = cycles - s_debt;
			if (want <= 0)
				s_debt = -want;
			else {
				int used = m68k_execute(want);
				s_debt = s_spin ? 0 : used - want;
			}
		}
		if (adc0808_advance(&s_adc, rbx_line_cycles(&s_adc_frac, 500000, RATE_MHZ, LINES))) {
			s_adc.sar = adc_input(s_adc.addr);
			m68k_bus.irq_asserted |= 1u << 5;   // eoc_ff_callback
			m68k_bus_update_irq();
			s_spin = 0;
		}
		ten_line();
	}
	ten_frame_end();
	vblank_capture();
	s_frame_counter ^= 1;   // groundfx_state::interrupt
	m68k_bus.irq_pending |= 1u << 4;
	m68k_bus_update_irq();
	s_spin = 0;
}

static int groundfx_state(void *ctx, int load)
{
	uint8_t cpu[1024];
	if (m68k_context_size() > sizeof(cpu))
		return -1;
	m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus.irq_pending, m68k_bus.irq_asserted };
	uint64_t fr[2] = { s_frac, s_adc_frac };
	int misc[3] = { s_debt, s_spin, s_frame_counter };
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpu", cpu, m68k_context_size());
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "mem", s_m, sizeof(*s_m));
	rc |= rbx_state_io(ctx, "nio", s_nio, sizeof(s_nio));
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
		m68k_set_context(cpu);
		m68k_bus.irq_pending = irq[0];
		m68k_bus.irq_asserted = irq[1];
		m68k_bus_update_irq();
		s_frac = fr[0];
		s_adc_frac = fr[1];
		s_debt = misc[0];
		s_spin = misc[1];
		s_frame_counter = misc[2];
		tc0480scp_post_load(s_scp);
	}
	return 0;
}

static int groundfx_save(void *ctx) { return groundfx_state(ctx, 0); }
static int groundfx_load(void *ctx) { return groundfx_state(ctx, 1); }
static int groundfx_supported(const char *machine) { return !strcmp(machine, "groundfx"); }

const rbx_driver rbx_drv_groundfx = { "Ground Effects", groundfx_init, groundfx_exit, groundfx_reset, groundfx_frame,
                                      groundfx_save, groundfx_load, groundfx_supported, groundfx_render };
