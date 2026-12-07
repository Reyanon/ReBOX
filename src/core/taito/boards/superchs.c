/*  Super Chase - Criminal Termination, ported from MAME src/mame/taito/superchs.cpp and superchs_v.cpp
    (BSD-3-Clause, copyright-holders: Bryan McPhail, David Graves).
    CPU A 68EC020 20 MHz and CPU B 68000 16 MHz on the one Musashi core (contexts switched each scanline, finer than
    MAME's 480 Hz quantum), shared RAM, TC0510NIO I/O, EEPROM 93C46, ADC0809 (wheel, gas pedal, the sound volume
    adjuster), TC0480SCP tilemaps, zoomed 16x16 sprite chunks built into 32x32 / 64x64 sprites through the sprite map
    ROM; sound: Taito EN board (machine/taito_en.c). MAME's speedups of the released sets (init_superchs: CPU A at
    pc 0x702 reading 0x100000, CPU B at pc 0x454 reading 0x80000a, spin until their interrupt) are kept: they set
    the timing MAME runs with. The CHASE 3 prototypes are mirrored horizontally (ORIENTATION_FLIP_X).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../machine/eeprom93c46.h"
#include "../../machine/adc0808.h"
#include "../machine/taito_en.h"
#include "../video/tc0480scp.h"
#include "../../video/zoomgfx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINES 256
#define RATE_MHZ 60000
#define SCREEN_W 320
#define VIS_Y0 16
#define VIS_Y1 255
#define VIS_H (VIS_Y1 - VIS_Y0 + 1)
#define MAX_SPR 0x4000

static uint8_t *s_rom, *s_sub_rom;
static uint32_t s_rom_size, s_sub_rom_size;
static const uint16_t *s_sprmap;   // (little-endian words: ROM_REGION16_LE)
static uint32_t s_sprmap_words;
static struct {
	uint8_t ram[0x20000];       // CPU A 0x100000-0x11ffff
	uint8_t shared[0x10000];    // 0x200000 (A) / 0x800000 (B)
	uint8_t pal[0x8000];        // 0x280000-0x287fff
	uint8_t sub_ram[0x10000];   // B 0x200000-0x20ffff
	uint8_t sub_ram2[0x10000];  // B 0x400000-0x40ffff (CHASE 3)
	uint8_t sub_road[0x1000];   // B 0xa00000-0xa001ff
} *s_m;
static uint16_t s_spr[0x1000];     // 0x140000-0x141fff
static uint8_t s_nio[8];
static tc0480scp_t *s_scp, *s_snap_scp;
static zoomgfx_t s_gfx;
static eeprom93c46_t s_eeprom;
static char s_nv_path[512];
static adc0808_t s_adc;
static int s_port[8], s_port_wheel, s_port_accel;
static int s_chase3;               // the prototypes: no speedups, CPU B's extra RAM, ORIENTATION_FLIP_X
static uint64_t s_frac[2], s_adc_frac;
static int s_debt[2];
static int s_spin[2];              // spin_until_interrupt
static int s_sub_reset;            // CPU B held in reset (cpua_ctrl_w)
static m68k_bus_t s_bus[2];
static uint8_t s_ctx[2][1024];
static int s_cur;
static struct {
	uint16_t spr[0x1000];
	uint8_t pal[0x8000];
} *s_snap;
static uint8_t *s_pribuf;

typedef struct { uint32_t code, color; int flipx, flipy, x, y, zx, zy; uint32_t primask; } tempsprite_t;
static tempsprite_t *s_list;

static void cpu_switch(int n)
{
	if (n == s_cur)
		return;
	m68k_get_context(s_ctx[s_cur]);
	m68k_set_context(s_ctx[n]);
	m68k_bus_select(n ? &s_bus[1] : NULL);
	s_cur = n;
	m68k_bus_update_irq();
}

static void cpu_hold(int n, int level)
{
	m68k_bus_t *b = n ? &s_bus[1] : &m68k_bus;
	b->irq_pending |= 1u << level;
	if (n == s_cur)
		m68k_bus_update_irq();
}

static void cpu_line(int n, int level, int state)
{
	m68k_bus_t *b = n ? &s_bus[1] : &m68k_bus;
	if (state)
		b->irq_asserted |= 1u << level;
	else
		b->irq_asserted &= ~(1u << level);
	if (n == s_cur)
		m68k_bus_update_irq();
}

static inline uint16_t w16(const uint8_t *m, uint32_t o) { return *(const uint16_t *)(m + (o & ~1u)); }

// ---- TC0510NIO: 1 COINS, 2 SWITCHES, 3 EEPROM DO at bit 7 ----
static uint8_t nio_read(int o)
{
	switch (o) {
	case 1: return (uint8_t)rbx_port_read(s_port[1]);
	case 2: return (uint8_t)rbx_port_read(s_port[2]);
	case 3: return (uint8_t)(eeprom_do(&s_eeprom) << 7);
	case 4: return s_nio[4];
	case 0: case 7: return 0;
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
	case 0: return (uint8_t)rbx_port_read(s_port_wheel);
	case 1: return (uint8_t)rbx_port_read(s_port_accel);
	case 2: return (uint8_t)(((75 * 255) / 100) ^ 0xff);   // volume_r: PORT_ADJUSTER 75
	}
	return 0xff;
}

static void cpua_ctrl_w(uint16_t hi_byte_word)   // ACCESSING_BITS_8_15: the word at 0x240002
{
	int hold = !(hi_byte_word & 0x200);
	if (s_sub_reset && !hold) {   // reset released: CPU B starts again from its vectors
		cpu_switch(1);
		m68k_pulse_reset();
		cpu_switch(0);
		s_spin[1] = 0;
	}
	s_sub_reset = hold;
}

// ---- CPU A ----
static uint8_t a_dev_read8(uint32_t a)
{
	if (a >= 0x300000 && a <= 0x300007) return nio_read((int)(a & 7));
	if (a >= 0x340000 && a <= 0x340007) {
		uint8_t v = adc0808_data_r(&s_adc);
		cpu_line(0, 3, 0);
		return v;
	}
	return 0;
}

static uint16_t a_read16(uint32_t a)
{
	if (a >= 0x100000 && a <= 0x100fff) {   // (main RAM's first page: main_cycle_r)
		if (a <= 0x100003 && !s_chase3 && m68k_get_reg(NULL, M68K_REG_PPC) == 0x702) {
			s_spin[0] = 1;
			m68k_end_timeslice();
		}
		return w16(s_m->ram, a - 0x100000);
	}
	if (a >= 0x1b0000 && a <= 0x1b002f) return tc0480scp_ctrl_r(s_scp, (int)((a - 0x1b0000) >> 1));
	return (uint16_t)(a_dev_read8(a) << 8 | a_dev_read8(a + 1));
}

static uint8_t a_read8(uint32_t a)
{
	if ((a >= 0x100000 && a <= 0x100fff) || (a >= 0x1b0000 && a <= 0x1b002f)) {
		uint16_t v = a_read16(a & ~1u);
		return (uint8_t)((a & 1) ? v : v >> 8);
	}
	return a_dev_read8(a);
}

static void a_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	if (a >= 0x100000 && a <= 0x100fff) {
		uint16_t *p = (uint16_t *)(s_m->ram + ((a - 0x100000) & ~1u));
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0x1b0000 && a <= 0x1b002f) { tc0480scp_ctrl_w(s_scp, (int)((a - 0x1b0000) >> 1), v, mask); return; }
	if (a >= 0x2c0000 && a <= 0x2c07ff) { ten_dpram_w((a - 0x2c0000) & ~1u, v, mask); return; }
	if (a == 0x240002) { if (mask & 0xff00) cpua_ctrl_w(v); return; }
	if (a >= 0x300000 && a <= 0x300007) {
		if (mask & 0xff00) nio_write((int)(a & 7), (uint8_t)(v >> 8));
		if (mask & 0x00ff) nio_write((int)((a + 1) & 7), (uint8_t)v);
		return;
	}
	if (a >= 0x340000 && a <= 0x340007) {
		if (mask & 0xff00) adc0808_start(&s_adc, (int)(a & 7));
		if (mask & 0x00ff) adc0808_start(&s_adc, (int)((a + 1) & 7));
		return;
	}
}

static void a_write16(uint32_t a, uint16_t v) { a_write16m(a, v, 0xffff); }
static void a_write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		a_write16m(a & ~1u, v, 0x00ff);
	else
		a_write16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- CPU B ----
static uint16_t b_read16(uint32_t a)
{
	if (a >= 0x800000 && a <= 0x800fff) {   // (shared RAM's first page: sub_cycle_r)
		if (a == 0x80000a && !s_chase3) {
			if (m68k_get_reg(NULL, M68K_REG_PPC) == 0x454) {
				s_spin[1] = 1;
				m68k_end_timeslice();
			}
			return w16(s_m->ram, 0x0a);   // (MAME returns m_ram[2] & 0xffff: CPU A's RAM)
		}
		return w16(s_m->shared, a - 0x800000);
	}
	return 0;
}

static uint8_t b_read8(uint32_t a)
{
	uint16_t v = b_read16(a & ~1u);
	return (uint8_t)((a & 1) ? v : v >> 8);
}

static void b_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	uint16_t *p = NULL;
	if (a >= 0x800000 && a <= 0x800fff)
		p = (uint16_t *)(s_m->shared + ((a - 0x800000) & ~1u));
	else if (a >= 0x600000 && a <= 0x60ffff)   // TC0480SCP RAM (only written upon errors)
		p = &s_scp->ram[(a - 0x600000) >> 1];
	if (p)
		*p = (uint16_t)((*p & ~mask) | (v & mask));
}

static void b_write16(uint32_t a, uint16_t v) { b_write16m(a, v, 0xffff); }
static void b_write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		b_write16m(a & ~1u, v, 0x00ff);
	else
		b_write16m(a, (uint16_t)(v << 8), 0xff00);
}

// ---- video (MAME superchs_v.cpp) ----
static void draw_sprites(uint16_t *bm, int pitch, const uint32_t *primasks, int x_offs, int y_offs)
{
	const uint16_t *sp = s_snap->spr;
	tempsprite_t *s = s_list;
	for (int offs = 0x800 - 4; offs >= 0; offs -= 4) {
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
		if (!tilenum)
			continue;
		flipy = !flipy;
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
			const uint16_t code = mo < s_sprmap_words ? s_sprmap[mo] : 0xffff;
			if (code == 0xffff)
				continue;
			const int curx = x + ((k * zoomx) / dimension);
			const int cury = y + ((j * zoomy) / dimension);
			const int zx = x + (((k + 1) * zoomx) / dimension) - curx;
			const int zy = y + (((j + 1) * zoomy) / dimension) - cury;
			if (s >= s_list + MAX_SPR)
				break;
			s->code = code; s->color = color; s->flipx = !flipx; s->flipy = flipy;
			s->x = curx; s->y = cury; s->zx = zx << 12; s->zy = zy << 12;
			s->primask = primasks[priority];
			s++;
		}
	}
	zoomgfx_target t = { bm, s_pribuf, pitch, 0, VIS_Y0, SCREEN_W - 1, VIS_Y1, VIS_Y0, 0 };
	while (s != s_list) {
		s--;
		zoomgfx_draw(&s_gfx, &t, s->code, 4096 + s->color * 16, s->flipx, s->flipy, s->x, s->y, (uint32_t)s->zx,
		             (uint32_t)s->zy, 1, s->primask | 1u << 31);   // (MAME prio_zoom_transpen: pmask | 1 << 31)
	}
}

static void superchs_render(void)
{
	const uint16_t *pw = (const uint16_t *)s_snap->pal;
	for (int i = 0; i < 8192; i++)   // xRGB_888 (32-bit entries)
		rbx_video.palette[i] = (uint32_t)(pw[2 * i] & 0xff) << 16 | pw[2 * i + 1];
	uint16_t *bm = rbx_video.bitmap;
	int pitch = rbx_video.pitch;
	memset(s_pribuf, 0, (size_t)pitch * VIS_H);
	const tc0480scp_t *scp = s_snap_scp;
	int priority = tc0480scp_bg_priority(scp);
	int layer[4] = { (priority >> 12) & 15, (priority >> 8) & 15, (priority >> 4) & 15, priority & 15 };
	tc0480scp_draw_ex(scp, layer[0], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 0, 1);
	tc0480scp_draw(scp, layer[1], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 1);
	tc0480scp_draw(scp, layer[2], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 2);
	tc0480scp_draw(scp, layer[3], bm, s_pribuf, pitch, VIS_Y0, VIS_H, 4);
	tc0480scp_draw(scp, 4, bm, s_pribuf, pitch, VIS_Y0, VIS_H, 8);   // text layer
	static const uint32_t primasks[4] = { 0xfffc, 0xfff0, 0xff00, 0x0 };
	draw_sprites(bm, pitch, primasks, 48, -116);
	if (s_chase3)
		for (int y = 0; y < VIS_H; y++) {   // ORIENTATION_FLIP_X
			uint16_t *r = bm + y * pitch;
			for (int a = 0, b = SCREEN_W - 1; a < b; a++, b--) {
				uint16_t t = r[a];
				r[a] = r[b];
				r[b] = t;
			}
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, s_spr, sizeof(s_spr));
	memcpy(s_snap->pal, s_m->pal, sizeof(s_m->pal));
	tc0480scp_copy(s_snap_scp, s_scp);
	rbx_video_frame_done();
}

// ---- init / frame ----
static void superchs_reset(void)
{
	memset(s_m, 0, sizeof(*s_m));
	memset(s_spr, 0, sizeof(s_spr));
	memset(s_nio, 0, sizeof(s_nio));
	rbx_video_wait_idle();
	tc0480scp_reset(s_scp);
	adc0808_reset(&s_adc);
	ten_reset(1);
	ten_set_reset_line(0);   // (the sound CPU runs from power on)
	for (int n = 1; n >= 0; n--) {
		m68k_set_context(s_ctx[n]);
		m68k_bus_select(n ? &s_bus[1] : NULL);
		s_cur = n;
		m68k_bus_irq_reset();
		m68k_pulse_reset();
		m68k_get_context(s_ctx[n]);
	}
	s_frac[0] = s_frac[1] = s_adc_frac = 0;
	s_debt[0] = s_debt[1] = 0;
	s_spin[0] = s_spin[1] = 0;
	s_sub_reset = 0;
}

static void superchs_exit(void);

static int superchs_init(const rbx_game *g)
{
	if (!s_m && !(s_m = calloc(1, sizeof(*s_m)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_chase3 = !strcmp(g->machine, "chase3");
	uint32_t ssize = 0, gsize = 0, msize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_sub_rom = rbx_region("sub", &s_sub_rom_size);
	uint8_t *scp_gfx = rbx_region("tc0480scp", &gsize);
	uint8_t *spr = rbx_region("sprites", &ssize);
	s_sprmap = (const uint16_t *)rbx_region("spritemap", &msize);
	s_sprmap_words = msize / 2;
	if (!s_rom || !s_sub_rom || !scp_gfx || !spr || !s_sprmap) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_bus_swap16(s_sub_rom, s_sub_rom_size);
	s_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_list = (tempsprite_t *)malloc(sizeof(tempsprite_t) * MAX_SPR);
	if (!s_scp || !s_snap_scp || !s_snap || !s_list || tc0480scp_init(s_scp, scp_gfx, gsize) ||
	    zoomgfx_decode(&s_gfx, spr, ssize, ZGFX_16x16_PLANAR64)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		superchs_exit();
		return -1;
	}
	s_scp->x_offset = 0x20;   // set_offsets(0x20, 0x08), set_offsets_tx(-1, 0)
	s_scp->y_offset = 0x08;
	s_scp->text_xoffs = -1;
	s_scp->text_yoffs = 0;
	*s_snap_scp = *s_scp;
	s_snap_scp->owned = NULL;
	static const char *const tags[8] = { 0, "COINS", "SWITCHES", 0, 0, 0, 0, 0 };
	for (int i = 0; i < 8; i++)
		s_port[i] = tags[i] ? rbx_port_find(tags[i]) : -1;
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
	if (rbx_video_setup(SCREEN_W, VIS_H, 8192)) {
		superchs_exit();
		return -1;
	}
	s_pribuf = (uint8_t *)calloc((size_t)rbx_video.pitch, VIS_H);
	if (!s_pribuf || m68k_context_size() > sizeof(s_ctx[0])) {
		superchs_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_get_context(s_ctx[1]);
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_get_context(s_ctx[0]);
	s_cur = 0;
	// CPU B
	memset(&s_bus[1], 0, sizeof(s_bus[1]));
	m68k_bus_select(&s_bus[1]);
	m68k_bus_map(0x000000, 0x03ffff, s_sub_rom, s_sub_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x20ffff, s_m->sub_ram, sizeof(s_m->sub_ram), 1, 1);
	if (s_chase3)
		m68k_bus_map(0x400000, 0x40ffff, s_m->sub_ram2, sizeof(s_m->sub_ram2), 1, 1);
	m68k_bus_map(0x801000, 0x80ffff, s_m->shared + 0x1000, sizeof(s_m->shared) - 0x1000, 1, 1);
	m68k_bus_map(0xa00000, 0xa001ff, s_m->sub_road, 0x200, 1, 1);
	s_bus[1].read8 = b_read8;
	s_bus[1].read16 = b_read16;
	s_bus[1].write8 = b_write8;
	s_bus[1].write16 = b_write16;
	// CPU A
	m68k_bus_select(NULL);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x101000, 0x11ffff, s_m->ram + 0x1000, sizeof(s_m->ram) - 0x1000, 1, 1);
	m68k_bus_map(0x140000, 0x141fff, s_spr, sizeof(s_spr), 1, 1);
	m68k_bus_map(0x180000, 0x18ffff, s_scp->ram, sizeof(s_scp->ram), 1, 1);
	m68k_bus_map(0x200000, 0x20ffff, s_m->shared, sizeof(s_m->shared), 1, 1);
	m68k_bus_map(0x280000, 0x287fff, s_m->pal, sizeof(s_m->pal), 1, 1);
	m68k_bus_map(0x2c0000, 0x2c0fff, ten_dpram(), 0x1000, 1, 0);   // (written through ten_dpram_w)
	m68k_bus.read8 = a_read8;
	m68k_bus.read16 = a_read16;
	m68k_bus.write8 = a_write8;
	m68k_bus.write16 = a_write16;
	ten_config tc;
	tc.frame_rate_mhz = RATE_MHZ;
	tc.lines = LINES;
	if (ten_init(&tc)) {
		superchs_exit();
		return -1;
	}
	superchs_reset();
	cpu_switch(0);
	return 0;
}

static void superchs_exit(void)
{
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	ten_exit();
	m68k_bus_select(NULL);
	if (s_scp)
		tc0480scp_exit(s_scp);
	free(s_scp);
	free(s_snap_scp);
	s_scp = s_snap_scp = NULL;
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
	if (s_spin[n] || (n == 1 && s_sub_reset)) {
		s_debt[n] = 0;
		return;
	}
	int want = cycles - s_debt[n];
	if (want <= 0) {
		s_debt[n] = -want;
		return;
	}
	cpu_switch(n);
	int used = m68k_execute(want);
	s_debt[n] = s_spin[n] ? 0 : used - want;
}

static void superchs_frame(void)
{
	rbx_audio.frame_mhz = RATE_MHZ;
	ten_frame_begin();
	for (int line = 0; line < LINES; line++) {
		run_cpu(0, rbx_line_cycles(&s_frac[0], 20000000, RATE_MHZ, LINES));
		run_cpu(1, rbx_line_cycles(&s_frac[1], 16000000, RATE_MHZ, LINES));
		if (adc0808_advance(&s_adc, rbx_line_cycles(&s_adc_frac, 500000, RATE_MHZ, LINES))) {
			s_adc.sar = adc_input(s_adc.addr);
			cpu_line(0, 3, 1);   // eoc_ff_callback
			s_spin[0] = 0;
		}
		ten_line();
	}
	ten_frame_end();
	vblank_capture();
	cpu_hold(0, 2);
	cpu_hold(1, 4);
	s_spin[0] = s_spin[1] = 0;
	cpu_switch(0);
}

static int superchs_state(void *ctx, int load)
{
	if (m68k_context_size() > sizeof(s_ctx[0]))
		return -1;
	cpu_switch(0);
	m68k_get_context(s_ctx[0]);
	uint32_t irq[4] = { m68k_bus.irq_pending, m68k_bus.irq_asserted, s_bus[1].irq_pending, s_bus[1].irq_asserted };
	uint64_t fr[3] = { s_frac[0], s_frac[1], s_adc_frac };
	int misc[5] = { s_debt[0], s_debt[1], s_spin[0], s_spin[1], s_sub_reset };
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpua", s_ctx[0], m68k_context_size());
	rc |= rbx_state_io(ctx, "cpub", s_ctx[1], m68k_context_size());
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "mem", s_m, sizeof(*s_m));
	rc |= rbx_state_io(ctx, "spr", s_spr, sizeof(s_spr));
	rc |= rbx_state_io(ctx, "nio", s_nio, sizeof(s_nio));
	rc |= rbx_state_io(ctx, "scp", s_scp->ram, sizeof(s_scp->ram));
	rc |= rbx_state_io(ctx, "scpc", s_scp->ctrl, sizeof(s_scp->ctrl));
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
		s_bus[1].irq_pending = irq[2];
		s_bus[1].irq_asserted = irq[3];
		m68k_bus_update_irq();
		s_frac[0] = fr[0];
		s_frac[1] = fr[1];
		s_adc_frac = fr[2];
		s_debt[0] = misc[0];
		s_debt[1] = misc[1];
		s_spin[0] = misc[2];
		s_spin[1] = misc[3];
		s_sub_reset = misc[4];
		tc0480scp_post_load(s_scp);
	}
	return 0;
}

static int superchs_save(void *ctx) { return superchs_state(ctx, 0); }
static int superchs_load(void *ctx) { return superchs_state(ctx, 1); }
static int superchs_supported(const char *machine) { return !strcmp(machine, "superchs") || !strcmp(machine, "chase3"); }

const rbx_driver rbx_drv_superchs = { "Super Chase", superchs_init, superchs_exit, superchs_reset, superchs_frame,
                                      superchs_save, superchs_load, superchs_supported, superchs_render };
