/*  Gunbuster, ported from MAME src/mame/taito/gunbustr.cpp (BSD-3-Clause, copyright-holders: Bryan McPhail,
    David Graves) and gunbustr_link.cpp (BSD-3-Clause, copyright-holders: Vas Crabb; only its RAM: the link is off).
    Main CPU 68EC020 (Musashi), TC0510NIO I/O (src/mame/taito/taitoio.cpp), EEPROM 93C46, ADC0809 light guns
    (machine/adc0808.h), TC0480SCP tilemaps (video/tc0480scp.c), zoomed 16x16 sprite chunks built into 32x32 / 64x64
    sprites through the sprite map ROM (video/zoomgfx.c); sound: Taito EN board (machine/taito_en.c).
    The screen is mirrored horizontally (MAME ORIENTATION_FLIP_X), here in render().
    Light guns: MAME 1P_VRH / 1P_VRV / 2P_VRH / 2P_VRV ports (the core moves them: pointing device or d-pad).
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
#define MAIN_CLOCK 16000000
#define SCREEN_W 320
#define VIS_Y0 16
#define VIS_Y1 255
#define VIS_H (VIS_Y1 - VIS_Y0 + 1)
#define MAX_SPR 0x4000

static uint8_t *s_rom;
static uint32_t s_rom_size;
static const uint16_t *s_sprmap;   // (little-endian words: ROM_REGION16_LE)
static uint32_t s_sprmap_words;
static uint8_t (*s_ram_hp)[0x20000];
#define s_ram (*s_ram_hp)
static uint16_t s_spr[0x1000];     // 0x300000-0x301fff
static uint16_t s_pal[0x1000];     // 0x900000-0x901fff
static uint8_t s_link[0x1000];     // 0xc00000-0xc007ff (one 4KB block, mirrored)
static uint8_t s_nio[8];
static tc0480scp_t *s_scp, *s_snap_scp;
static zoomgfx_t s_gfx;
static eeprom93c46_t s_eeprom;
static char s_nv_path[512];
static adc0808_t s_adc;
static int s_port[8], s_port_gun[4];
static int s_gunbustrj;
static uint64_t s_cpu_frac, s_adc_frac;
static struct {
	uint16_t spr[0x1000];
	uint16_t pal[0x1000];
} *s_snap;
static uint8_t *s_pribuf;

typedef struct { uint32_t code, color; int flipx, flipy, x, y, zx, zy; uint32_t primask; } tempsprite_t;
static tempsprite_t *s_list;

// ---- TC0510NIO (taitoio.cpp): 0 EXTRA, 2 INPUTS, 3 SPECIAL (EEPROM DO at bit 7), 4 coin latch, 7 SYSTEM ----
static uint8_t nio_read(int o)
{
	switch (o) {
	case 0: return (uint8_t)rbx_port_read(s_port[0]);
	case 1: return 0;
	case 2: return (uint8_t)rbx_port_read(s_port[2]);
	case 3:
		rbx_port_custom(s_port[3], 0x80, eeprom_do(&s_eeprom) ? 0x80 : 0);
		return (uint8_t)rbx_port_read(s_port[3]);
	case 4: return s_nio[4];
	case 7: return (uint8_t)rbx_port_read(s_port[7]);
	}
	return 0xff;
}

static void nio_write(int o, uint8_t v)
{
	s_nio[o & 7] = v;
	if (o == 3)   // EEPROM: bit 4 chip select, bit 5 clock, bit 6 data in
		eeprom_write_lines(&s_eeprom, (v >> 4) & 1, (v >> 5) & 1, (v >> 6) & 1);
	// 0: watchdog (kicked by the game), 4: coin counters / lockout
}

// byte devices on the 32-bit bus (MAME u8 handlers: every byte lane, offset = byte address)
static uint8_t dev_read8(uint32_t a)
{
	if (a >= 0x400000 && a <= 0x400007) return nio_read((int)(a & 7));
	if (a >= 0x500000 && a <= 0x500007) {
		uint8_t v = adc0808_data_r(&s_adc);
		m68k_bus_set_line(5, 0);   // (the EOC flip-flop cleared)
		return v;
	}
	return 0xff;   // (unmap_value_high)
}

static void dev_write8(uint32_t a, uint8_t v)
{
	if (a >= 0x400000 && a <= 0x400007) { nio_write((int)(a & 7), v); return; }
	if (a >= 0x500000 && a <= 0x500007) { adc0808_start(&s_adc, (int)(a & 7)); return; }
	if (a >= 0x390000 && a <= 0x3907ff) {
		ten_dpram_w((a - 0x390000) & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
		return;
	}
	// 0x380000: motor / lamps
}

static uint16_t main_read16(uint32_t a)
{
	if (a >= 0x830000 && a <= 0x83002f) return tc0480scp_ctrl_r(s_scp, (int)((a - 0x830000) >> 1));
	return (uint16_t)(dev_read8(a) << 8 | dev_read8(a + 1));
}

static uint8_t main_read8(uint32_t a)
{
	if (a >= 0x830000 && a <= 0x83002f) {
		uint16_t v = tc0480scp_ctrl_r(s_scp, (int)((a - 0x830000) >> 1));
		return (uint8_t)((a & 1) ? v : v >> 8);
	}
	return dev_read8(a);
}

static void main_write16(uint32_t a, uint16_t v)
{
	if (a >= 0x830000 && a <= 0x83002f) { tc0480scp_ctrl_w(s_scp, (int)((a - 0x830000) >> 1), v, 0xffff); return; }
	if (a >= 0x390000 && a <= 0x3907ff) { ten_dpram_w(a - 0x390000, v, 0xffff); return; }
	dev_write8(a, (uint8_t)(v >> 8));
	dev_write8(a + 1, (uint8_t)v);
}

static void main_write8(uint32_t a, uint8_t v)
{
	if (a >= 0x830000 && a <= 0x83002f) {
		tc0480scp_ctrl_w(s_scp, (int)((a - 0x830000) >> 1), (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
		return;
	}
	dev_write8(a, v);
}

// ---- video (MAME gunbustr.cpp draw_sprites / screen_update) ----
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
		color |= 0x80;
		if (!tilenum)
			continue;
		flipy = !flipy;
		zoomx += 1;
		zoomy += 1;
		y += y_offs;
		if (flipy)
			y += 0x80 - zoomy;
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
		zoomgfx_draw(&s_gfx, &t, s->code, s->color * 16, s->flipx, s->flipy, s->x, s->y, (uint32_t)s->zx, (uint32_t)s->zy,
		             1, s->primask | 1u << 31);   // (MAME prio_zoom_transpen: pmask | 1 << 31)
	}
}

static void gunbustr_render(void)
{
	for (int i = 0; i < 4096; i++) {   // xRGB_555
		uint16_t d = s_snap->pal[i];
		int r = (d >> 10) & 31, g = (d >> 5) & 31, b = d & 31;
		rbx_video.palette[i] = (uint32_t)(((r << 3) | (r >> 2)) << 16 | ((g << 3) | (g >> 2)) << 8 | ((b << 3) | (b >> 2)));
	}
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
	memcpy(s_snap->pal, s_pal, sizeof(s_pal));
	tc0480scp_copy(s_snap_scp, s_scp);
	rbx_video_frame_done();
}

// ---- init / frame ----
static void gunbustr_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_spr, 0, sizeof(s_spr));
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_link, 0, sizeof(s_link));
	memset(s_nio, 0, sizeof(s_nio));
	rbx_video_wait_idle();
	tc0480scp_reset(s_scp);
	adc0808_reset(&s_adc);
	ten_reset(1);
	ten_set_reset_line(0);   // (the sound CPU runs from power on)
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	s_cpu_frac = s_adc_frac = 0;
}

static void gunbustr_exit(void);

static int gunbustr_init(const rbx_game *g)
{
	if (!s_ram_hp && !(s_ram_hp = calloc(1, sizeof(*s_ram_hp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_gunbustrj = !strcmp(g->machine, "gunbustrj");
	uint32_t ssize = 0, gsize = 0, msize = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	uint8_t *scp_gfx = rbx_region("tc0480scp", &gsize);
	uint8_t *spr = rbx_region("sprites", &ssize);
	s_sprmap = (const uint16_t *)rbx_region("spritemap", &msize);
	s_sprmap_words = msize / 2;
	if (!s_rom || !scp_gfx || !spr || !s_sprmap) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	s_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap_scp = (tc0480scp_t *)calloc(1, sizeof(tc0480scp_t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_list = (tempsprite_t *)malloc(sizeof(tempsprite_t) * MAX_SPR);
	if (!s_scp || !s_snap_scp || !s_snap || !s_list || tc0480scp_init(s_scp, scp_gfx, gsize) ||
	    zoomgfx_decode(&s_gfx, spr, ssize, ZGFX_16x16_PLANAR64)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		gunbustr_exit();
		return -1;
	}
	s_scp->x_offset = 0x20;   // set_offsets(0x20, 0x08), set_offsets_tx(-1, -1), set_offsets_flip(-1, 0)
	s_scp->y_offset = 0x08;
	s_scp->text_xoffs = -1;
	s_scp->text_yoffs = -1;
	s_scp->flip_xoffs = -1;
	s_scp->flip_yoffs = 0;
	*s_snap_scp = *s_scp;
	s_snap_scp->owned = NULL;
	static const char *const tags[8] = { "EXTRA", 0, "INPUTS", "SPECIAL", 0, 0, 0, "SYSTEM" };
	for (int i = 0; i < 8; i++)
		s_port[i] = tags[i] ? rbx_port_find(tags[i]) : -1;
	static const char *const gtags[4] = { "1P_VRH", "1P_VRV", "2P_VRH", "2P_VRV" };
	for (int i = 0; i < 4; i++)
		s_port_gun[i] = rbx_port_find(gtags[i]);
	// EEPROM: factory contents from the set, then the saved NVRAM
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
	if (rbx_video_setup(SCREEN_W, VIS_H, 4096)) {
		gunbustr_exit();
		return -1;
	}
	s_pribuf = (uint8_t *)calloc((size_t)rbx_video.pitch, VIS_H);
	if (!s_pribuf) {
		gunbustr_exit();
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68EC020);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x200000, 0x21ffff, s_ram, sizeof(s_ram), 1, 1);
	m68k_bus_map(0x300000, 0x301fff, s_spr, sizeof(s_spr), 1, 1);
	m68k_bus_map(0x390000, 0x390fff, ten_dpram(), 0x1000, 1, 0);   // (written through ten_dpram_w)
	m68k_bus_map(0x800000, 0x80ffff, s_scp->ram, sizeof(s_scp->ram), 1, 1);
	m68k_bus_map(0x900000, 0x901fff, s_pal, sizeof(s_pal), 1, 1);
	m68k_bus_map(0xc00000, 0xc03fff, s_link, 0x800, 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	ten_config tc;
	tc.frame_rate_mhz = RATE_MHZ;
	tc.lines = LINES;
	if (ten_init(&tc)) {
		gunbustr_exit();
		return -1;
	}
	gunbustr_reset();
	return 0;
}

static void gunbustr_exit(void)
{
	if (s_nv_path[0] && s_eeprom.dirty)
		eeprom_save(&s_eeprom, s_nv_path);
	s_nv_path[0] = 0;
	ten_exit();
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
	free(s_ram_hp);
	s_ram_hp = NULL;
}

static void gunbustr_frame(void)
{
	rbx_audio.frame_mhz = RATE_MHZ;
	ten_frame_begin();
	for (int line = 0; line < LINES; line++) {
		m68k_execute(rbx_line_cycles(&s_cpu_frac, MAIN_CLOCK, RATE_MHZ, LINES));
		if (adc0808_advance(&s_adc, rbx_line_cycles(&s_adc_frac, 500000, RATE_MHZ, LINES))) {
			int ch = s_adc.addr;
			s_adc.sar = ch < 4 ? (uint8_t)rbx_port_read(s_port_gun[ch]) : 0xff;
			m68k_bus_set_line(5, 1);   // eoc_ff_callback
		}
		ten_line();
	}
	ten_frame_end();
	// vblank (line 256 = the frame's end: vblank_time 0)
	vblank_capture();
	m68k_bus_hold_irq(4);
}

static int gunbustr_state(void *ctx, int load)
{
	uint8_t cpu[1024];
	uint32_t csize = m68k_context_size();
	if (csize > sizeof(cpu))
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	uint64_t fr[2] = { s_cpu_frac, s_adc_frac };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, 4);
	rc |= rbx_state_io(ctx, "irqline", &m68k_bus.irq_asserted, sizeof(m68k_bus.irq_asserted));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "spr", s_spr, sizeof(s_spr));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "link", s_link, sizeof(s_link));
	rc |= rbx_state_io(ctx, "nio", s_nio, sizeof(s_nio));
	rc |= rbx_state_io(ctx, "scp", s_scp->ram, sizeof(s_scp->ram));
	rc |= rbx_state_io(ctx, "scpc", s_scp->ctrl, sizeof(s_scp->ctrl));
	rc |= rbx_state_io(ctx, "eeprom", &s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "adc", &s_adc, sizeof(s_adc));
	rc |= rbx_state_io(ctx, "frac", fr, sizeof(fr));
	rc |= ten_state(ctx, load);
	if (rc)
		return -1;
	if (load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
		s_cpu_frac = fr[0];
		s_adc_frac = fr[1];
		tc0480scp_post_load(s_scp);
	}
	return 0;
}

static int gunbustr_save(void *ctx) { return gunbustr_state(ctx, 0); }
static int gunbustr_load(void *ctx) { return gunbustr_state(ctx, 1); }
static int gunbustr_supported(const char *machine) { return !strcmp(machine, "gunbustr") || !strcmp(machine, "gunbustrj"); }

const rbx_driver rbx_drv_gunbustr = { "Gunbuster", gunbustr_init, gunbustr_exit, gunbustr_reset, gunbustr_frame,
                                      gunbustr_save, gunbustr_load, gunbustr_supported, gunbustr_render };
