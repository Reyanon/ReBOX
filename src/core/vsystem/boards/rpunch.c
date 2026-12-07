/*  Video System Rabbit Punch / Rabio Lepus and Super Volleyball. Ported from MAME 0.289 src/mame/vsystem/rpunch.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles).
    A 68000 at 8 MHz (its IRQ 1 only from the GGA's CRTC timer: register 0x0b, at every vblank or twice a frame); two
    8x8 tile layers of 512x512 in columns (the second: pen 15 transparent), 16x32 sprites behind the second layer below
    the "priority point", Rabbit Punch's 512x256 4-bit bitmap over all; a palette of 1024 xRGB 555. A Z80 at 4 MHz with
    a YM2151 and a uPD7759 (its IRQ: the YM2151's or'ed with the sound latch's). The bootleg svolleybl is left out.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/upd7759.h"
#include "../../video/decoband.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 8000000
#define Z80_CLOCK 4000000
#define FPS_MHZ 60000
#define LINES 224
#define VX0 8
#define VX1 295
#define VY0 0
#define VY1 215
#define VIS_W (VX1 - VX0 + 1)
#define VIS_H (VY1 - VY0 + 1)
#define PAL_N 1024
#define BANDS 8
#define MAX_OPS 256

static int s_svolley;              // no bitmap, sprite palette 0x080, sprite x - 4, the first layer's scrolldx 8
static uint8_t *s_rom, *s_zrom, *s_upd_rom;
static uint32_t s_rom_size, s_zrom_size, s_upd_size;
static vsg_t s_tiles[2], s_sprg;
static int s_ports[4];   // P1 P2 SERVICE DSW
static z80 s_z80;
static int s_ym_irq, s_zline;
static upd7759_t s_upd;
static int32_t *s_mix, *s_tmp;
static int s_mix_n, s_mix_cap;

// ---- the state (saved) ----
static struct rpunch_state {   // (on the heap while the game runs, ADR-040)
	uint8_t pixmap[0x10000];      // 0x040000-0x04ffff: 512x256 pixels of 4 bits, two a byte (pixmap_r / pixmap_w)
	uint16_t ram[0x2000];         // 0x0fc000-0x0fffff
	uint16_t spr[0x800];          // 0x060000-0x060fff
	uint16_t vram[0x2000];        // 0x080000-0x083fff
	uint16_t pal[0x400];          // 0x0a0000-0x0a07ff
	uint16_t scroll[4], videoflags;
	uint8_t sprite_num, sprite_pri, gga_addr, crtc_param, upd_bank;
	uint8_t latch, pending;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t vram[2][0x1000];    // (in rows: the tilemaps scan columns)
	uint8_t pixmap[0x10000];
	int bitmap, colourbase;
	int32_t rowscroll[2];
	vsg_layer lay[2];
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
static int s_pal_valid;
static uint8_t *s_pri;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- the sound latch (generic_latch_8, read clears; its flag or'ed into the Z80's IRQ) ----
static void z80_catchup(void)
{
	const uint64_t now = b.z80_target + (uint64_t)rbx_muldiv((uint32_t)m68k_cycles_run(), Z80_CLOCK / 1000, CPU_CLOCK / 1000);
	if ((long)(s_z80.cyc - (unsigned long)now) < 0)
		z80_run(&s_z80, (unsigned long)now, &s_zline, 0);
}
static void latch_w(uint8_t v)
{
	z80_catchup();
	b.latch = v;
	b.pending = 1;
	s_zline = s_ym_irq | b.pending;
}

// ---- the 68000 ----
static uint16_t port(int i) { return s_ports[i] >= 0 ? (uint16_t)rbx_port_read(s_ports[i]) : 0; }

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a & ~0xfffffu)   // (a mirror of global_mask(0xfffff): the first one's map or handlers)
		return (uint16_t)m68k_read_memory_16(a & 0xfffff);
	if (!s_svolley && a >= 0x040000 && a < 0x050000)
		return (uint16_t)(b.pixmap[a - 0x040000] << 8 | b.pixmap[a - 0x040000 + 1]);
	switch (a) {
	case 0x0c0018: return (uint16_t)((port(0) & 0xff) | (port(2) & 0xff) << 8);
	case 0x0c001a: return (uint16_t)((port(1) & 0xff) | (port(2) & 0xff) << 8);
	case 0x0c001c: return port(3);
	case 0x0c001e: z80_catchup(); return b.pending;
	}
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	a &= 0xffffff;
	if (a & ~0xfffffu)
		return (uint8_t)m68k_read_memory_8(a & 0xfffff);
	if (!s_svolley && a >= 0x040000 && a < 0x050000)
		return b.pixmap[a - 0x040000];
	const uint16_t w = main_r16(a);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static inline void combine(uint16_t *p, uint16_t d, uint16_t m) { *p = (uint16_t)((*p & ~m) | (d & m)); }
static void gga_data_w(int reg, uint8_t d)
{
	if (reg == 0x0b)
		b.crtc_param = d == 0xc0 ? 2 : 1;   // (the timer from the next vblank start)
}
static void main_w(uint32_t a, uint16_t d, uint16_t m)
{
	a &= 0xfffffe;
	if (a & ~0xfffffu) {   // (a mirror: as main_r16)
		if (m == 0xffff)
			m68k_write_memory_16(a & 0xfffff, d);
		else if (m == 0x00ff)
			m68k_write_memory_8((a & 0xfffff) | 1, d & 0xff);
		else
			m68k_write_memory_8(a & 0xfffff, d >> 8);
		return;
	}
	if (!s_svolley && a >= 0x040000 && a < 0x050000) {
		if (m & 0xff00) b.pixmap[a - 0x040000] = (uint8_t)(d >> 8);
		if (m & 0x00ff) b.pixmap[a - 0x040000 + 1] = (uint8_t)d;
	} else if (a >= 0x0c0000 && a < 0x0c0008) {
		if (m == 0xffff)
			b.scroll[(a - 0x0c0000) >> 1] = d & 0x1ff;
	} else if (a == 0x0c0008 || a == 0x0c0028) {   // the GGA (0x0c0009 its data, 0x0c0029 its address)
		if (m & 0x00ff) {
			if (a & 0x20)
				b.gga_addr = d & 0x0f;
			else
				gga_data_w(b.gga_addr, (uint8_t)d);
		}
	} else if (a == 0x0c000c)
		combine(&b.videoflags, d, m);
	else if (a == 0x0c000e) {
		if (m & 0x00ff)
			latch_w((uint8_t)d);
	} else if (a == 0x0c0010) {
		if (m & 0x00ff)
			b.sprite_num = d & 0x3f;
	} else if (a == 0x0c0012) {
		if (m & 0x00ff)
			b.sprite_pri = d & 0x3f;
	}
}
static void main_w16(uint32_t a, uint16_t v) { main_w(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		main_w(a, v, 0x00ff);
	else
		main_w(a, (uint16_t)(v << 8), 0xff00);
}

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x03ffff, s_rom, 0x40000, 1, 0);
	m68k_bus_map(0x060000, 0x060fff, b.spr, 0x1000, 1, 1);
	m68k_bus_map(0x080000, 0x083fff, b.vram, 0x4000, 1, 1);
	m68k_bus_map(0x0a0000, 0x0a07ff, b.pal, 0x800, 1, 1);
	m68k_bus_map(0x0fc000, 0x0fffff, b.ram, 0x4000, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
}

// ---- the Z80 ----
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xf000)
		return a < s_zrom_size ? s_zrom[a] : 0;
	if (a >= 0xf800)
		return b.zram[a - 0xf800];
	if (a == 0xf000 || a == 0xf001)
		return rbx_ym_read(0, a & 1);
	if (a == 0xf200) {
		b.pending = 0;
		s_zline = s_ym_irq | b.pending;
		return b.latch;
	}
	return 0;
}
static void upd_bank(void)
{
	const uint32_t o = (uint32_t)b.upd_bank * 0x20000;
	s_upd.rom = s_upd_rom && o < s_upd_size ? s_upd_rom + o : s_upd_rom;
	s_upd.rom_size = s_upd_rom ? (s_upd_size - o < 0x20000 ? s_upd_size - o : 0x20000) : 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xf800)
		b.zram[a - 0xf800] = v;
	else if (a == 0xf000 || a == 0xf001)
		rbx_ym_write(0, a & 1, v);
	else if (a == 0xf400) {
		b.upd_bank = v & 1;
		upd_bank();
		upd7759_reset_w(&s_upd, (v >> 7) & 1);
	} else if (a == 0xf600) {
		upd7759_port_w(&s_upd, v);
		upd7759_start_w(&s_upd, 0);
		upd7759_start_w(&s_upd, 1);
	}
}
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }
static void ym_irq(int state)
{
	s_ym_irq = state;
	s_zline = s_ym_irq | b.pending;
}
static const uint8_t *s_zmap[256];
static void z_start(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0xf0 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	z80_init(&s_z80);
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.read_map = s_zmap;
}

// ---- the video ----
static void vblank(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < PAL_N; i++) {
		const uint16_t v = b.pal[i];
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;
		s_snap->pens[i] = (uint32_t)(pal5((v >> 10) & 31) << 16 | pal5((v >> 5) & 31) << 8 | pal5(v & 31));
	}
	s_pal_valid = 1;
	const uint16_t f = b.videoflags;
	for (int l = 0; l < 2; l++) {
		uint16_t *d = s_snap->vram[l];
		const uint16_t *s = b.vram + l * 0x1000;
		for (int col = 0; col < 64; col++)
			for (int row = 0; row < 64; row++)
				d[row * 64 + col] = s[col * 64 + row];
		vsg_layer *y = &s_snap->lay[l];
		memset(y, 0, sizeof(*y));
		y->vram = d;
		y->gfx = &s_tiles[l];
		y->cols = y->rows = 64;
		const int hi = l == 0 ? (f & 0x0400) : (f & 0x0800);
		y->code_mask = hi ? 0x0fff : 0x1fff;
		y->bank_shift = 13;
		y->bank_mask = 0;
		y->bank[0] = hi ? 0x2000 : 0;
		y->color_shift = 13;
		y->color_add = l == 0 ? (f & 0x0010) >> 1 : (f & 0x0020) >> 2;
		y->opaque = l == 0;
		y->priority = (uint8_t)(l + 1);
		y->dx = l == 0 && s_svolley ? 8 : 0;
		y->scrollrows = 1;
		s_snap->rowscroll[l] = b.scroll[l * 2 + 1];
		y->rowscroll = &s_snap->rowscroll[l];
		y->colscroll = b.scroll[l * 2];
		y->xextent = VX1 + VX0 + 1;
		y->yextent = VY1 + VY0 + 1;
	}
	s_snap->bitmap = !s_svolley;
	if (!s_svolley)
		memcpy(s_snap->pixmap, b.pixmap, sizeof(b.pixmap));
	s_snap->colourbase = 512 + ((f & 0x000f) << 4);
	// draw_sprites
	vsg_oplist *o = &s_snap->ol;
	o->n = 0;
	const int sprpal = s_svolley ? 0x080 : 0x300, xoffs = s_svolley ? -4 : 0;
	for (int offs = b.sprite_num; offs > 0;) {
		offs--;
		const uint16_t *r = b.spr + (offs << 2);
		const uint32_t pmask = offs < b.sprite_pri ? 0xcccc : 0;   // (GFX_PMASK_2: behind the second layer)
		const uint32_t code = r[1] & 0x7ff;
		int x = (r[2] & 0x1ff) + 8;
		int y = 513 - (r[0] & 0x1ff);
		const int xflip = (r[1] & 0x1000) != 0, yflip = (r[1] & 0x0800) != 0;
		const uint32_t color = (uint32_t)(((r[1] >> 13) & 7) | ((f & 0x0040) >> 3));
		if (x > VX1) x -= 512;
		if (y > VY1) y -= 512;
		x += xoffs;
		if (x > VX1 || x + 15 < VX0 || y > VY1 || y + 31 < VY0 || o->n >= o->cap)
			continue;
		vsg_op *p = &o->ops[o->n++];
		p->sx = (int16_t)x;
		p->sy = (int16_t)y;
		p->gfx = 0;
		p->flags = (uint8_t)((xflip ? 1 : 0) | (yflip ? 2 : 0) | 4);
		p->color = (uint16_t)(color + (uint32_t)sprpal / 16);
		p->code = code;
		p->zx = p->zy = 0x10000;
		p->pmask = pmask;
	}
	rbx_video_frame_done();
}

static void band(int j)
{
	const int y0 = VY0 + VIS_H * j / BANDS, y1 = VY0 + VIS_H * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VY0) * pitch;
		uint8_t *p = s_pri + (y - VY0) * pitch;
		memset(p, 0, VIS_W);
		vsg_layer_line(&s_snap->lay[0], y, VX0, VX1, d, p);
		vsg_layer_line(&s_snap->lay[1], y, VX0, VX1, d, p);
	}
	const vsg_target t = { rbx_video.bitmap, s_pri, pitch, VX0, VY0, VX0, VX1, y0, y1 };
	vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
	if (s_snap->bitmap)   // draw_bitmap
		for (int y = y0; y <= y1; y++) {
			uint16_t *d = rbx_video.bitmap + (y - VY0) * pitch;
			const uint8_t *src = s_snap->pixmap + (y & 0xff) * 256;
			const uint16_t cb = (uint16_t)s_snap->colourbase;
			for (int x = VX0; x <= VX1; x++) {
				const int px = (x + 4) & 0x1ff;
				const uint8_t v = src[px >> 1];
				const uint8_t pix = (px & 1) ? (v & 0x0f) : (v >> 4);
				if (pix != 0xf)
					d[x - VX0] = (uint16_t)(cb + pix);
			}
		}
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int rp_help(int helper) { return decoband_help(&s_bands, helper); }

static void rp_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

// ---- the frame ----
static void rp_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VY1 + 1) {
			vblank();
			if (b.crtc_param)
				m68k_bus_hold_irq(1);   // (crtc_interrupt_gen)
		} else if (b.crtc_param == 2 && line == (VY1 + 1 + LINES / 2) % LINES)
			m68k_bus_hold_irq(1);
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zline, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 4000000, FPS_MHZ, LINES);
		const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (n > 0) {
			upd7759_render(&s_upd, s_tmp, n);
			for (int i = 0; i < n; i++)
				s_mix[s_mix_n + i] += s_tmp[i] / 2;
			s_mix_n += n;
		}
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void rp_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memset(b.pixmap, 0xff, sizeof(b.pixmap));   // (machine_start: the pixmap filled with 0xf)
	map_mem();
	z_start();
	s_ym_irq = s_zline = 0;
	rbx_ym_reset(0);
	upd_bank();
	upd7759_reset(&s_upd);
	s_pal_valid = 0;
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void rp_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	vsg_free(&s_tiles[0]);
	vsg_free(&s_tiles[1]);
	vsg_free(&s_sprg);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix);
	free(s_tmp);
	s_mix = s_tmp = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int rp_supported(const char *machine) { return !strcmp(machine, "rpunch") || !strcmp(machine, "svolley"); }

static int rp_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct rpunch_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_svolley = !strcmp(g->machine, "svolley");
	uint32_t t1 = 0, t2 = 0, ssz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_upd_rom = rbx_region("upd", &s_upd_size);
	uint8_t *tiles1 = rbx_region("tiles1", &t1), *tiles2 = rbx_region("tiles2", &t2), *spr = rbx_region("sprites", &ssz);
	if (!s_rom || s_rom_size < 0x40000 || !s_zrom || !tiles1 || !tiles2 || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	memset(s_tiles, 0, sizeof(s_tiles));
	memset(&s_sprg, 0, sizeof(s_sprg));
	vsg_layout sl;
	memset(&sl, 0, sizeof(sl));
	sl.w = 16;
	sl.h = 32;
	sl.planes = 4;
	for (int p = 0; p < 4; p++)
		sl.planeoffs[p] = (uint32_t)p;
	for (int x = 0; x < 16; x++)   // STEP4(3*4,-4), STEP4(7*4,-4), STEP4(11*4,-4), STEP4(15*4,-4)
		sl.xoffs[x] = (uint32_t)((x / 4) * 16 + 12 - (x % 4) * 4);
	for (int y = 0; y < 32; y++)
		sl.yoffs[y] = (uint32_t)y * 64;
	sl.charinc = 16 * 32 * 4;
	if (vsg_packed(&s_tiles[0], tiles1, t1, 8, 0, 0, 16) || vsg_packed(&s_tiles[1], tiles2, t2, 8, 0, 256, 16) ||
	    vsg_decode(&s_sprg, &sl, spr, ssz, 0, ssz / 256, 0, 64)) {
		rbx_fail("%s: out of memory", g->set);
		rp_exit();
		return -1;
	}
	static const char *const tags[4] = { "P1", "P2", "SERVICE", "DSW" };
	for (int i = 0; i < 4; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2151;
	yc.clock = 4000000;
	yc.gain[0] = yc.gain[1] = 128;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		rp_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_tmp || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N) ||
	    !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1))) {
		rbx_fail("%s: out of memory", g->set);
		rp_exit();
		return -1;
	}
	upd7759_init(&s_upd, s_upd_rom, s_upd_size, 640000, rbx_ym_rate(0));
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	rp_reset();
	return 0;
}

static int rp_state(void *ctx, int load)
{
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (load)
		rbx_video_wait_idle();
	else
		m68k_get_context(cpu);
	uint32_t irq = m68k_bus_irq_pending();
	z80 z = s_z80;
	int lines[2] = { s_ym_irq, s_zline };
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "rpunch", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", lines, sizeof(lines));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= upd7759_state(&s_upd, ctx, load, "upd");
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		s_ym_irq = lines[0];
		s_zline = lines[1];
		upd_bank();
		s_pal_valid = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int rp_save(void *ctx) { return rp_state(ctx, 0); }
static int rp_load(void *ctx) { return rp_state(ctx, 1); }

const rbx_driver rbx_drv_rpunch = { "Video System Rabbit Punch", rp_init, rp_exit, rp_reset, rp_frame, rp_save, rp_load,
                                    rp_supported, rp_render, rp_help };
