/*  Video System Tail to Nose / Super Formula. Ported from MAME 0.289 src/mame/vsystem/tail2nos.cpp (BSD-3-Clause,
    copyright-holders: Nicola Salmoria).
    A 68000 at 10 MHz; a K051316 (the road: 16x16 tiles of 4 bpp from 128 KB of the 68000's RAM, rotated and zoomed,
    opaque), 16x32 sprites (unzoomed, in list order), an 8x8 text layer of 512x256 (pen 15 transparent) over them; a
    palette of 2048 xRGB 555. A Z80 at 5 MHz with a YM2608 (its port B: the Z80's bank). The ACIA 6850 of the link
    play is idle (nothing on its port); the GGA is written but changes nothing.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decoband.h"
#include "../../video/k051316.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 10000000
#define Z80_CLOCK 5000000
#define FPS_MHZ 60000
#define LINES 256
#define VX0 0
#define VX1 319
#define VY0 8
#define VY1 247
#define VIS_W (VX1 - VX0 + 1)
#define VIS_H (VY1 - VY0 + 1)
#define PAL_N 2048
#define BANDS 8
#define MAX_OPS 512

static uint8_t *s_rom, *s_user1, *s_user2, *s_zrom;
static uint32_t s_rom_size, s_user1_size, s_user2_size, s_zrom_size;
static vsg_t s_chars, s_sprg;
static k051316_t s_k;
static int s_ports[3];   // IN0 IN1 DSW
static z80 s_z80;
static int s_zirq;
static const uint8_t *s_zmap[256];
static int32_t *s_mix_l, *s_mix_r;
static int s_mix_n, s_mix_cap;
static uint8_t s_dirty[1024];   // the K051316 tiles rewritten since the last vblank
static int s_ndirty;

// ---- the state (saved) ----
static struct tail2nos_state {   // (on the heap while the game runs, ADR-040)
	uint16_t zoom[0x10000];         // 0x400000-0x41ffff (the K051316's tiles)
	uint16_t ram[0x2000];           // 0xff8000-0xffbfff
	uint16_t spr[0x180];            // 0xffc000-0xffc2ff
	uint16_t ram2[0x680];           // 0xffc300-0xffcfff
	uint16_t vram[0x800];           // 0xffd000-0xffdfff
	uint16_t pal[0x800];            // 0xffe000-0xffefff
	uint8_t txbank, txpal, video_en, flip;
	uint8_t latch, pending, zbank;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint32_t pens[PAL_N];
	uint16_t vram[0x800];
	k051316_t k;
	int video_en;
	int32_t rowscroll;
	vsg_layer lay;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
static int s_pal_valid;
static uint8_t *s_pri;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- the sound latch (the pending read waits for the Z80: MAME's retry_access) ----
static void z80_catchup(void)
{
	const uint64_t now = b.z80_target + (uint64_t)rbx_muldiv((uint32_t)m68k_cycles_run(), Z80_CLOCK / 1000, CPU_CLOCK / 1000);
	if ((long)(s_z80.cyc - (unsigned long)now) < 0)
		z80_run(&s_z80, (unsigned long)now, &s_zirq, 0);
}
static void latch_w(uint8_t v)
{
	z80_catchup();
	b.latch = v;
	if (!b.pending)
		z80_gen_nmi(&s_z80);
	b.pending = 1;
}

// ---- the K051316 ----
static void zoom_cb(int chip, int *code, int *color)
{
	(void)chip;
	*code |= (*color & 0x03) << 8;
	*color = 32 + ((*color & 0x38) >> 3);
}
static void zoom_decode(uint32_t t)   // (charlayout4 from the RAM's bytes in the 68000's order)
{
	const uint16_t *w = b.zoom + t * 64;
	uint8_t *d = s_k.gfx + t * 256;
	for (int i = 0; i < 64; i++) {
		const uint16_t v = w[i];
		d[4 * i + 0] = (uint8_t)(v >> 12);
		d[4 * i + 1] = (uint8_t)((v >> 8) & 15);
		d[4 * i + 2] = (uint8_t)((v >> 4) & 15);
		d[4 * i + 3] = (uint8_t)(v & 15);
	}
}
static void zoom_mark(uint32_t word)
{
	const uint32_t t = word >> 6;
	if (!s_dirty[t]) {
		s_dirty[t] = 1;
		s_ndirty++;
	}
}

// ---- the 68000 ----
static uint16_t port(int i) { return s_ports[i] >= 0 ? (uint16_t)rbx_port_read(s_ports[i]) : 0xffff; }

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x500000 && a < 0x501000)
		return k051316_read(&s_k, (int)((a - 0x500000) >> 1));
	switch (a) {
	case 0xfff000: return port(0);
	case 0xfff002: return port(1);
	case 0xfff004: return port(2);
	case 0xfff008: z80_catchup(); return b.pending;
	case 0xfff030: return 0x02;   // (the ACIA's status: transmit data register empty)
	}
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a);
	return (uint8_t)((a & 1) ? w : w >> 8);
}
static inline void combine(uint16_t *p, uint16_t d, uint16_t m) { *p = (uint16_t)((*p & ~m) | (d & m)); }
static void gfxbank_w(uint8_t d)
{
	b.txbank = (uint8_t)(((d & 0x04) ? 2 : 0) | ((d & 0x01) ? 1 : 0));
	b.txpal = (d & 0x20) ? 7 : 3;
	b.video_en = (d >> 4) & 1;
	b.flip = (d >> 7) & 1;
}
static void main_w(uint32_t a, uint16_t d, uint16_t m)
{
	a &= 0xfffffe;
	if (a >= 0x400000 && a < 0x420000) {
		const uint32_t i = (a - 0x400000) >> 1;
		const uint16_t old = b.zoom[i];
		combine(&b.zoom[i], d, m);
		if (old != b.zoom[i])
			zoom_mark(i);
	} else if (a >= 0x500000 && a < 0x501000) {
		if (m & 0x00ff)
			k051316_write(&s_k, (int)((a - 0x500000) >> 1), (uint8_t)d);
	} else if (a >= 0x510000 && a < 0x510020) {
		if (m & 0x00ff)
			k051316_ctrl_w(&s_k, (int)((a - 0x510000) >> 1), (uint8_t)d);
	} else if (a == 0xfff000) {
		if (m & 0x00ff)
			gfxbank_w((uint8_t)d);
	} else if (a == 0xfff008) {
		if (m & 0x00ff)
			latch_w((uint8_t)d);
	}
	// (0xfff020: the GGA, 0xfff030: the ACIA)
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
	if (s_user1 && s_user1_size >= 0x80000)
		m68k_bus_map(0x200000, 0x27ffff, s_user1, 0x80000, 1, 0);
	if (s_user2 && s_user2_size >= 0x20000)
		m68k_bus_map(0x2c0000, 0x2dffff, s_user2, 0x20000, 1, 0);
	m68k_bus_map(0x400000, 0x41ffff, b.zoom, 0x20000, 1, 0);
	m68k_bus_map(0xff8000, 0xffbfff, b.ram, 0x4000, 1, 1);
	m68k_bus_map(0xffc000, 0xffc2ff, b.spr, 0x300, 1, 1);
	m68k_bus_map(0xffc300, 0xffcfff, b.ram2, 0xd00, 1, 1);
	m68k_bus_map(0xffd000, 0xffdfff, b.vram, 0x1000, 1, 1);
	m68k_bus_map(0xffe000, 0xffefff, b.pal, 0x1000, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
}

// ---- the Z80 ----
static void z_bank(void)
{
	for (int p = 0x80; p < 0x100; p++) {
		const uint32_t o = 0x10000 + (uint32_t)b.zbank * 0x8000 + (uint32_t)(p - 0x80) * 256;
		s_zmap[p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_read(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	if (a >= 0x7800 && a < 0x8000)
		return b.zram[a - 0x7800];
	return 0;
}
static void z_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x7800 && a < 0x8000)
		b.zram[a - 0x7800] = v;
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p == 0x07) return b.latch;
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x07) b.pending = 0;
	else if (p >= 0x08 && p <= 0x0b) rbx_ym_write(0, p & 3, v);
}
static void ym_irq(int state) { s_zirq = state; }
static void ym_port_b(uint8_t v)
{
	b.zbank = v & 1;
	z_bank();
}
static void z_start(void)
{
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x78 && (uint32_t)p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	z_bank();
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
	if (s_ndirty) {   // (the K051316's tiles rewritten: decoded, the pixmap's tiles of them redrawn)
		const int all = s_ndirty > 16;
		for (uint32_t t = 0; t < 1024; t++)
			if (s_dirty[t]) {
				s_dirty[t] = 0;
				zoom_decode(t);
				if (!all)
					k051316_tile_changed(&s_k, t);
			}
		if (all)
			k051316_invalidate(&s_k);
		s_ndirty = 0;
	}
	s_snap->k = s_k;
	s_snap->video_en = b.video_en;
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	vsg_layer *y = &s_snap->lay;
	memset(y, 0, sizeof(*y));
	y->vram = s_snap->vram;
	y->gfx = &s_chars;
	y->cols = 64;
	y->rows = 32;
	y->code_mask = 0x1fff;
	y->bank_shift = 13;
	y->bank_mask = 0;
	y->bank[0] = (uint32_t)b.txbank << 13;
	y->color_shift = 13;
	y->color_add = b.txpal * 16;
	y->priority = 1;
	y->scrollrows = 1;
	s_snap->rowscroll = 0;
	y->rowscroll = &s_snap->rowscroll;
	y->colscroll = b.flip ? -8 : 0;
	y->flip = b.flip ? 3 : 0;
	y->xextent = VX1 + VX0 + 1;
	y->yextent = VY1 + VY0 + 1;
	// draw_sprites (transpen, in order)
	vsg_oplist *o = &s_snap->ol;
	o->n = 0;
	for (int offs = 0; offs < 0x180; offs += 4) {
		const uint16_t *r = b.spr + offs;
		int sx = r[1];
		if (sx >= 0x8000)
			sx -= 0x10000;
		int sy = 0x10000 - r[0];
		if (sy >= 0x8000)
			sy -= 0x10000;
		const uint32_t code = r[2] & 0x07ff, color = (r[2] & 0xe000) >> 13;
		int flipx = (r[2] & 0x1000) != 0, flipy = (r[2] & 0x0800) != 0;
		if (b.flip) {
			flipx = !flipx;
			flipy = !flipy;
			sx = 302 - sx;
			sy = 216 - sy;
		}
		sx += 3;
		sy += 1;
		if (sx > VX1 || sx + 15 < VX0 || sy > VY1 || sy + 31 < VY0 || o->n >= o->cap)
			continue;
		vsg_op *p = &o->ops[o->n++];
		p->sx = (int16_t)sx;
		p->sy = (int16_t)sy;
		p->gfx = 0;
		p->flags = (uint8_t)((flipx ? 1 : 0) | (flipy ? 2 : 0));
		p->color = (uint16_t)(40 + color);
		p->code = code;
		p->zx = p->zy = 0x10000;
		p->pmask = 0;
	}
	rbx_video_frame_done();
}

static void band(int j)
{
	const int y0 = VY0 + VIS_H * j / BANDS, y1 = VY0 + VIS_H * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	if (!s_snap->video_en) {
		for (int y = y0; y <= y1; y++)
			memset(rbx_video.bitmap + (y - VY0) * pitch, 0, VIS_W * sizeof(uint16_t));
		return;
	}
	k051316_zoom_draw(&s_snap->k, rbx_video.bitmap, s_pri, pitch, VX0, VY0, VX0, y0, VX1, y1, K051316_DRAW_OPAQUE, 0);
	const vsg_target t = { rbx_video.bitmap, s_pri, pitch, VX0, VY0, VX0, VX1, y0, y1 };
	vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
	for (int y = y0; y <= y1; y++)
		vsg_layer_line(&s_snap->lay, y, VX0, VX1, rbx_video.bitmap + (y - VY0) * pitch, s_pri + (y - VY0) * pitch);
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int tn_help(int helper) { return decoband_help(&s_bands, helper); }

static void tn_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

// ---- the frame ----
static void tn_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VY1 + 1) {
			vblank();
			m68k_bus_hold_irq(6);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES));
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zirq, 0);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 8000000, FPS_MHZ, LINES);
		s_mix_n += rbx_ym_advance_lr(0, clocks, s_mix_l + s_mix_n, s_mix_r + s_mix_n, s_mix_cap - s_mix_n);
	}
	rbx_ym_async_take_lr(0, s_mix_l, s_mix_r, s_mix_n);   // (the YM2608's samples made on the worker, ADR-357)
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put_stereo(s_mix_l[i], s_mix_r[i]);
	memset(s_mix_l, 0, sizeof(int32_t) * (size_t)s_mix_n);
	memset(s_mix_r, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void tn_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	k051316_reset(&s_k);
	s_k.wrap = 1;
	memset(s_k.gfx, 0, (size_t)s_k.ntiles * 256);
	memset(s_dirty, 0, sizeof(s_dirty));
	s_ndirty = 0;
	map_mem();
	z_start();
	s_zirq = 0;
	rbx_ym_reset(0);
	s_pal_valid = 0;
	s_mix_n = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

static void tn_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	k051316_exit(&s_k);
	vsg_free(&s_chars);
	vsg_free(&s_sprg);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix_l);
	free(s_mix_r);
	s_mix_l = s_mix_r = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int tn_supported(const char *machine) { return !strncmp(machine, "tail2nos", 8); }

static int tn_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct tail2nos_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t csz = 0, ssz = 0, ysz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_user1 = rbx_region("user1", &s_user1_size);
	s_user2 = rbx_region("user2", &s_user2_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	uint8_t *chars = rbx_region("chars", &csz), *spr = rbx_region("sprites", &ssz), *ym = rbx_region("ymsnd", &ysz);
	if (!s_rom || s_rom_size < 0x40000 || !s_zrom || !chars || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_user1)
		m68k_bus_swap16(s_user1, s_user1_size);
	if (s_user2)
		m68k_bus_swap16(s_user2, s_user2_size);
	memset(&s_chars, 0, sizeof(s_chars));
	memset(&s_sprg, 0, sizeof(s_sprg));
	vsg_layout sl;
	memset(&sl, 0, sizeof(sl));
	sl.w = 16;
	sl.h = 32;
	sl.planes = 4;
	for (int p = 0; p < 4; p++)
		sl.planeoffs[p] = (uint32_t)p;
	const uint32_t half = ssz / 2 * 8;
	static const uint32_t xo[16] = { 1 * 4, 0 * 4, 3 * 4, 2 * 4, 1 * 4, 0 * 4, 3 * 4, 2 * 4,
	                                 5 * 4, 4 * 4, 7 * 4, 6 * 4, 5 * 4, 4 * 4, 7 * 4, 6 * 4 };
	for (int x = 0; x < 16; x++)
		sl.xoffs[x] = xo[x] + (((x >> 2) & 1) ? half : 0);
	for (int y = 0; y < 32; y++)
		sl.yoffs[y] = (uint32_t)y * 32;
	sl.charinc = 128 * 8;
	if (vsg_packed(&s_chars, chars, csz, 8, 0, 0, 128) || vsg_decode(&s_sprg, &sl, spr, ssz, 0, ssz / 2 / 128, 0, 128) ||
	    k051316_init_ram(&s_k, 0, 1024, 7, -14, zoom_cb)) {
		rbx_fail("%s: out of memory", g->set);
		tn_exit();
		return -1;
	}
	static const char *const tags[3] = { "IN0", "IN1", "DSW" };
	for (int i = 0; i < 3; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2608;
	yc.clock = 8000000;
	yc.adpcmb = ym;
	yc.adpcmb_size = ysz;
	yc.gain[0] = 192;
	yc.gain[1] = yc.gain[2] = 256;
	yc.irq = ym_irq;
	yc.port_b_write = ym_port_b;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 2)) {
		rbx_fail("%s: out of memory", g->set);
		tn_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix_l = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_mix_r = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix_l || !s_mix_r || !s_snap || rbx_audio_setup_stereo(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N) ||
	    !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1))) {
		rbx_fail("%s: out of memory", g->set);
		tn_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	tn_reset();
	return 0;
}

static int tn_state(void *ctx, int load)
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
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "tail2nos", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "zirq", &s_zirq, sizeof(s_zirq));
	rc |= k051316_state(&s_k, ctx, load, "k051316");
	rc |= rbx_ym_state(0, ctx, load);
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
		z_bank();
		for (uint32_t t = 0; t < 1024; t++)
			zoom_decode(t);
		memset(s_dirty, 0, sizeof(s_dirty));
		s_ndirty = 0;
		k051316_invalidate(&s_k);
		s_pal_valid = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int tn_save(void *ctx) { return tn_state(ctx, 0); }
static int tn_load(void *ctx) { return tn_state(ctx, 1); }

const rbx_driver rbx_drv_tail2nos = { "Video System Tail to Nose", tn_init, tn_exit, tn_reset, tn_frame, tn_save, tn_load,
                                      tn_supported, tn_render, tn_help };
