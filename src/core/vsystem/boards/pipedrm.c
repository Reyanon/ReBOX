/*  Video System Pipe Dream and Hatris. Ported from MAME 0.289 src/mame/vsystem/pipedrm.cpp, fromance_v.cpp (the
    tile layers, the GGA's CRTC callback), vsystem_spr2.cpp (VS8904 sprites) (BSD-3-Clause, copyright-holders: Bryan
    McPhail, Aaron Giles, Nicola Salmoria, Takahiro Nogi, David Haywood).
    A Z80 at 6 MHz (8 KB ROM banks at 0xa000); two 512x256 layers of 8x4 tiles (the second: pen 15 transparent) in a
    banked 0x3000-byte video RAM; a palette of 2048 xRGB 555 (little-endian bytes); Pipe Dream: the VS8904 sprites in
    the palette RAM's last KB. A Z80 at 3.58 MHz with a YM2610 (Pipe Dream) or a YM2608 (Hatris); the GGA's register
    0x0b starts a timer holding the sound CPU's IRQ at every vblank (twice a frame above 0x80).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../video/decoband.h"
#include "../video/vsystem_gfx.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 6000000
#define Z80_CLOCK 3579545
#define FPS_MHZ 60000
#define LINES 256
#define VIS_W 352
#define VIS_H 240
#define PAL_N 2048
#define BANDS 8
#define MAX_OPS 4096

static int s_hatris;
static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static vsg_t s_tiles[2], s_sprg;
static int s_ports[5];   // P1 P2 SYSTEM DSW1 DSW2
static z80 s_main, s_z80;
static int s_mirq, s_ym_irq, s_zline;
static const uint8_t *s_mmap[256], *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

// ---- the state (saved) ----
static struct pipedrm_state {   // (on the heap while the game runs, ADR-040)
	uint8_t ram[0x2000];           // 0x8000-0x9fff
	uint8_t pal[0x1000];           // 0xc000-0xcfff (Pipe Dream: 0xcc00-0xcfff the sprite RAM)
	uint8_t vram[2][0x3000];
	uint8_t rombank, sel_vram, flip, gfxreg;
	uint8_t gga_addr, crtc_param;
	uint32_t scrollx[2], scrolly[2];
	uint8_t latch, pending, zbank, zhold;
	uint8_t zram[0x800];
	uint64_t cpu_frac, z80_frac, z80_target, ym_frac;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

// a layer of 8x4 tiles as the vblank saw it
typedef struct {
	const uint8_t *vram;
	int32_t scrollx, scrolly;
	int opaque;
} layer_t;

static struct {
	uint32_t pens[PAL_N];
	uint8_t vram[2][0x3000];
	layer_t lay[2];
	int flip;
	vsg_oplist ol;
	vsg_op ops[MAX_OPS];
} *s_snap;
static uint16_t s_pal_conv[PAL_N];
static int s_pal_valid;
static uint8_t *s_pri;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- the sound latch ----
static uint64_t s_main_base;   // the main CPU's cycle count at the start of the line
static void sound_sync(void)
{
	const uint64_t done = (uint64_t)(s_main.cyc - (unsigned long)s_main_base);
	const uint64_t now = b.z80_target + done * Z80_CLOCK / CPU_CLOCK;
	if ((long)(s_z80.cyc - (unsigned long)now) < 0) {
		s_zline = s_ym_irq | b.zhold;
		z80_run(&s_z80, (unsigned long)now, &s_zline, b.zhold);
		if (b.zhold && !s_zline)
			b.zhold = 0;
		s_zline = s_ym_irq;
	}
}
static void latch_w(uint8_t v)
{
	sound_sync();
	b.latch = v;
	if (!b.pending && !s_hatris)
		z80_gen_nmi(&s_z80);
	b.pending = 1;
}

// ---- the main CPU ----
static void m_bank(void)
{
	for (int p = 0xa0; p < 0xc0; p++) {
		const uint32_t o = 0x10000 + (uint32_t)b.rombank * 0x2000 + (uint32_t)(p - 0xa0) * 256;
		s_mmap[p] = o + 256 <= s_rom_size ? s_rom + o : NULL;
	}
}
static void gfxreg_w(uint8_t d)   // fromance_gfxreg_w
{
	b.gfxreg = d;
	b.flip = d & 0x01;
	b.sel_vram = (~d >> 1) & 1;
}
static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0x8000 && a < 0xa000)
		return b.ram[a - 0x8000];
	if (a >= 0xc000 && a < 0xd000)
		return b.pal[a - 0xc000];
	if (a >= 0xd000)
		return b.vram[b.sel_vram][a - 0xd000];
	const uint8_t *p = s_mmap[a >> 8];
	return p ? p[a & 0xff] : 0;
}
static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0xa000)
		b.ram[a - 0x8000] = v;
	else if (a >= 0xc000 && a < 0xd000)
		b.pal[a - 0xc000] = v;
	else if (a >= 0xd000)
		b.vram[b.sel_vram][a - 0xd000] = v;
}
static uint8_t port(int i) { return s_ports[i] >= 0 ? (uint8_t)rbx_port_read(s_ports[i]) : 0xff; }
static uint8_t m_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x20: return port(0);
	case 0x21: return port(1);
	case 0x22: return port(3);
	case 0x23: return port(4);
	case 0x24: return port(2);
	case 0x25: sound_sync(); return b.pending;
	}
	return 0xff;
}
static void scroll_w(int off, uint8_t d)   // fromance_scroll_w
{
	if (b.flip) {
		const uint32_t xo = s_hatris ? 0x159 : 0x159, yo = s_hatris ? 0x10 : 0x00;
		switch (off) {
		case 0: b.scrollx[1] = d + ((b.gfxreg & 0x08) >> 3) * 0x100 - xo; break;
		case 1: b.scrolly[1] = d + ((b.gfxreg & 0x04) >> 2) * 0x100 - yo; break;
		case 2: b.scrollx[0] = d + ((b.gfxreg & 0x20) >> 5) * 0x100 - xo; break;
		case 3: b.scrolly[0] = d + ((b.gfxreg & 0x10) >> 4) * 0x100 - yo; break;
		}
	} else {
		switch (off) {
		case 0: b.scrollx[1] = d + ((b.gfxreg & 0x08) >> 3) * 0x100 - 0x1f7; break;
		case 1: b.scrolly[1] = d + ((b.gfxreg & 0x04) >> 2) * 0x100 - 0xf9; break;
		case 2: b.scrollx[0] = d + ((b.gfxreg & 0x20) >> 5) * 0x100 - 0x1f7; break;
		case 3: b.scrolly[0] = d + ((b.gfxreg & 0x10) >> 4) * 0x100 - 0xf9; break;
		}
	}
}
static void m_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x10:   // the GGA's data
		if (b.gga_addr == 0x0b)
			b.crtc_param = v > 0x80 ? 2 : 1;   // (the timer from the next vblank start)
		break;
	case 0x11: b.gga_addr = v & 0x0f; break;
	case 0x20: latch_w(v); break;
	case 0x21:
		if (s_hatris)
			gfxreg_w(v);
		else {   // bankswitch_w
			b.rombank = v & 7;
			m_bank();
			gfxreg_w((uint8_t)(((v >> 6) & 0x01) | ((~v >> 2) & 0x02)));
		}
		break;
	case 0x22: case 0x23: case 0x24: case 0x25: scroll_w(p - 0x22, v); break;
	}
}

// ---- the sound CPU ----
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
	if (s_hatris) {
		if ((p & 0xf4) == 0x00) return rbx_ym_read(0, p & 3);
		if (p == 0x04) return b.latch;
		if (p == 0x05) return b.pending;
		return 0;
	}
	if (p == 0x16) return b.latch;
	if (p >= 0x18 && p <= 0x1b) return rbx_ym_read(0, p & 3);
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (s_hatris) {
		if ((p & 0xf4) == 0x00) rbx_ym_write(0, p & 3, v);
		else if (p == 0x05) b.pending = 0;
		return;
	}
	if (p == 0x04) { b.zbank = v & 1; z_bank(); }
	else if (p == 0x17) b.pending = 0;
	else if (p >= 0x18 && p <= 0x1b) rbx_ym_write(0, p & 3, v);
}
static void ym_irq(int state)
{
	s_ym_irq = state;
	s_zline = state | b.zhold;
}
static void cpu_start(void)
{
	memset(s_mmap, 0, sizeof(s_mmap));
	for (int p = 0; p < 0x80; p++)
		s_mmap[p] = s_rom + p * 256;
	m_bank();
	z80_init(&s_main);
	s_main.read_byte = m_read;
	s_main.write_byte = m_write;
	s_main.port_in = m_in;
	s_main.port_out = m_out;
	s_main.read_map = s_mmap;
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
static uint32_t sprite_word(uint32_t map) { return map; }

static void vblank(void)
{
	rbx_video_wait_idle();
	const int npal = s_hatris ? PAL_N : 0x600;   // (Pipe Dream: the last 512 entries are the sprite RAM, never set)
	for (int i = 0; i < npal; i++) {
		const uint16_t v = (uint16_t)(b.pal[2 * i] | b.pal[2 * i + 1] << 8);
		if (s_pal_valid && s_pal_conv[i] == v)
			continue;
		s_pal_conv[i] = v;
		s_snap->pens[i] = (uint32_t)(pal5((v >> 10) & 31) << 16 | pal5((v >> 5) & 31) << 8 | pal5(v & 31));
	}
	s_pal_valid = 1;
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	s_snap->flip = b.flip;
	for (int l = 0; l < 2; l++) {
		layer_t *y = &s_snap->lay[l];
		y->vram = s_snap->vram[l];
		y->opaque = l == 0;
		if (s_hatris) {   // screen_update_fromance
			y->scrollx = (int32_t)b.scrollx[l];
			y->scrolly = (int32_t)b.scrolly[l];
		} else {          // pipedrm: no x scroll, the y scrolls the other way round
			y->scrollx = 0;
			y->scrolly = (int32_t)b.scrolly[1 - l];
		}
	}
	s_snap->ol.n = 0;
	if (!s_hatris) {
		uint16_t spr[0x200];
		for (int i = 0; i < 0x200; i++)
			spr[i] = (uint16_t)(b.pal[0xc00 + 2 * i] | b.pal[0xc00 + 2 * i + 1] << 8);
		vsg_spr2(&s_snap->ol, 0, spr, 0, 0, 0, 3, -13, -6, sprite_word);
		vsg_spr2(&s_snap->ol, 0, spr, 0, 1, 0, 3, -13, -6, sprite_word);
	}
	rbx_video_frame_done();
}

// a layer's pixels of screen line y (tilemap_t with 8x4 tiles, 64 x 64, TILEMAP_SCAN_ROWS)
static void layer_line(int l, int y, uint16_t *d)
{
	const layer_t *ly = &s_snap->lay[l];
	const vsg_t *g = &s_tiles[l];
	if (!g->count)
		return;
	const int flip = s_snap->flip;
	const int my = ((flip ? VIS_H - 1 - y : y) + ly->scrolly) & 255;
	const int row = (my >> 2) * 64, py = my & 3;
	for (int x = 0; x < VIS_W;) {
		const int mx = ((flip ? VIS_W - 1 - x : x) + ly->scrollx) & 511;
		const int i = row + (mx >> 3);
		uint32_t tile = (uint32_t)(ly->vram[i] & 0x80) << 9 | (uint32_t)ly->vram[0x1000 + i] << 8 | ly->vram[0x2000 + i];
		if (tile >= g->count)
			tile %= g->count;
		const uint16_t col = (uint16_t)(16 * (ly->vram[i] & 0x7f));
		const uint8_t *src = g->pix + tile * 32 + py * 8;
		const uint8_t u = g->use[tile];
		const int px = mx & 7;
		int n = flip ? px + 1 : 8 - px;
		if (n > VIS_W - x)
			n = VIS_W - x;
		if (ly->opaque || !(u & 2))
			for (int k = 0; k < n; k++)
				d[x + k] = (uint16_t)(col + src[flip ? px - k : px + k]);
		else if (u & 1)
			for (int k = 0; k < n; k++) {
				const uint8_t pen = src[flip ? px - k : px + k];
				if (pen != 15)
					d[x + k] = (uint16_t)(col + pen);
			}
		x += n;
	}
}

static void band(int j)
{
	const int y0 = VIS_H * j / BANDS, y1 = VIS_H * (j + 1) / BANDS - 1;
	const int pitch = rbx_video.pitch;
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = rbx_video.bitmap + y * pitch;
		layer_line(0, y, d);
		layer_line(1, y, d);
	}
	const vsg_target t = { rbx_video.bitmap, s_pri, pitch, 0, 0, 0, VIS_W - 1, y0, y1 };
	vsg_op_draw(&s_snap->ol, &s_sprg, &t, 32);
}
static decoband_t s_bands = { 0, 0, 0, 0, BANDS, band };
static int pd_help(int helper) { return decoband_help(&s_bands, helper); }

static void pd_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	decoband_run(&s_bands);
}

// ---- the frame ----
static void pd_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank();
			s_mirq = 1;   // (irq0_line_hold)
			if (b.crtc_param)
				b.zhold = 1;
		}
		if (b.crtc_param == 2 && line == (VIS_H + LINES / 2) % LINES)
			b.zhold = 1;
		s_main_base = s_main.cyc;
		const unsigned long mend = s_main.cyc + (unsigned long)rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FPS_MHZ, LINES);
		z80_run(&s_main, mend, &s_mirq, 1);
		b.z80_target += (uint64_t)rbx_line_cycles(&b.z80_frac, Z80_CLOCK, FPS_MHZ, LINES);
		s_zline = s_ym_irq | b.zhold;
		z80_run(&s_z80, (unsigned long)b.z80_target, &s_zline, b.zhold);
		if (b.zhold && !s_zline)
			b.zhold = 0;
		s_zline = s_ym_irq;
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, 8000000, FPS_MHZ, LINES);
		s_mix_n += rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void pd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	cpu_start();
	s_mirq = s_ym_irq = s_zline = 0;
	rbx_ym_reset(0);
	s_pal_valid = 0;
	s_mix_n = 0;
}

static void pd_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	vsg_free(&s_tiles[0]);
	vsg_free(&s_tiles[1]);
	vsg_free(&s_sprg);
	free(s_snap);
	s_snap = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int pd_supported(const char *machine) { return !strncmp(machine, "pipedrm", 7) || !strncmp(machine, "hatris", 6); }

static int pd_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct pipedrm_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_hatris = !strncmp(g->machine, "hatris", 6);
	uint32_t g1 = 0, g2 = 0, g3 = 0, asz = 0, bsz = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("sub", &s_zrom_size);
	uint8_t *gfx1 = rbx_region("gfx1", &g1), *gfx2 = rbx_region("gfx2", &g2), *gfx3 = rbx_region("gfx3", &g3);
	uint8_t *pa = rbx_region("ymsnd:adpcma", &asz), *pb = rbx_region("ymsnd:adpcmb", &bsz);
	if (!s_rom || s_rom_size < 0x8000 || !s_zrom || !gfx1 || !gfx2 || (!s_hatris && !gfx3)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const vsg_layout bglayout = { 8, 4, 4, { 0, 1, 2, 3 }, { 4, 0, 12, 8, 20, 16, 28, 24 }, { 0, 32, 64, 96 }, 8 * 16 };
	static const vsg_layout splayout = { 16, 16, 4, { 0, 1, 2, 3 },
		{ 12, 8, 28, 24, 4, 0, 20, 16, 44, 40, 60, 56, 36, 32, 52, 48 },
		{ 0 * 64, 1 * 64, 2 * 64, 3 * 64, 4 * 64, 5 * 64, 6 * 64, 7 * 64, 8 * 64, 9 * 64, 10 * 64, 11 * 64, 12 * 64, 13 * 64,
		  14 * 64, 15 * 64 }, 8 * 128 };
	memset(s_tiles, 0, sizeof(s_tiles));
	memset(&s_sprg, 0, sizeof(s_sprg));
	if (vsg_decode(&s_tiles[0], &bglayout, gfx1, g1, 0, g1 / 16, 0, 128) ||
	    vsg_decode(&s_tiles[1], &bglayout, gfx2, g2, 0, g2 / 16, 0, 128) ||
	    (gfx3 && !s_hatris && vsg_decode(&s_sprg, &splayout, gfx3, g3, 0, g3 / 128, 1024, 32))) {
		rbx_fail("%s: out of memory", g->set);
		pd_exit();
		return -1;
	}
	static const char *const tags[5] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_ports[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = s_hatris ? RBX_YM2608 : RBX_YM2610;
	yc.clock = 8000000;
	yc.adpcma = pa;
	yc.adpcma_size = asz;
	yc.adpcmb = pb ? pb : pa;
	yc.adpcmb_size = pb ? bsz : asz;
	yc.gain[0] = 192;
	yc.gain[1] = yc.gain[2] = 128;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc)) {
		rbx_fail("%s: out of memory", g->set);
		pd_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_snap || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, PAL_N) ||
	    !(s_pri = (uint8_t *)calloc((size_t)rbx_video.pitch * VIS_H, 1))) {
		rbx_fail("%s: out of memory", g->set);
		pd_exit();
		return -1;
	}
	s_snap->ol.ops = s_snap->ops;
	s_snap->ol.cap = MAX_OPS;
	s_snap->ol.vx0 = 0;
	s_snap->ol.vx1 = VIS_W - 1;
	s_snap->ol.vy0 = 0;
	s_snap->ol.vy1 = VIS_H - 1;
	pd_reset();
	return 0;
}

static int pd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 m = s_main, z = s_z80;
	int irq[3] = { s_mirq, s_ym_irq, s_zline };
	int rc = 0;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "pipedrm", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		m.read_byte = m_read;
		m.write_byte = m_write;
		m.port_in = m_in;
		m.port_out = m_out;
		m.userdata = NULL;
		m.read_map = s_mmap;
		s_main = m;
		z.read_byte = z_read;
		z.write_byte = z_write;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		s_z80 = z;
		s_mirq = irq[0];
		s_ym_irq = irq[1];
		s_zline = irq[2];
		m_bank();
		z_bank();
		s_pal_valid = 0;
	}
	return rc ? -1 : 0;
}

static int pd_save(void *ctx) { return pd_state(ctx, 0); }
static int pd_load(void *ctx) { return pd_state(ctx, 1); }

const rbx_driver rbx_drv_pipedrm = { "Video System Pipe Dream", pd_init, pd_exit, pd_reset, pd_frame, pd_save, pd_load,
                                     pd_supported, pd_render, pd_help };
