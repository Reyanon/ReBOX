/*  Face Sand Scorpion (Kaneko Z03VA-003 board). Ported from MAME 0.289 src/mame/kaneko/sandscrp.cpp (BSD-3-Clause,
    copyright-holders: Luca Elia) and kaneko_tmap.cpp (VIEW2, BSD-3-Clause, copyright-holders: Luca Elia, David
    Haywood), with the shared PANDORA (kan_pand.c) and CALC1 (kaneko_calc1.c).
    A 68000 at 12 MHz (IRQ 1 level: vblank / sprite causes, acknowledged at 0x100001) and a Z80 at 4 MHz (two latches
    with full flags, NMI when the 68000 writes; IRQ from the YM2203, which reads the DIP switches; a banked ROM).
    VIEW2: two 512x512 layers of 16x16x4 tiles with 8 priority categories, the PANDORA's sprites between categories 3
    and 4. Sound: YM2203 4 MHz (0.5) + OKI M6295 2 MHz pin 7 high (0.5). Screen 256x256 at 60 Hz, lines 16-239 shown.
    The watchdog (3 s, kicked by reads of 0xec0000) soft-resets the board.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../machine/kaneko_calc1.h"
#include "../video/kan_pand.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 12000000
#define Z80_CLOCK 4000000
#define YM_CLOCK 4000000
#define FRAME_MHZ 60000
#define LINES 256
#define VIS_W 256
#define VIS_H 224
#define VIS_Y 16
#define VBLANK_LINE 240
#define NPENS 2048

static uint8_t *s_rom, *s_zrom, *s_tiles, *s_oki_rom;
static uint32_t s_rom_size, s_zrom_size, s_tile_count, s_oki_size;
static int s_port[6];   // P1 P2 SYSTEM UNK DSW1 DSW2
static okim6295_t s_oki;
static rbx_gfx s_spr;
static kan_pand s_pand;
static z80 s_z;
static const uint8_t *s_zmap[256];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;

static struct ss_state {   // (on the heap while the game runs, ADR-040)
	uint16_t ram[0x10000 / 2];      // 0x700000
	uint16_t pal[0x1000 / 2];       // 0x600000
	uint16_t view2[0x4000 / 2];     // 0x400000: vram_1, vram_0, scroll_1, scroll_0
	uint16_t v2regs[0x10];          // 0x300000
	uint8_t zram[0x2000];
	kaneko_calc1 calc1;
	uint8_t sprite_irq, unknown_irq, vblank_irq;
	uint8_t latch[2], latch_full[2], nmi_line, zbank;
	int zirq;                       // (the YM's IRQ line)
	uint32_t wd_lines;
	uint64_t cpu_frac, z_frac, ym_frac;
	uint32_t oki_acc;
	int32_t oki_hold;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {   // what render draws (composed at vblank)
	uint16_t pix[256 * VIS_H];
	uint32_t pens[NPENS];
} *s_snap;

static inline int pal5(int v) { return (v << 3) | (v >> 2); }

// ---- interrupts ----
static void update_irq_state(void)
{
	m68k_bus_set_line(1, (b.vblank_irq || b.sprite_irq || b.unknown_irq) ? 1 : 0);
}

// ---- the 68000 ----
static uint16_t io_r16(uint32_t a)
{
	if (a >= 0x500000 && a < 0x502000) return kan_pand_lsb_r(&s_pand, (a - 0x500000) >> 1);
	if (a >= 0x200000 && a < 0x200020) return kaneko_calc1_r(&b.calc1, (int)((a - 0x200000) >> 1));
	if (a >= 0x300000 && a < 0x300020) return b.v2regs[(a - 0x300000) >> 1];
	switch (a) {
	case 0x800000: return (uint16_t)((b.sprite_irq ? 0x08 : 0) | (b.unknown_irq ? 0x10 : 0) | (b.vblank_irq ? 0x20 : 0));
	case 0xb00000: return (uint16_t)rbx_port_read(s_port[0]);
	case 0xb00002: return (uint16_t)rbx_port_read(s_port[1]);
	case 0xb00004: return (uint16_t)rbx_port_read(s_port[2]);
	case 0xb00006: return (uint16_t)rbx_port_read(s_port[3]);
	case 0xe00000:   // soundlatch_r<1>
		b.latch_full[1] = 0;
		return b.latch[1];
	case 0xe40000: return (uint16_t)((b.latch_full[0] ? 0x80 : 0) | (b.latch_full[1] ? 0x40 : 0));
	case 0xec0000:   // the watchdog's reset16_r
		b.wd_lines = 0;
		return 0;
	}
	return 0;
}

static void io_w16(uint32_t a, uint16_t data, uint16_t mask)
{
	if (a >= 0x500000 && a < 0x502000) {
		kan_pand_lsb_w(&s_pand, (a - 0x500000) >> 1, data, mask);
		return;
	}
	if (a >= 0x200000 && a < 0x200020) {
		kaneko_calc1_w(&b.calc1, (int)((a - 0x200000) >> 1), data, mask);
		return;
	}
	if (a >= 0x300000 && a < 0x300020) {
		uint16_t *r = &b.v2regs[(a - 0x300000) >> 1];
		*r = (uint16_t)((*r & ~mask) | (data & mask));
		return;
	}
	if (!(mask & 0x00ff))   // (the rest: odd-byte handlers)
		return;
	const uint8_t v = (uint8_t)data;
	switch (a) {
	case 0x100000:   // irq_cause_w
		if (v & 0x08) b.sprite_irq = 0;
		if (v & 0x10) b.unknown_irq = 0;
		if (v & 0x20) b.vblank_irq = 0;
		update_irq_state();
		break;
	case 0xe00000:   // soundlatch_w<0>: the Z80's NMI (data pending)
		b.latch_full[0] = 1;
		b.latch[0] = v;
		if (!b.nmi_line) {
			b.nmi_line = 1;
			z80_gen_nmi(&s_z);
		}
		break;
	case 0xe40000:   // latchstatus_68k_w
		b.latch_full[0] = (v >> 7) & 1;
		b.latch_full[1] = (v >> 6) & 1;
		break;
	}
}

static uint8_t r8(uint32_t a)
{
	const uint16_t v = io_r16(a & 0xfffffe);
	return (a & 1) ? (uint8_t)v : (uint8_t)(v >> 8);
}
static uint16_t r16(uint32_t a) { return io_r16(a & 0xfffffe); }
static void w8(uint32_t a, uint8_t v)
{
	if (a & 1)
		io_w16(a & 0xfffffe, v, 0x00ff);
	else
		io_w16(a & 0xfffffe, (uint16_t)(v << 8), 0xff00);
}
static void w16(uint32_t a, uint16_t v) { io_w16(a & 0xfffffe, v, 0xffff); }

static void map_mem(void)
{
	m68k_bus_reset_map();
	m68k_bus.read8 = r8;
	m68k_bus.read16 = r16;
	m68k_bus.write8 = w8;
	m68k_bus.write16 = w16;
	const uint32_t rs = s_rom_size < 0x80000 ? s_rom_size : 0x80000;
	m68k_bus_map(0x000000, rs - 1, s_rom, rs, 1, 0);
	m68k_bus_map(0x400000, 0x403fff, b.view2, sizeof(b.view2), 1, 1);
	m68k_bus_map(0x600000, 0x600fff, b.pal, sizeof(b.pal), 1, 1);
	m68k_bus_map(0x700000, 0x70ffff, b.ram, sizeof(b.ram), 1, 1);
}

// ---- the Z80 ----
static void set_zbank(void)
{
	for (int p = 0; p < 0x40; p++) {
		const uint32_t o = (uint32_t)b.zbank * 0x4000 + (uint32_t)p * 256;
		s_zmap[0x80 + p] = o + 256 <= s_zrom_size ? s_zrom + o : NULL;
	}
}
static uint8_t z_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0xc000) {
		const uint32_t o = (uint32_t)b.zbank * 0x4000 + (a - 0x8000u);
		return o < s_zrom_size ? s_zrom[o] : 0;
	}
	if (a < 0xe000) return b.zram[a - 0xc000];
	return 0;
}
static void z_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xe000)
		b.zram[a - 0xc000] = v;
}
static uint8_t z_in(z80 *z, uint8_t p)
{
	(void)z;
	switch (p) {
	case 0x02: case 0x03: return rbx_ym_read(0, p & 1);
	case 0x07:   // soundlatch_r<0> (the NMI line drops)
		b.latch_full[0] = 0;
		b.nmi_line = 0;
		return b.latch[0];
	case 0x08: return (uint8_t)((b.latch_full[1] ? 0x80 : 0) | (b.latch_full[0] ? 0x40 : 0));
	}
	return 0;
}
static void z_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x00:
		b.zbank = v & 7;
		set_zbank();
		break;
	case 0x02: case 0x03: rbx_ym_write(0, p & 1, v); break;
	case 0x04: oki_write(&s_oki, v); break;
	case 0x06:   // soundlatch_w<1>
		b.latch_full[1] = 1;
		b.latch[1] = v;
		break;
	}
}
static void ym_irq(int state) { b.zirq = state; }
static uint8_t ym_pa(void) { return (uint8_t)rbx_port_read(s_port[4]); }
static uint8_t ym_pb(void) { return (uint8_t)rbx_port_read(s_port[5]); }

static void z_setup(void)
{
	z80_init(&s_z);
	s_z.read_byte = z_rd;
	s_z.write_byte = z_wr;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.read_map = s_zmap;
	s_z.int_data = 0xff;
}

// ---- video: one VIEW2 layer on screen line sy (MAME draws categories 0-7 in turn, each with layer 0 then 1: the
// opaque pixel of the highest category * 2 + l shows) ----
static inline int wrap(int v, int n) { return v < 0 ? n - (-v) % n : v % n; }

static void draw_layer_line(int l, int sy, uint8_t *best, uint16_t *d)
{
	const uint16_t *regs = b.v2regs;
	const uint16_t ctrl = regs[4];
	if (l == 0 ? (ctrl & 0x1000) : (ctrl & 0x0010))
		return;
	const int flipy = (ctrl >> 8) & 1, flipx = (ctrl >> 9) & 1;
	const uint16_t *vram = b.view2 + (l == 0 ? 0x800 : 0x000);
	const uint16_t *lscroll = b.view2 + (l == 0 ? 0x1800 : 0x1000);
	const int lsen = l == 0 ? (ctrl >> 11) & 1 : (ctrl >> 3) & 1;
	const uint16_t scx = l == 0 ? regs[2] : regs[0];
	const int scy = (l == 0 ? regs[3] : regs[1]) >> 6;
	const int cdx = 0x5b, cdy = 0;   // (set_offset(0x5b, 0, 256, 224))
	const int ldx = cdx + (l ? 2 : 0);
	const int dx = -ldx, dxf = 256 + ldx - 1, dy = -cdy, dyf = 224 + cdy - 1;
	const int xext = 256, yext = 256;   // (the screen bitmap)
	const int yv = wrap(!flipy ? dy - scy : yext - 512 - (dyf - scy), 512);
	const int py = wrap(sy - yv, 512);
	const int ly = flipy ? 511 - py : py;
	const int rs = (scx + (lsen ? lscroll[ly] : 0)) >> 6;
	const int xv = wrap(!flipx ? dx - rs : xext - 512 - (dxf - rs), 512);
	if (!s_tile_count)
		return;
	const uint16_t *row = vram + (ly >> 4) * 64;
	for (int x = 0; x < VIS_W;) {
		const int px = (x - xv) & 511;
		const int lx = flipx ? 511 - px : px;
		const int fx0 = lx & 15;
		int n = flipx ? fx0 + 1 : 16 - fx0;
		if (n > VIS_W - x)
			n = VIS_W - x;
		const uint16_t attr = row[(lx >> 4) * 2];
		const uint32_t code = row[(lx >> 4) * 2 + 1];
		const int key = ((attr >> 8) & 7) * 2 + l + 1;
		const uint8_t *t = s_tiles + rbx_wrap(code, s_tile_count) * 128;
		const int tflipx = attr & 1;
		const int fy = (attr & 2) ? 15 - (ly & 15) : (ly & 15);
		const uint16_t pbase = (uint16_t)(0x400 + ((attr >> 2) & 0x3f) * 16);
		const int step = flipx ? -1 : 1;
		const uint8_t *r = t + ((fy & 8) << 3) + ((fy & 7) << 2);
		if (!(r[0] | r[1] | r[2] | r[3] | r[32] | r[33] | r[34] | r[35])) {
			x += n;
			continue;
		}
		uint8_t tp[16];   // (lsb nibble first)
		for (int k = 0; k < 4; k++) {
			tp[2 * k] = (uint8_t)(r[k] & 15);
			tp[2 * k + 1] = (uint8_t)(r[k] >> 4);
			tp[8 + 2 * k] = (uint8_t)(r[32 + k] & 15);
			tp[8 + 2 * k + 1] = (uint8_t)(r[32 + k] >> 4);
		}
		for (int i = 0, fx = fx0; i < n; i++, fx += step) {
			const int pix = tp[tflipx ? 15 - fx : fx];
			if (pix && key >= best[x + i]) {
				best[x + i] = (uint8_t)key;
				d[x + i] = (uint16_t)(pbase + pix);
			}
		}
		x += n;
	}
}

static void vblank_capture(void)   // (screen_update: categories 0-3, the PANDORA's frame, categories 4-7)
{
	rbx_video_wait_idle();
	for (int i = 0; i < NPENS; i++) {   // xGRB 555
		const uint16_t v = b.pal[i];
		s_snap->pens[i] = (uint32_t)(pal5((v >> 5) & 31) << 16 | pal5((v >> 10) & 31) << 8 | pal5(v & 31));
	}
	const uint16_t *spr = kan_pand_frame(&s_pand);
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = s_snap->pix + y * 256;
		uint8_t best[VIS_W];
		memset(best, 0, sizeof(best));
		memset(d, 0, sizeof(uint16_t) * VIS_W);
		draw_layer_line(0, y + VIS_Y, best, d);
		draw_layer_line(1, y + VIS_Y, best, d);
		const uint16_t *sp = spr + (y + VIS_Y) * 256;
		for (int x = 0; x < VIS_W; x++)
			if (sp[x] && best[x] <= 8)   // (under categories 4-7)
				d[x] = sp[x];
	}
	rbx_video_frame_done();
}

static void ss_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(s_snap->pens));
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->pix + y * 256, sizeof(uint16_t) * VIS_W);
}

// ---- frame ----
static void sound_line(void)
{
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	const uint32_t yr = rbx_ym_rate(0);
	for (int i = 0; i < n; i++) {
		b.oki_acc += s_oki.rate;
		while (b.oki_acc >= yr) {
			b.oki_acc -= yr;
			b.oki_hold = oki_sample(&s_oki);
		}
		s_mix[s_mix_n + i] += b.oki_hold;
	}
	s_mix_n += n;
}

static void devices_reset(void)   // (the CPUs and chips; RAM kept)
{
	b.sprite_irq = b.unknown_irq = b.vblank_irq = 0;
	b.latch_full[0] = b.latch_full[1] = 0;
	b.nmi_line = 0;
	b.zirq = 0;
	b.zbank = 0;
	b.wd_lines = 0;
	set_zbank();
	kan_pand_reset(&s_pand);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	z_setup();
	rbx_ym_reset(0);
	oki_reset(&s_oki);
}

static void ss_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (++b.wd_lines >= (uint32_t)(3 * FRAME_MHZ / 1000 * LINES))   // (the watchdog: 3 s without a kick)
			devices_reset();
		if (line == VBLANK_LINE) {
			vblank_capture();
			b.vblank_irq = 1;   // (the CPU's vblank interrupt, then screen_vblank)
			b.sprite_irq = 1;
			update_irq_state();
			kan_pand_eof(&s_pand);
		}
		m68k_execute(rbx_line_cycles(&b.cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES));
		const int zc = rbx_line_cycles(&b.z_frac, Z80_CLOCK, FRAME_MHZ, LINES);
		z80_run(&s_z, s_z.cyc + (unsigned long)zc, &b.zirq, 0);
		sound_line();
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void ss_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	kaneko_calc1_reset(&b.calc1, 0x9d14abd7);
	map_mem();
	devices_reset();
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_cap);
	s_mix_n = 0;
}

static void ss_exit(void)
{
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_ym_exit(0);
	kan_pand_exit(&s_pand);
	rbx_gfx_free(&s_spr);
	free(s_snap);
	s_snap = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int ss_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct ss_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t ss, ts;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_oki_rom = rbx_region("oki", &s_oki_size);
	s_tiles = rbx_region("view2", &ts);
	const uint8_t *sr = rbx_region("sprites", &ss);
	if (!s_rom || !s_zrom || !s_oki_rom || !s_tiles || !sr) {
		rbx_fail("%s: ROM regions missing", g->set);
		ss_exit();
		return -1;
	}
	s_tile_count = ts / 128;
	m68k_bus_swap16(s_rom, s_rom_size);
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	static uint32_t xm[16], yo[16];
	for (int i = 0; i < 8; i++) {   // (gfx_8x8x4_row_2x2_group_packed_msb)
		xm[i] = (uint32_t)i * 4;
		xm[i + 8] = 256 + (uint32_t)i * 4;
		yo[i] = (uint32_t)i * 32;
		yo[i + 8] = 512 + (uint32_t)i * 32;
	}
	const rbx_gfx_layout ls = { 16, 16, 4, planes, xm, yo, 1024 };
	static const char *const tags[6] = { "P1", "P2", "SYSTEM", "UNK", "DSW1", "DSW2" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_CLOCK;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 128;   // (0.5)
	yc.irq = ym_irq;
	yc.port_a_read = ym_pa;
	yc.port_b_read = ym_pb;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		ss_exit();
		return -1;
	}
	oki_init(&s_oki, 2000000, 1, s_oki_rom, s_oki_size, 128);   // (pin 7 high, 0.5)
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_snap || rbx_gfx_decode(&s_spr, &ls, sr, ss) || kan_pand_init(&s_pand, &s_spr, 0, 0, 0) ||
	    rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		ss_exit();
		return -1;
	}
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0x80 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	ss_reset();
	return 0;
}

static int ss_state(void *ctx, int load)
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
	int rc = 0;
	rc |= rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", &irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "sandscrp", &b, (uint32_t)offsetof(struct ss_state, state_end));
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	rc |= rbx_ym_state(0, ctx, load);
	rc |= kan_pand_state_io(&s_pand, ctx);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq);
		m68k_bus_update_irq();
		z.read_byte = z_rd;
		z.write_byte = z_wr;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		z.op_rom = NULL;
		s_z = z;
		set_zbank();
	}
	free(cpu);
	return rc ? -1 : 0;
}

static int ss_save(void *ctx) { return ss_state(ctx, 0); }
static int ss_load(void *ctx) { return ss_state(ctx, 1); }
static int ss_supported(const char *machine) { return !strcmp(machine, "sandscrp"); }

const rbx_driver rbx_drv_sandscrp = { "Kaneko Sand Scorpion", ss_init, ss_exit, ss_reset, ss_frame, ss_save, ss_load,
                                      ss_supported, ss_render, NULL };
