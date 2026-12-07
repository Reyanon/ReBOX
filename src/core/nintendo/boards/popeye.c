/*  Nintendo Popeye hardware (Sky Skipper TNX1, Popeye TPP1 / TPP2 and the bootlegs, the Braze high score kit).
    Ported from MAME 0.289 src/mame/nintendo/popeye.cpp, popeye_v.cpp, popeye.h (BSD-3-Clause, copyright-holders: smf,
    Nicola Salmoria, Couriersud; thanks-to: Marc Lafontaine), the palette's compute_res_net from
    src/emu/video/resnet.cpp (BSD-3-Clause, copyright-holders: Couriersud).
    A Z80 at 4 MHz with encrypted ROMs; the NMI at vblank is enabled by bit 0 of the I register (MAME's refresh_cb:
    the refresh address's bit 8), TPP2's watchdog by bit 1. A 512 x 512 screen (visible 512 x 448): a 4-bit
    background bitmap at half resolution, 16 x 16 sprites from a DMA copy taken at vblank (drawn line by line as
    MAME does), a 32 x 32 tilemap of 8 x 8 characters doubled. An AY-3-8910 at 2 MHz (port A: the DIP switches,
    port B: flip and the DSW1 bit select).
    Not done: TPP2's netlist sound filter (the AY's plain outputs, at the filter's level), the interlace modes
    (MAME's "False Progressive" default only).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"
#include "../../machine/eepromser.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 4000000
#define AY_CLOCK 2000000
#define FRAME_MHZ 59940
#define LINES 512
#define CHUNK 16                 // (lines a CPU / AY slice)
#define VBL_LINE 480
#define VIS_Y0 32
#define VIS_W 512
#define VIS_H 448
#define DMA_SIZE 0x280           // (8c00-8e7f)

enum { V_TNX1, V_TPP1, V_BL, V_TPP2, V_TPP2N, V_HS };

static int s_v;
static uint8_t *s_rom, *s_gfx1, *s_blprot;
static uint32_t s_rom_size, s_gfx1_size;
static uint8_t s_prom[0x40], s_sprpal[0x100];
static uint8_t *s_ops;           // (the bootlegs' opcodes: 64 KB)
static rbx_gfx s_spr;
static uint32_t s_pal_bg[2][16], s_pal_tx[2][16], s_pal_spr[8][32];
static int s_port[5];            // P1, P2, SYSTEM, DSW0, DSW1
static z80 s_cpu;
static const uint8_t *s_map[256];
static ay8910_t s_ay;
static eepser_t *s_eep;
static int32_t *s_mix;
static int s_mix_cap;
static uint32_t s_rate;
static int s_fieldbit;           // (SYSTEM bit 4 is the field: TPP1 and later)

static struct {
	uint8_t ram[0x1000];         // 8000-8fff
	uint8_t vram[0x400], cram[0x400];
	uint8_t bg[0x1000];
	uint8_t spr[DMA_SIZE];
	uint8_t scroll[3], palbank, flip, dswbit;
	uint8_t prot0, prot1, prot_shift;
	uint8_t nmi_en, nmi_line, field;
	uint8_t wd_en, wd_count, in_reset;
	int irq;
	uint64_t end, cpu_frac, ay_frac;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t vram[0x400], cram[0x400];
	uint8_t bg[0x1000];
	uint8_t spr[DMA_SIZE];
	uint8_t scroll[3], palbank, flip;
} *s_snap;

static uint8_t *s_sprbm;   // (one line of the sprite bitmap: 512 pens)

// ---- memory ----
static uint8_t prot_r(int offset)
{
	if (offset == 0)
		return (uint8_t)((t->prot1 << t->prot_shift) | (t->prot0 >> (8 - t->prot_shift)));
	return 0;   // (the game only checks that bit 2 is clear)
}

static uint8_t mem_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x9000) {
		if (a >= 0x8c00) return t->ram[a - 0x8000];
		if (a < 0x8800) return s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS ? 0 : t->ram[a - 0x8000];
		return s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS ? t->ram[a - 0x8000] : 0;
	}
	if (a == 0x9000 && s_v == V_HS)
		return (uint8_t)eepser_do_read_93cxx(s_eep, (int64_t)s_cpu.cyc);
	if (a >= 0xe000 && a < 0xe020 && s_v == V_BL)
		return s_blprot[0x80 + (a - 0xe000)];
	if (a == 0xe000 || a == 0xe001)
		return s_v == V_TPP2N || s_v == V_HS ? 0 : prot_r(a & 1);
	return 0;
}

static void bg_w(uint16_t offset, uint8_t data)
{
	int shift;
	if (s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS) {
		shift = (offset >> 12) & 1 ? 4 : 0;
		offset &= 0xfff;
	} else
		shift = data & 0x80 ? 4 : 0;
	t->bg[offset] = (uint8_t)((t->bg[offset] & ~(0x0f << shift)) | ((data & 0xf) << shift));
}

static void mem_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000)
		return;
	if (a < 0x9000) {
		const int tpp2 = s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS;
		if (a >= 0x8c00 || (tpp2 ? a >= 0x8800 : a < 0x8800)) {
			t->ram[a - 0x8000] = v;
			if (s_ops)   // (the bootlegs' opcode space sees the RAM too)
				s_ops[a] = v;
		}
		return;
	}
	if (a == 0x9000 && s_v == V_HS) {   // (brazehs eeprom_w)
		eepser_di_write(s_eep, v & 1);
		eepser_cs_write(s_eep, (v >> 2) & 1, (int64_t)s_cpu.cyc);
		eepser_clk_write(s_eep, (v >> 1) & 1, (int64_t)s_cpu.cyc);
		return;
	}
	if (a >= 0xa000 && a < 0xa400) { t->vram[a - 0xa000] = v; return; }
	if (a >= 0xa400 && a < 0xa800) { t->cram[a - 0xa400] = v; return; }
	if (a >= 0xc000 && a < 0xe000) {
		if (a < 0xd000 || s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS)
			bg_w((uint16_t)(a - 0xc000), v);
		return;
	}
	if ((a == 0xe000 || a == 0xe001) && s_v != V_TPP2N && s_v != V_HS && s_v != V_BL) {
		if (a == 0xe000)
			t->prot_shift = v & 7;
		else {
			t->prot0 = t->prot1;
			t->prot1 = v;
		}
	}
}

static uint8_t z_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port & 3) {
	case 0: return (uint8_t)rbx_port_read(s_port[0]);
	case 1: return (uint8_t)rbx_port_read(s_port[1]);
	case 2: {
		uint8_t v = (uint8_t)rbx_port_read(s_port[2]);
		if (s_fieldbit)
			v = (uint8_t)((v & ~0x10) | ((t->field ^ 1) << 4));
		return v;
	}
	default: return ay8910_data_r(&s_ay);
	}
}
static void z_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (!(port & 2))
		ay8910_write(&s_ay, port & 1, v);
}

static uint8_t ay_a_r(void *u)   // DSW0, bit 7 from DSW1 (bit dswbit)
{
	(void)u;
	const uint8_t d = (uint8_t)rbx_port_read(s_port[3]);
	const uint8_t b = (uint8_t)((rbx_port_read(s_port[4]) >> t->dswbit) & 1);
	return (uint8_t)((d & 0x7f) | (b << 7));
}
static void ay_b_w(void *u, uint8_t data)
{
	(void)u;
	t->flip = data & 1;
	t->dswbit = (data & 0x0e) >> 1;
}

static void ld_i_hook(z80 *z)   // (refresh_w: the NMI enable is the refresh address's bit 8, I bit 0)
{
	if (z != &s_cpu)
		return;
	const uint8_t en = z->i & 1;
	if (en != t->nmi_en) {
		t->nmi_en = en;
		if (!en)
			t->nmi_line = 0;
	}
	if (s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS)
		t->wd_en = (z->i >> 1) & 1;
}

static void z_setup(void)
{
	z80_init(&s_cpu);
	s_cpu.read_byte = mem_read;
	s_cpu.write_byte = mem_write;
	s_cpu.port_in = z_in;
	s_cpu.port_out = z_out;
	s_cpu.read_map = s_map;
	s_cpu.op_rom = s_ops;
}

// ---- palette (compute_res_net, MAME resnet.cpp: VCC 5 V, Vbias 5 V, MB7051/MB7052 TTL inputs, Darlington, Sanyo EZV20)
typedef struct { double rbias; int num; double r[3]; } rn_chan;
static int res_net(int inputs, const rn_chan *c)
{
	const double vcc = 5.0, vbias = 5.0, vol = 0.05, voh = 4.0, ttlhres = 50;
	double rtotal = 0, v = 0;
	int open_col = 0;
	for (int i = 0; i < c->num; i++)
		if (c->r[i] != 0.0 && !((inputs >> i) & 1)) {
			rtotal += 1.0 / c->r[i];
			v += vol / c->r[i];
		}
	rtotal += 1.0 / c->rbias;
	v += vbias / c->rbias;
	if (v / rtotal > voh)
		open_col = 1;
	for (int i = 0; i < c->num; i++)
		if (c->r[i] != 0.0 && ((inputs >> i) & 1) && !open_col) {
			rtotal += 1.0 / (c->r[i] + ttlhres);
			v += voh / (c->r[i] + ttlhres);
		}
	rtotal = 1.0 / rtotal;
	v *= rtotal;
	v = v > 0.7 ? v : 0.7;   // (Darlington: minout 0.7, cut 0)
	v = vcc - v;             // (RES_NET_MONITOR_SANYO_EZV20)
	v = v - 0.7 > 0 ? v - 0.7 : 0;
	v = v < vcc - 1.4 ? v : vcc - 1.4;
	v = v / (vcc - 1.4) * vcc;
	return (int)(v * 255 / vcc + 0.4);
}
static const rn_chan txt_net[3] = { { 470, 3, { 1000, 470, 220 } }, { 470, 3, { 1000, 470, 220 } }, { 680, 2, { 470, 220, 0 } } };
static const rn_chan bak_net[3] = { { 470, 3, { 1200, 680, 470 } }, { 470, 3, { 1200, 680, 470 } }, { 680, 2, { 680, 470, 0 } } };
static uint32_t prom_rgb(uint8_t v, const rn_chan *n)
{
	const int r = res_net(v & 7, &n[0]), g = res_net((v >> 3) & 7, &n[1]), b = res_net((v >> 6) & 3, &n[2]);
	return (uint32_t)(r << 16 | g << 8 | b);
}

static void make_palettes(void)
{
	if (s_v == V_TNX1) {   // (tnx1_palette: two sprite PROM address pins tied, one not connected)
		for (int i = 0; i < 0x100; i++)
			s_sprpal[i] = s_sprpal[(i & 0x3f) | ((i & 0x20) << 1)];
	} else {               // (tpp1_palette: two char PROM address pins tied)
		for (int i = 0; i < 0x20; i++)
			s_prom[i + 0x20] = s_prom[((i & 0xf) | ((i & 0x8) << 1)) + 0x20];
	}
	for (int b = 0; b < 2; b++)
		for (int i = 0; i < 16; i++) {
			s_pal_bg[b][i] = prom_rgb(s_prom[16 * b + i], bak_net);
			s_pal_tx[b][i] = prom_rgb(s_prom[32 + 16 * b + i], txt_net);
		}
	for (int b = 0; b < 8; b++)
		for (int i = 0; i < 32; i++)
			s_pal_spr[b][i] = prom_rgb(s_sprpal[32 * b + i], txt_net);   // (obj_mb7052_net_info = the text network)
}

// ---- video ----
#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band);
static void bands_run(void)
{
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		run_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}
static int pp_render_help(int helper)
{
	const int one = helper & 0x100;
	helper &= 0xff;
	if (helper < 1 || helper > 2 || !__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		return 0;
	__atomic_add_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	int did = 0;
	if (__atomic_load_n(&s_band_active, __ATOMIC_SEQ_CST))
		for (;;) {
			const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
			if (bnd >= BANDS)
				break;
			run_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}
static void pp_render(void)
{
	uint32_t *pal = rbx_video.palette;
	const int pb = (s_snap->palbank >> 3) & 1;
	for (int i = 0; i < 16; i++) {
		pal[i] = s_pal_bg[pb][i];
		pal[16 + 2 * i] = 0;
		pal[16 + 2 * i + 1] = s_pal_tx[pb][i];
	}
	for (int i = 0; i < 32; i++)
		pal[48 + i] = s_pal_spr[s_snap->palbank & 7][i];
	bands_run();
}

// one band of lines (the frame split among the render thread and its helpers, render_help)
static void run_band(int band)
{
	const int y0 = VIS_Y0 + VIS_H * band / BANDS, y1 = VIS_Y0 + VIS_H * (band + 1) / BANDS;
	uint8_t s_sprbm[512];
	const int flip = s_snap->flip;
	const int tpp2 = s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS;
	const uint8_t *bg = s_snap->bg, *spr = s_snap->spr, *sc = s_snap->scroll;
	uint16_t bgline[256];
	for (int y = y0; y < y1; y++) {
		uint16_t *d = rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch;
		// background (every pixel from x / 2, y / 2)
		if (!(y & 1) || y == y0) {
			const uint16_t rovi = (uint16_t)((flip ? (y / 2) ^ 0xff : y / 2) + sc[1]);
			for (int hx = 0; hx < 256; hx++) {
				uint8_t p;
				if (tpp2) {
					const uint8_t roh = (uint8_t)(0x38 + hx + sc[0]);
					const int shift = (rovi >> 7) & 1 ? 4 : 0;
					p = (uint8_t)((bg[(rovi >> 8) & 1 ? (((rovi >> 1) & 0x3f) << 6) | ((roh >> 2) & 0x3f) : 0] >> shift) & 0xf);
				} else {
					const uint16_t roh = (uint16_t)(0x38 + hx + sc[0] + ((sc[2] & 1) << 8));
					const int shift = (s_v == V_TNX1 ? (roh >> 8) & 1 : (rovi >> 1) & 1) ? 4 : 0;
					p = (uint8_t)((bg[(rovi >> 8) & 1 ? (((rovi >> 2) & 0x3f) << 6) | ((roh >> 2) & 0x3f) : 0] >> shift) & 0xf);
				}
				bgline[hx] = p;
			}
		}
		for (int x = 0; x < VIS_W; x++)
			d[x] = bgline[x >> 1];
		// sprites (draw_sprites: the attributes of the line by x / 4, a later sprite's pen 0 clears)
		struct { int row, sx; uint8_t color; uint16_t code; int flipx, flipy; } at[64];
		memset(at, 0, sizeof(at));
		for (int offs = 4; offs < DMA_SIZE; offs += 4) {
			int sy = 0x200 - spr[offs + 1] * 2;
			int row = y - sy;
			if (flip) {
				sy ^= 0x1ff;
				row = sy - y;
			}
			if (row >= 0 && row < 16) {
				__typeof__(at[0]) *a = &at[spr[offs] >> 2];
				a->sx = spr[offs] * 2;
				a->row = row;
				a->code = (uint16_t)(((spr[offs + 2] & 0x7f) + ((spr[offs + 3] & 0x10) << 3) + ((spr[offs + 3] & 0x04) << 6)) ^ 0x1ff);
				a->color = spr[offs + 3] & 7;
				a->flipx = spr[offs + 2] & 0x80 ? 0xf : 0;
				a->flipy = spr[offs + 3] & 0x08 ? 0xf : 0;
			}
		}
		int any = 0, fx = 0;
		for (int i = 0; i < 64; i++) {
			const __typeof__(at[0]) *a = &at[i];
			if (!a->color)
				continue;
			if (!any) {
				memset(s_sprbm, 0, 512);
				any = 1;
			}
			const uint8_t *src = s_spr.pix + (size_t)(a->code % s_spr.count) * 256 + (a->row ^ a->flipy) * 16;
			const uint8_t base = (uint8_t)(48 + 4 * a->color);
			if ((s_v == V_BL) && fx != a->flipx) {   // (bootleg_sprites)
				int px = a->sx - 7;
				if (px >= 0 && px < 512) {
					if (flip)
						px ^= 0x1ff;
					s_sprbm[px] = 0;
				}
				fx = a->flipx;
			}
			for (int x = 0; x < 16; x++) {
				int px = a->sx + x - 6;
				if (px >= 0 && px < 512) {
					if (flip)
						px ^= 0x1ff;
					const uint8_t p = src[x ^ a->flipx];
					s_sprbm[px] = p ? (uint8_t)(base + p) : 0;
				}
			}
		}
		if (any)
			for (int x = 0; x < VIS_W; x++)
				if (s_sprbm[x])
					d[x] = s_sprbm[x];
		// characters (16 x 16 tiles of 8 x 8 characters doubled, pen 0 transparent; the tilemap flips with the screen)
		const int ty = flip ? 511 - y : y;
		const uint8_t *vr = s_snap->vram + (ty >> 4) * 32, *cr = s_snap->cram + (ty >> 4) * 32;
		const int cy = (ty >> 1) & 7;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = flip ? 511 - x : x;
			const int col = tx >> 4;
			const uint8_t bits = s_gfx1[(vr[col] * 8 + cy) & (s_gfx1_size - 1)];
			if ((bits >> ((tx >> 1) & 7)) & 1)
				d[x] = (uint16_t)(16 + 2 * (cr[col] & 0x0f) + 1);
		}
	}
}

static void vblank(void)
{
	// (MAME: the screen is drawn at vblank start, then screen_vblank latches the DMA copy, the scroll and the bank)
	rbx_video_wait_idle();
	memcpy(s_snap->vram, t->vram, sizeof(t->vram));
	memcpy(s_snap->cram, t->cram, sizeof(t->cram));
	memcpy(s_snap->bg, t->bg, sizeof(t->bg));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->scroll, t->scroll, 3);
	s_snap->palbank = t->palbank;
	s_snap->flip = t->flip;
	rbx_video_frame_done();

	memcpy(t->spr, t->ram + 0xc00, DMA_SIZE);
	memcpy(t->scroll, t->ram + 0xc00, 3);
	t->palbank = t->ram[0xc03];
	t->field ^= 1;
	if (t->nmi_en && !t->nmi_line) {
		t->nmi_line = 1;
		z80_gen_nmi(&s_cpu);
		z80_check_interrupts(&s_cpu, t->irq);
	} else if (t->nmi_en)
		t->nmi_line = 1;
	if (s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS) {   // (tpp2 watchdog)
		uint8_t wc = t->wd_count;
		if (t->nmi_en || !t->wd_en)
			wc = 0;
		else
			wc = (wc + 1) & 0xf;
		if ((wc ^ t->wd_count) & 4) {
			if (wc & 4) {
				const unsigned long cyc = s_cpu.cyc;
				z_setup();
				s_cpu.cyc = cyc;
				t->in_reset = 1;
				t->nmi_en = 0;
				t->nmi_line = 0;
			} else
				t->in_reset = 0;
			ay8910_reset(&s_ay);
		}
		t->wd_count = wc;
	}
}

// ---- init / frame ----
static void pp_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	if (s_ops)
		memset(s_ops + 0x8000, 0, sizeof(t->ram));
	z_setup();
	ay8910_reset(&s_ay);
}

static int variant_of(const char *set)
{
	static const struct { const char *set; int v; } tab[] = {
		{ "skyskipr", V_TNX1 }, { "popeye", V_TPP2 }, { "popeyeu", V_TPP2N }, { "popeyef", V_TPP2N },
		{ "popeyebl", V_BL }, { "popeyeb2", V_BL }, { "popeyeb3", V_TPP2N }, { "popeyej", V_TPP1 },
		{ "popeyejo", V_TPP1 }, { "popeyehs", V_HS },
	};
	for (size_t i = 0; i < sizeof(tab) / sizeof(tab[0]); i++)
		if (!strcmp(set, tab[i].set))
			return tab[i].v;
	return -1;
}
static int pp_supported(const char *machine) { return !strcmp(machine, "config"); }

static void pp_exit(void)
{
	rbx_video_wait_idle();
	z80_ld_i_hook = NULL;
	if (s_eep) {
		eepser_nv_save(s_eep);
		free(s_eep);
		s_eep = NULL;
	}
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_sprbm);
	s_sprbm = NULL;
	free(s_ops);
	s_ops = NULL;
	rbx_gfx_free(&s_spr);
	free(t);
	t = NULL;
}

static uint32_t bitswap(uint32_t v, int n, const int *bits)   // bitswap<n>(v, bits[0] (MSB) ... bits[n - 1])
{
	uint32_t r = 0;
	for (int i = 0; i < n; i++)
		r |= ((v >> bits[i]) & 1u) << (n - 1 - i);
	return r;
}
static int decrypt(uint8_t *rom, uint32_t len, const int *abits, uint32_t axor, const int *dbits)
{
	uint8_t *buf = malloc(len);
	if (!buf)
		return -1;
	for (uint32_t i = 0; i < len; i++)
		buf[i] = (uint8_t)bitswap(rom[(bitswap(i, 16, abits) ^ axor) & (len - 1)], 8, dbits);
	memcpy(rom, buf, len);
	free(buf);
	return 0;
}

static int nibbles(const char *name, uint8_t *dst, uint32_t size, int invert)   // ROM_LOAD_NIB_LOW / _HIGH pairs
{
	char lo_n[32], hi_n[32];
	uint32_t ls = 0, hs = 0;
	snprintf(lo_n, sizeof(lo_n), "%s:nib_low", name);
	snprintf(hi_n, sizeof(hi_n), "%s:nib_high", name);
	const uint8_t *lo = rbx_region_opt(lo_n, &ls), *hi = rbx_region_opt(hi_n, &hs);
	if (!lo || !hi || ls < size || hs < size)
		return -1;
	for (uint32_t i = 0; i < size; i++) {
		const uint8_t v = (uint8_t)((lo[i] & 0x0f) | (hi[i] << 4));
		dst[i] = invert ? (uint8_t)~v : v;
	}
	return 0;
}

static int pp_init(const rbx_game *g)
{
	s_v = variant_of(g->set);
	if (s_v < 0) {
		rbx_fail("%s: set not emulated", g->set);
		return -1;
	}
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	s_sprbm = calloc(1, 512);
	if (!t || !s_snap || !s_sprbm) {
		rbx_fail("%s: out of memory", g->set);
		pp_exit();
		return -1;
	}
	uint32_t ps = 0, gs = 0;
	uint8_t *rom = rbx_region("maincpu", &s_rom_size);
	s_gfx1 = rbx_region("gfx1", &s_gfx1_size);
	uint8_t *gfx2 = rbx_region("gfx2", &gs);
	const uint8_t *proms = rbx_region("proms", &ps);
	const int inv = s_v == V_BL;   // (ROMREGION_INVERT: proms and sprpal of the bootlegs)
	if (!rom || !s_gfx1 || !gfx2 || !proms || ps < 0x40 || nibbles("sprpal", s_sprpal, 0x100, inv)) {
		rbx_fail("%s: ROM regions missing", g->set);
		pp_exit();
		return -1;
	}
	memcpy(s_prom, proms, 0x40);   // (the core inverted the proms region already)
	s_rom = rom;
	static const int tnx1_a[16] = { 15, 14, 13, 12, 11, 10, 8, 7, 0, 1, 2, 4, 5, 9, 3, 6 };
	static const int tpp2_a[16] = { 15, 14, 13, 12, 11, 10, 8, 7, 6, 3, 9, 5, 4, 2, 1, 0 };
	static const int dbits[8] = { 3, 4, 2, 5, 1, 6, 0, 7 };
	int rc = 0;
	if (s_v == V_TNX1 || s_v == V_TPP1)
		rc = decrypt(rom, s_rom_size, tnx1_a, 0xfc, dbits);
	else if (s_v != V_BL)
		rc = decrypt(rom, s_rom_size, tpp2_a, 0x3f, dbits);
	s_blprot = NULL;
	if (s_v == V_BL) {   // (popeyebl_state::decrypt_rom: the PROM pair at e000, opcodes ^ 0xf, data ^ 3)
		static uint8_t bl[0x100];
		if (nibbles("blprot", bl, 0x100, 0)) {
			rbx_fail("%s: ROM regions missing", g->set);
			pp_exit();
			return -1;
		}
		for (int i = 0; i < 0x80; i++) {
			bl[i] ^= 0xf;
			bl[i + 0x80] ^= 0x3;
		}
		s_blprot = bl;
		s_ops = calloc(1, 0x10000);
		if (!s_ops) rc = -1;
		else {
			memcpy(s_ops, rom, s_rom_size < 0x8000 ? s_rom_size : 0x8000);
			memcpy(s_ops + 0xe000, bl, 0x20);
		}
	}
	if (s_v == V_HS) {   // (brazehs: its own program ROM, decrypted, and a 93C46 at 9000)
		uint32_t hs = 0;
		uint8_t *b = rbx_region("brazehs", &hs);
		static const int ha[16] = { 15, 10, 8, 9, 13, 14, 12, 11, 7, 6, 5, 4, 3, 2, 1, 0 };
		static const int hd[8] = { 1, 4, 5, 7, 6, 0, 3, 2 };
		if (!b || hs < 0x8000) rc = -1;
		else {
			uint8_t *buf = malloc(hs);
			if (!buf) rc = -1;
			else {
				for (uint32_t i = 0; i < hs; i++)
					buf[i] = (uint8_t)bitswap(b[bitswap(i, 16, ha) & (hs - 1)], 8, hd);
				memcpy(b, buf, hs);
				free(buf);
				s_rom = b;
				s_rom_size = 0x8000;
			}
		}
		s_eep = calloc(1, sizeof(*s_eep));
		if (!s_eep) rc = -1;
		else {
			eepser_init(s_eep, EEPSER_93CXX, 128, 8, CPU_CLOCK);
			eepser_default(s_eep, NULL, 0);
			eepser_nv_load(s_eep, g->set);
		}
	}
	// sprites: 16 x 16, 2 planes (RGN_FRAC(1, 4) elements)
	{
		const uint32_t q = gs / 4 * 8;   // (RGN_FRAC(1, 4) in bits)
		uint32_t planes[2] = { 0, gs / 2 * 8 }, xo[16], yo[16];
		for (int i = 0; i < 8; i++) {
			xo[i] = q + 7 - i;
			xo[8 + i] = 7 - i;
		}
		for (int i = 0; i < 16; i++)
			yo[i] = (15 - i) * 8;
		const rbx_gfx_layout l = { 16, 16, 2, planes, xo, yo, 16 * 8 };
		if (!rc)
			rc = rbx_gfx_decode(&s_spr, &l, gfx2, gs / 4);
	}
	make_palettes();
	// (0.40; TPP2's netlist filter left out: its level, about 2.1 times the plain outputs' (MAME's WAV, AC RMS), instead)
	const int tpp2 = s_v == V_TPP2 || s_v == V_TPP2N || s_v == V_HS;
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, tpp2 ? 215 : 102, 4, 0);
	s_ay.port_a_read = ay_a_r;
	s_ay.port_b_write = ay_b_w;
	s_rate = ay8910_rate(&s_ay);
	s_mix_cap = (int)(s_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (rc || !s_mix || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, 80)) {
		rbx_fail("%s: out of memory", g->set);
		pp_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0x80; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map[p] = s_rom + p * 256;
	static const char *const names[5] = { "P1", "P2", "SYSTEM", "DSW0", "DSW1" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	s_fieldbit = s_v != V_TNX1;
	z80_ld_i_hook = ld_i_hook;
	pp_reset();
	return 0;
}

static void pp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int n = 0;
	for (int line = 0; line < LINES; line += CHUNK) {
		if (line == VBL_LINE)
			vblank();
		t->end += (uint64_t)rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES / CHUNK);
		if (t->in_reset)
			s_cpu.cyc = (unsigned long)t->end;
		else if ((long)(s_cpu.cyc - (unsigned long)t->end) < 0)
			z80_run(&s_cpu, (unsigned long)t->end, &t->irq, 1);
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ay_frac, AY_CLOCK, FRAME_MHZ, LINES / CHUNK);
		n += ay8910_render(&s_ay, clocks, s_mix + n, s_mix_cap - n);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

static int pp_state(void *ctx, int load)
{
	int rc = 0;
	if (load)
		rbx_video_wait_idle();
	rc |= rbx_state_io(ctx, "popeye", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "pp_cpu", &c, sizeof(c));
	if (!rc && load) {
		s_cpu = c;
		s_cpu.read_byte = mem_read;
		s_cpu.write_byte = mem_write;
		s_cpu.port_in = z_in;
		s_cpu.port_out = z_out;
		s_cpu.userdata = NULL;
		s_cpu.read_map = s_map;
		s_cpu.op_rom = s_ops;
		if (s_ops)
			memcpy(s_ops + 0x8000, t->ram, sizeof(t->ram));
	}
	rc |= rbx_state_io(ctx, "pp_ay", &s_ay, (uint32_t)AY8910_STATE_END);
	if (s_eep)
		rc |= eepser_state(s_eep, ctx, load, "pp_eep");
	return rc ? -1 : 0;
}

static int pp_save(void *ctx) { return pp_state(ctx, 0); }
static int pp_load(void *ctx) { return pp_state(ctx, 1); }

const rbx_driver rbx_drv_popeye = { "Nintendo Popeye", pp_init, pp_exit, pp_reset, pp_frame, pp_save, pp_load,
                                    pp_supported, pp_render, pp_render_help };
