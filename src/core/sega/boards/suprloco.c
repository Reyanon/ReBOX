/*  Sega Super Locomotive.
    Ported from MAME 0.289 src/mame/sega/suprloco.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari).
    The main CPU is a Sega 315-5015 (an encrypted Z80) at 4 MHz, IRQ 0 at VBLANK; the sound Z80 at 4 MHz, IRQ 0 at
    240 Hz and NMI from the 8255's port C bit 7 (inverted), reading the 8255's port A (with the PC6 strobe). Two
    SN76489A at 4 and 2 MHz. A 32 x 32 tilemap of 8x8 4 bpp tiles (3 bpp in the ROMs, turned into 4 bpp through a PROM
    at init) with a scroll per row; tiles of category 1 cover the sprites. Sprites are lines of 4-bit pixels in a ROM
    (15 ends a line), each row a skip on. 60 Hz, 256 lines, visible 240 x 224.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../machine/segacrpt.h"
#include "../../sound/sn76496.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 4000000u
#define LINES 256
#define VIS_X0 8
#define VIS_W 240
#define VIS_H 224
#define FRAME_MHZ 60000
#define SN_DIV 42                // (4 MHz / 2 / 42: the 2 MHz chip / 21, the same rate)

static uint8_t *s_rom, *s_snd, *s_sprrom;
static uint32_t s_rom_size, s_snd_size, s_sprrom_size;
static uint8_t *s_ops;           // (the decrypted opcodes, 64 KB)
static rbx_gfx s_chr;
static uint32_t s_pens[768];
static int s_port[5];
static sn76496_t s_sn[2];
static i8255_t s_ppi;
static z80 s_cpu, s_scpu;
static const uint8_t *s_map[256], *s_smap[256];
static int32_t s_mix[1024];
static uint32_t s_line_q;        // (CPU cycles a line, 16.16)

static struct suprloco_state {
	uint8_t ram[0x800], vram[0x700], spr[0x200], scrollram[0x20], vram2[0xe0];
	uint8_t sram[0x800];
	int16_t rowscroll[32];
	uint8_t control, flip, nmi_line;
	int irq, sirq;
	uint64_t tq, stq, sirq_acc;
	uint32_t sn2_half;
	uint8_t state_end;
} b;

static struct {
	uint8_t vram[0x700], spr[0x200];
	int16_t rowscroll[32];
	uint8_t control, flip;
} *s_snap;

// ---- the 8255 ----
static void ppi_pb(void *u, uint8_t v)   // control_w
{
	(void)u;
	b.flip = (v >> 7) & 1;
	b.control = v;
}
static void ppi_pc(void *u, uint8_t v)
{
	(void)u;
	const uint8_t nmi = !((v >> 7) & 1);
	if (nmi && !b.nmi_line)
		z80_gen_nmi(&s_scpu);
	b.nmi_line = nmi;
}

// ---- the main CPU ----
static uint8_t cpu_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xc200) return b.spr[a - 0xc000];
	if (a < 0xc800) return 0;
	if (a < 0xe000) {
		if (a == 0xc800) return (uint8_t)rbx_port_read(s_port[0]);
		if (a == 0xd000) return (uint8_t)rbx_port_read(s_port[1]);
		if (a == 0xd800) return (uint8_t)rbx_port_read(s_port[2]);
		return 0;
	}
	if (a == 0xe000) return (uint8_t)rbx_port_read(s_port[3]);
	if (a == 0xe001) return (uint8_t)rbx_port_read(s_port[4]);
	if (a >= 0xe800 && a < 0xe804) return i8255_read(&s_ppi, a & 3);
	if (a >= 0xf000 && a < 0xf700) return b.vram[a - 0xf000];
	if (a >= 0xf700 && a < 0xf7e0) return b.vram2[a - 0xf700];
	if (a >= 0xf7e0 && a < 0xf800) return b.scrollram[a - 0xf7e0];
	if (a >= 0xf800) return b.ram[a - 0xf800];
	return 0;
}
static void cpu_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xc200) b.spr[a - 0xc000] = v;
	else if (a >= 0xe800 && a < 0xe804) i8255_write(&s_ppi, a & 3, v);
	else if (a >= 0xf000 && a < 0xf700) b.vram[a - 0xf000] = v;
	else if (a >= 0xf700 && a < 0xf7e0) b.vram2[a - 0xf700] = v;
	else if (a >= 0xf7e0 && a < 0xf800) {   // scrollram_w (the flip at the write)
		b.scrollram[a - 0xf7e0] = v;
		b.rowscroll[a - 0xf7e0] = (int16_t)(v - (b.flip ? -8 : 8));
	} else if (a >= 0xf800) b.ram[a - 0xf800] = v;
}

// ---- the sound CPU ----
static uint8_t snd_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_snd_size ? s_snd[a] : 0;
	if (a < 0x8800) return b.sram[a - 0x8000];
	if (a == 0xe000) return i8255_acka_r(&s_ppi);
	return 0;
}
static void snd_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800) b.sram[a - 0x8000] = v;
	else if (a >= 0xa000 && a < 0xa004) sn76496_write(&s_sn[0], v);
	else if (a >= 0xc000 && a < 0xc004) sn76496_write(&s_sn[1], v);
}

static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- video ----
static void draw_sprites(uint16_t *bm, int pitch, const uint8_t *pri)
{
	const int flip = s_snap->flip;
	for (int n = 0; n < 0x20; n++) {
		const uint8_t *r = s_snap->spr + 0x10 * n;
		if (r[2] == 0xff)
			continue;
		int src = r[6] + (r[7] << 8);
		const int16_t skip = (int16_t)(r[4] + (r[5] << 8));
		const int height = r[1] - r[0];
		const uint32_t pen_base = 0x100 + 0x10 * (r[3] & 3) + ((s_snap->control & 0x20) ? 0x100 : 0);
		const int sx = r[2], sy = r[0] + 1;
		int adjy = flip ? sy + height - 1 : sy;
		const int dy = flip ? -1 : 1;
		for (int row = 0; row < height; row++, adjy += dy) {
			src += skip;
			int col = 0;
			const int flipx = src & 0x8000;
			int o = src & 0x7fff;
			for (;;) {
				const uint8_t data = s_sprrom[o & 0x7fff];
				o += flipx ? -1 : 1;
				const int c1 = flipx ? data & 0x0f : data >> 4, c2 = flipx ? data >> 4 : data & 0x0f;
				for (int k = 0; k < 2; k++) {
					const int c = k ? c2 : c1;
					if (c == 15)
						goto next_row;
					if (c) {
						int x = sx + col + k, y = adjy;
						if (flip) {
							x = 255 - x;
							y = 255 - y;
						}
						x -= VIS_X0;
						if (x >= 0 && x < VIS_W && y >= 0 && y < VIS_H && !pri[y * VIS_W + x])
							bm[y * pitch + x] = (uint16_t)(pen_base + (uint32_t)c);
					}
				}
				col += 2;
				if (col > 512)
					break;   // (a line without its end mark)
			}
		next_row:;
		}
	}
}

static uint8_t *s_pri;   // (the category-1 tile pixels: they cover the sprites)

static void suprloco_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		// (flipped, turned around the visible area's centre: 0 + 224 - 256 = -32 in y, 8 + 248 - 256 = 0 in x)
		const int ly = flip ? 255 - ((y + 32) & 255) : y;
		const int row = (ly >> 3) * 32, py = (ly & 7) * 8;
		const int rs = s_snap->rowscroll[ly >> 3];
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * VIS_W;
		for (int x = 0; x < VIS_W; x++) {
			const int sx = x + VIS_X0;
			const int lx = flip ? 255 - ((sx - rs) & 255) : (sx + rs) & 255;
			const int i = row + (lx >> 3);
			const uint8_t attr = s_snap->vram[(2 * i + 1) % 0x700];
			const uint32_t code = s_snap->vram[(2 * i) % 0x700] | ((attr & 3u) << 8);
			d[x] = (uint16_t)(((attr & 0x1c) >> 2) * 16 + s_chr.pix[rbx_wrap(code, s_chr.count) * 64 + py + (lx & 7)]);
			pr[x] = (attr >> 5) & 1;
		}
	}
	draw_sprites(bm, pitch, s_pri);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->rowscroll, b.rowscroll, sizeof(b.rowscroll));
	s_snap->control = b.control;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void suprloco_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	const uint64_t sirq_period = (uint64_t)CPU_HZ * 1000 / 240;   // (cycles x 1000)
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H) {
			vblank_capture();
			b.irq = 1;   // (irq0_line_hold)
		}
		b.tq += s_line_q;
		if ((long)(s_cpu.cyc - (unsigned long)(b.tq >> 16)) < 0)
			z80_run(&s_cpu, (unsigned long)(b.tq >> 16), &b.irq, 1);
		const unsigned long start = s_scpu.cyc;
		b.stq += s_line_q;
		const unsigned long end = (unsigned long)(b.stq >> 16);
		while ((long)(s_scpu.cyc - end) < 0) {   // (the 240 Hz IRQ at its cycle)
			const uint64_t next = (b.sirq_acc + 999) / 1000;
			const unsigned long stop = (long)((unsigned long)next - end) < 0 ? (unsigned long)next : end;
			if ((long)(s_scpu.cyc - stop) < 0)
				z80_run(&s_scpu, stop, &b.sirq, 1);
			if ((long)(s_scpu.cyc - (unsigned long)next) >= 0) {
				b.sirq = 1;
				b.sirq_acc += sirq_period;
			}
		}
		const uint32_t n_cyc = (uint32_t)(s_scpu.cyc - start);
		int n = sn76496_render(&s_sn[0], n_cyc, s_mix, 1024);
		b.sn2_half += n_cyc;
		n = sn76496_render(&s_sn[1], b.sn2_half >> 1, s_mix, 1024);
		b.sn2_half &= 1;
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	}
}

static void cpu_setup(z80 *z, int snd)
{
	z->read_byte = snd ? snd_r : cpu_r;
	z->write_byte = snd ? snd_w : cpu_w;
	z->port_in = no_in;
	z->port_out = no_out;
	z->userdata = NULL;
	z->read_map = snd ? s_smap : s_map;
	z->op_rom = snd ? NULL : s_ops;
}

static void suprloco_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int i = 0; i < 32; i++)
		b.rowscroll[i] = 0;
	z80_init(&s_cpu);
	cpu_setup(&s_cpu, 0);
	s_cpu.int_data = 0xff;
	z80_init(&s_scpu);
	cpu_setup(&s_scpu, 1);
	s_scpu.int_data = 0xff;
	for (int i = 0; i < 2; i++)
		sn76496_reset(&s_sn[i]);
	b.sirq_acc = (uint64_t)CPU_HZ * 1000 / 240;
	i8255_reset(&s_ppi);
}

static int suprloco_supported(const char *machine) { return !strcmp(machine, "suprloco"); }

static void suprloco_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr);
	free(s_ops);
	s_ops = NULL;
	free(s_pri);
	s_pri = NULL;
	free(s_snap);
	s_snap = NULL;
}

static void palette_init(const uint8_t *prom)
{
	for (int i = 0; i < 512; i++) {
		const uint8_t c = prom[i];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int bl = 0x47 * ((c >> 6) & 1) + 0x97 * ((c >> 7) & 1);
		s_pens[i] = (uint32_t)(r << 16 | g << 8 | bl);
		if (i >= 256)
			s_pens[i + 256] = (uint32_t)(r << 16 | g << 8 | ((i & 0x0f) == 0x09 ? 0xff : bl));
	}
}

// init_suprloco: the 3 bpp tiles to 4 bpp through the lookup PROM (into the region from 0x6000)
static void convert_chars(uint8_t *chars, const uint8_t *prom)
{
	uint8_t *source = chars, *dest = chars + 0x6000;
	const uint8_t *lookup = prom + 0x200;
	for (int i = 0; i < 0x80; i++, lookup += 8)
		for (int j = 0; j < 0x40; j++, source++, dest++) {
			dest[0] = dest[0x2000] = dest[0x4000] = dest[0x6000] = 0;
			for (int k = 0; k < 8; k++) {
				const int cs = (((source[0x0000] >> k) & 1) << 2) | (((source[0x2000] >> k) & 1) << 1) |
				               ((source[0x4000] >> k) & 1);
				const int cd = lookup[cs];
				dest[0x0000] |= (uint8_t)(((cd >> 3) & 1) << k);
				dest[0x2000] |= (uint8_t)(((cd >> 2) & 1) << k);
				dest[0x4000] |= (uint8_t)(((cd >> 1) & 1) << k);
				dest[0x6000] |= (uint8_t)((cd & 1) << k);
			}
		}
}

static int suprloco_init(const rbx_game *g)
{
	uint32_t cs = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_snd = rbx_region("audiocpu", &s_snd_size);
	s_sprrom = rbx_region("sprites", &s_sprrom_size);
	uint8_t *chars = rbx_region("chars", &cs), *prom = rbx_region("proms", &ps);
	if (!s_rom || s_rom_size < 0xc000 || !s_snd || !s_sprrom || s_sprrom_size < 0x8000 || !chars || cs < 0xe000 || !prom ||
	    ps < 0x600) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	palette_init(prom);
	convert_chars(chars, prom);
	s_ops = calloc(1, 0x10000);
	s_pri = calloc(1, VIS_W * VIS_H);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_ops || !s_pri || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		suprloco_exit();
		return -1;
	}
	segacrpt_decode("315-5015", s_rom, s_ops);
	memcpy(s_ops + 0x8000, s_rom + 0x8000, 0x4000);
	{
		static const uint32_t pl[4] = { 0, 1024 * 64, 2 * 1024 * 64, 3 * 1024 * 64 };
		static const uint32_t cx[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		const rbx_gfx_layout lc = { 8, 8, 4, pl, cx, cy, 64 };
		if (rbx_gfx_decode(&s_chr, &lc, chars + 0x6000, 0x2000)) {
			rbx_fail("%s: out of memory", g->set);
			suprloco_exit();
			return -1;
		}
	}
	static const char *const ports[5] = { "SYSTEM", "P1", "P2", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(ports[i]);
	sn76496_init(&s_sn[0], CPU_HZ, SN76489A_CONFIG, 256, SN_DIV, 0);
	sn76496_init(&s_sn[1], CPU_HZ / 2, SN76489A_CONFIG, 256, SN_DIV / 2, 0);
	memset(&s_ppi, 0, sizeof(s_ppi));
	s_ppi.out_pb = ppi_pb;
	s_ppi.out_pc = ppi_pc;
	s_ppi.tri_pa = 0xff;
	s_ppi.tri_pb = 0;
	s_ppi.tri_pc = 0xff;
	if (rbx_audio_setup(sn76496_rate(&s_sn[0])) || rbx_video_setup(VIS_W, VIS_H, 768)) {
		rbx_fail("%s: out of memory", g->set);
		suprloco_exit();
		return -1;
	}
	s_line_q = (uint32_t)(((uint64_t)CPU_HZ << 16) / (60 * LINES));
	memset(s_map, 0, sizeof(s_map));
	memset(s_smap, 0, sizeof(s_smap));
	for (uint32_t p = 0; p < 0xc0; p++)
		s_map[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x80; p++)
		if (p * 256 + 256 <= s_snd_size)
			s_smap[p] = s_snd + p * 256;
	suprloco_reset();
	return 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int snd, int load)
{
	z80 m = *z;
	const int rc = rbx_state_io(ctx, tag, &m, sizeof(m));
	if (!rc && load) {
		cpu_setup(&m, snd);
		*z = m;
	}
	return rc;
}

static int suprloco_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "suprloco", &b, (uint32_t)offsetof(struct suprloco_state, state_end));
	rc |= rbx_state_io(ctx, "sn0", &s_sn[0], sn76496_state_size());
	rc |= rbx_state_io(ctx, "sn1", &s_sn[1], sn76496_state_size());
	rc |= rbx_state_io(ctx, "ppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	rc |= z_state(ctx, "main", &s_cpu, 0, load);
	rc |= z_state(ctx, "snd", &s_scpu, 1, load);
	return rc ? -1 : 0;
}

static int suprloco_save(void *ctx) { return suprloco_state_io(ctx, 0); }
static int suprloco_load(void *ctx) { return suprloco_state_io(ctx, 1); }

const rbx_driver rbx_drv_suprloco = { "Sega Super Locomotive", suprloco_init, suprloco_exit, suprloco_reset, suprloco_frame,
                                      suprloco_save, suprloco_load, suprloco_supported, suprloco_render, NULL };
