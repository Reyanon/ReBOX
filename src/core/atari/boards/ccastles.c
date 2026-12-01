/*  Atari Crystal Castles. Ported from MAME src/mame/atari/ccastles.cpp (BSD-3-Clause, copyright-holders: Pat Lawrence,
    Aaron Giles) and the X2212 NVRAM (src/devices/machine/x2212.cpp, BSD-3-Clause, copyright-holders: Aaron Giles).
    A 6502 at 1.25 MHz; a 256 x 256 4 bpp bitmap in RAM written through the write-protect PROM (and the "bit mode"
    port with its auto-incremented x / y), scrolled; 8x16x3 sprites from a double-buffered list mixed through the
    priority PROM; 32 colours from RAM; two POKEYs (the second's ALLPOT the IN1 port), the trackball on LETA0-3, two
    X2212 NVRAMs. The visible lines, the vblank and the IRQ lines from the sync PROM; the screen drawn up to each IRQ
    and each horizontal scroll change (MAME's partial updates).
    Not done: the POKEYs' op-amp output, flip screen (cocktail).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/pokey.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define LINES 256
#define FRAME_MHZ 61035            // 5 MHz / (320 x 256)
#define CLK_LINE 80                // (1.25 MHz: 320 pixels at 4 a clock)

static uint8_t *s_rom, *s_gfx, *s_sync, *s_wp, *s_pri;
static uint32_t s_rom_size, s_gfx_size, s_sync_size, s_wp_size, s_pri_size;
static uint8_t *s_spr;             // decoded sprites: 256 x (8 x 16) pens
static int s_vb_start, s_vb_end;   // the visible lines: vb_end .. vb_start - 1
static int s_port_in0, s_port_in1, s_leta[4];
static double s_w[3];

static struct cc_state {
	uint8_t vram[0x8000];
	uint8_t ram[0x1000];           // 0x8000-0x8fff (the sprite lists at 0x8e00)
	uint8_t nv_ram[256], nv_e2[256];
	uint8_t pal[0x20], palr[0x20];   // (palr: the write address's bit 5, red's high bit)
	uint8_t latch0[8], latch1[8];
	uint8_t bm_addr[2], hscroll, vscroll, irq_state, nv_store;
	int64_t snd_done;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
static pokey_t s_pokey[2];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int16_t *s_tmp;
static char s_nv_path[512];
static int s_line, s_next_line;
static uint8_t *s_lbuf;            // the screen's pens (32 = black), drawn as the frame runs
static struct {
	uint8_t lbuf[VIS_W * LINES];
	uint8_t pal[0x20], palr[0x20];
} *s_snap;

// ---- MAME's compute_resistor_weights (resnet.cpp) for 22k / 10k / 4.7k with a 1k pull-down, scaled to 255 ----
static void weights(void)
{
	static const double r[3] = { 22000, 10000, 4700 };
	double sum = 1.0 / 1000;   // (the pull-down)
	for (int i = 0; i < 3; i++)
		sum += 1.0 / r[i];
	double max = 0;
	for (int i = 0; i < 3; i++) {
		s_w[i] = (1.0 / r[i]) / sum;
		max += s_w[i];
	}
	for (int i = 0; i < 3; i++)
		s_w[i] = s_w[i] * 255.0 / max;
}
static int combine(int b0, int b1, int b2) { return (int)(s_w[0] * b0 + s_w[1] * b1 + s_w[2] * b2 + 0.5); }

// ---- sound ----
static void snd_sync(void)
{
	const int64_t now = s_cpu.cycles;
	if (now <= b.snd_done)
		return;
	const uint32_t clocks = (uint32_t)(now - b.snd_done);
	b.snd_done = now;
	int n = 0;
	for (int i = 0; i < 2; i++) {
		const int k = pokey_advance(&s_pokey[i], clocks, s_tmp, s_mix_cap - s_mix_n);
		for (int j = 0; j < k; j++)
			s_mix[s_mix_n + j] += s_tmp[j];
		n = k;
	}
	s_mix_n += n;
}

// ---- the bitmap's accesses ----
static void write_vram(uint16_t addr, uint8_t data, int bitmd, int pixba)
{
	uint8_t *dest = &b.vram[addr & 0x7ffe];
	const uint8_t promaddr = (uint8_t)((((addr & 0xf000) == 0) << 7) | ((addr & 0x0c00) >> 5) | ((!bitmd) << 4) |
	                                   ((addr & 0x0001) << 2) | pixba);
	const uint8_t wp = s_wp[promaddr % s_wp_size];
	if (!(wp & 1)) dest[0] = (uint8_t)((dest[0] & 0xf0) | (data & 0x0f));
	if (!(wp & 2)) dest[0] = (uint8_t)((dest[0] & 0x0f) | (data & 0xf0));
	if (!(wp & 4)) dest[1] = (uint8_t)((dest[1] & 0xf0) | (data & 0x0f));
	if (!(wp & 8)) dest[1] = (uint8_t)((dest[1] & 0x0f) | (data & 0xf0));
}
static void bitmode_autoinc(void)
{
	if (!b.latch1[0]) b.bm_addr[0] = (uint8_t)(b.latch1[2] ? b.bm_addr[0] - 1 : b.bm_addr[0] + 1);
	if (!b.latch1[1]) b.bm_addr[1] = (uint8_t)(b.latch1[3] ? b.bm_addr[1] - 1 : b.bm_addr[1] + 1);
}

// ---- the screen ----
static void draw_lines(int y0, int y1)   // (lines y0 .. y1 - 1)
{
	static uint8_t mo[VIS_W];
	const uint8_t *sp = &b.ram[0xe00 + (b.latch1[7] & 1) * 0x100];
	for (int y = y0; y < y1; y++) {
		uint8_t *d = s_lbuf + y * VIS_W;
		if (s_sync[y & 0xff] & 1) {
			memset(d, 32, VIS_W);
			continue;
		}
		memset(mo, 0x0f, sizeof(mo));
		for (int offs = 0; offs < 320 / 2; offs += 4) {   // (transpen 7; a later sprite over an earlier)
			const int x = sp[offs + 3], sy = 256 - 16 - sp[offs + 1];
			const int row = y - sy;
			if (row < 0 || row >= 16)
				continue;
			const int color = sp[offs + 2] >> 7;
			const uint8_t *g = s_spr + (uint32_t)sp[offs] * 128 + (uint32_t)row * 8;
			for (int k = 0; k < 8; k++) {
				const int dx = x + k;
				if (dx >= VIS_W)
					break;
				if (g[k] != 7)
					mo[dx] = (uint8_t)(color * 8 + g[k]);
			}
		}
		int effy = ((y - s_vb_end) + b.vscroll) & 0xff;
		if (effy < 24)
			effy = 24;
		const uint8_t *src = &b.vram[effy * 128];
		for (int x = 0; x < VIS_W; x++) {
			const int effx = (b.hscroll + x) & 255;
			uint8_t pix = (uint8_t)((src[effx / 2] >> ((effx & 1) * 4)) & 0x0f);
			const uint8_t mopix = mo[x];
			const uint8_t pr = s_pri[(0x40 | ((mopix & 7) << 2) | ((mopix & 8) >> 2) | ((pix & 8) >> 3)) % s_pri_size];
			if (pr & 2)
				pix = mopix;
			d[x] = (uint8_t)(pix | (pr & 1) << 4);
		}
	}
}
static void partial(int upto)   // (lines up to upto, inclusive: MAME's update_partial(vpos))
{
	upto++;
	if (upto > LINES)
		upto = LINES;
	if (upto > s_next_line) {
		draw_lines(s_next_line, upto);
		s_next_line = upto;
	}
}
static void cc_render(void)
{
	for (int i = 0; i < 0x20; i++) {   // paletteram_w (the address bit 5 is red's high bit)
		const uint8_t data = s_snap->pal[i];
		const int r = ((data & 0xc0) >> 6) | (s_snap->palr[i] << 2), bl = (data & 0x38) >> 3, g = data & 7;
		(void)bl;
		const int R = combine((~r >> 0) & 1, (~r >> 1) & 1, (~r >> 2) & 1);
		const int G = combine((~g >> 0) & 1, (~g >> 1) & 1, (~g >> 2) & 1);
		const int B = combine((~bl >> 0) & 1, (~bl >> 1) & 1, (~bl >> 2) & 1);
		rbx_video.palette[i] = (uint32_t)(R << 16 | G << 8 | B);
	}
	rbx_video.palette[32] = 0;
	uint16_t *bm = rbx_video.bitmap;
	for (int y = s_vb_end; y < s_vb_start; y++) {
		uint16_t *d = bm + (y - s_vb_end) * rbx_video.pitch;
		const uint8_t *s = s_snap->lbuf + y * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

// ---- the 6502 ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t allpot(void *ctx) { (void)ctx; return portv(s_port_in1); }
static void set_bank(void)
{
	const uint8_t *base = s_rom + (b.latch0[7] ? 0x10000 : 0xa000);
	for (int p = 0xa0; p < 0xe0; p++)
		s_cpu.rpage[p] = base + (p - 0xa0) * 256;
}
static void nv_store_w(void)
{
	const int st = !b.latch0[2] && b.latch0[3];
	if (st && !b.nv_store)
		memcpy(b.nv_e2, b.nv_ram, sizeof(b.nv_e2));
	b.nv_store = (uint8_t)st;
}
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a == 0x0002) {   // bitmode_r
		const uint16_t addr = (uint16_t)((b.bm_addr[1] << 7) | (b.bm_addr[0] >> 1));
		const uint8_t r = (uint8_t)(b.vram[addr] << ((~b.bm_addr[0] & 1) * 4));
		bitmode_autoinc();
		return (uint8_t)(r | 0x0f);
	}
	if (a < 0x8000) return b.vram[a];   // (page 0: through here for 0x0002)
	if ((a & 0xfc00) == 0x9000) return b.nv_ram[a & 0xff];
	if ((a & 0xfe00) == 0x9400) return portv(s_leta[a & 3]);
	if ((a & 0xfe00) == 0x9600) {   // IN0: bit 5 the vblank (the sync PROM's bit 0)
		if (s_port_in0 >= 0)
			rbx_port_custom(s_port_in0, 0x20, (s_sync[s_line & 0xff] & 1) ? 0x20 : 0);
		return portv(s_port_in0);
	}
	if ((a & 0xfe00) == 0x9800 || (a & 0xfe00) == 0x9a00) {
		snd_sync();
		return pokey_read(&s_pokey[(a >> 9) & 1], a & 0x0f);
	}
	return 0xff;
}
static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a < 0x8000) {
		if (a < 2) {   // bitmode_addr_w
			write_vram(a, v, 0, 0);
			b.bm_addr[a] = v;
		} else if (a == 2) {   // bitmode_w
			const uint16_t addr = (uint16_t)((b.bm_addr[1] << 7) | (b.bm_addr[0] >> 1));
			write_vram(addr, (uint8_t)((v & 0xf0) | (v >> 4)), 1, b.bm_addr[0] & 3);
			bitmode_autoinc();
		} else
			write_vram(a, v, 0, 0);
		return;
	}
	if (a < 0x9000) { b.ram[a - 0x8000] = v; return; }
	if ((a & 0xfc00) == 0x9000) { b.nv_ram[a & 0xff] = v; return; }
	if ((a & 0xfe00) == 0x9800 || (a & 0xfe00) == 0x9a00) {
		snd_sync();
		pokey_write(&s_pokey[(a >> 9) & 1], a & 0x0f, v);
		return;
	}
	switch (a & 0xff80) {
	case 0x9c00: memcpy(b.nv_ram, b.nv_e2, sizeof(b.nv_ram)); break;   // nvram_recall_w
	case 0x9c80: partial(s_line); b.hscroll = v; break;
	case 0x9d00: b.vscroll = v; break;
	case 0x9d80:   // irq_ack_w
		if (b.irq_state) {
			m6502_set_irq(&s_cpu, 0);
			b.irq_state = 0;
		}
		break;
	case 0x9e80:
		b.latch0[a & 7] = v & 1;
		if ((a & 7) == 2 || (a & 7) == 3)
			nv_store_w();
		if ((a & 7) == 7)
			set_bank();
		break;
	case 0x9f00: b.latch1[a & 7] = (v >> 3) & 1; break;   // video_control_w
	case 0x9f80:
		b.pal[a & 0x1f] = v;
		b.palr[a & 0x1f] = (uint8_t)((a >> 5) & 1);
		break;
	}
}

// ---- the frame ----
static void push_frame(void)
{
	partial(LINES - 1);
	rbx_video_wait_idle();
	memcpy(s_snap->lbuf, s_lbuf, sizeof(s_snap->lbuf));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	memcpy(s_snap->palr, b.palr, sizeof(b.palr));
	rbx_video_frame_done();
	s_next_line = 0;
}
static void cc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (!(s_sync[(line - 1) & 0xff] & 8) && (s_sync[line] & 8)) {   // clock_irq at the PROM's bit 3 rising
			if (!b.irq_state) {
				m6502_set_irq(&s_cpu, 1);
				b.irq_state = 1;
			}
			partial(line);
		}
		if (line == s_vb_start)   // (the screen to the render at the vblank)
			push_frame();
		m6502_run_until(&s_cpu, ((int64_t)b.frame * LINES + line + 1) * CLK_LINE);
	}
	if (s_vb_start >= LINES)   // (the vblank from the frame's end)
		push_frame();
	snd_sync();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void cc_reset(void)
{
	uint8_t e2[256];
	memcpy(e2, b.nv_e2, sizeof(e2));
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memcpy(b.nv_e2, e2, sizeof(e2));
	memcpy(b.nv_ram, e2, sizeof(e2));   // (the X2212's RAM recalled at power on)
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	for (int p = 0; p < 0x80; p++)
		if (p != 0)
			s_cpu.rpage[p] = b.vram + p * 256;
	for (int p = 0x80; p < 0x90; p++)
		s_cpu.rpage[p] = s_cpu.wpage[p] = b.ram + (p - 0x80) * 256;
	for (int p = 0xe0; p < 0x100; p++)
		s_cpu.rpage[p] = s_rom + p * 256;
	set_bank();
	m6502_reset(&s_cpu);
	for (int i = 0; i < 2; i++)
		pokey_reset(&s_pokey[i]);
	s_next_line = 0;
	s_mix_n = 0;
}

static void cc_exit(void)
{
	if (s_nv_path[0] && s_bp) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(b.nv_e2, 1, sizeof(b.nv_e2), f);
			fclose(f);
		}
	}
	s_nv_path[0] = 0;
	free(s_spr);
	s_spr = NULL;
	free(s_mix);
	s_mix = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_lbuf);
	s_lbuf = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int cc_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct cc_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx", &s_gfx_size);
	s_sync = rbx_region("syncprom", &s_sync_size);
	s_wp = rbx_region("wpprom", &s_wp_size);
	s_pri = rbx_region("priprom", &s_pri_size);
	if (!s_rom || s_rom_size < 0x14000 || !s_gfx || !s_sync || s_sync_size < 256 || !s_wp || !s_wp_size || !s_pri || !s_pri_size) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// the visible lines from the sync PROM (machine_start)
	for (s_vb_start = 0; s_vb_start < 256; s_vb_start++)
		if ((s_sync[(s_vb_start - 1) & 0xff] & 1) == 0 && (s_sync[s_vb_start] & 1) != 0)
			break;
	if (s_vb_start == 0)
		s_vb_start = 256;
	for (s_vb_end = 0; s_vb_end < 256; s_vb_end++)
		if ((s_sync[(s_vb_end - 1) & 0xff] & 1) != 0 && (s_sync[s_vb_end] & 1) == 0)
			break;
	if (s_vb_end >= s_vb_start) {
		rbx_fail("%s: sync PROM", g->set);
		return -1;
	}
	// ccastles_spritelayout: 8x16x3, planes { 4, half + 0, half + 4 }, x { 0-3, 8-11 }, rows of 16 bits, 32 bytes
	const uint32_t half = s_gfx_size / 2, n = half / 32;
	s_spr = (uint8_t *)malloc(n * 128 + 1);
	if (s_spr)
		for (uint32_t t = 0; t < n; t++)
			for (int y = 0; y < 16; y++)
				for (int x = 0; x < 8; x++) {
					static const int xo[8] = { 0, 1, 2, 3, 8, 9, 10, 11 };
					const uint32_t bit = t * 256 + (uint32_t)y * 16 + (uint32_t)xo[x];
#define BIT(o) ((s_gfx[(o) >> 3] >> (7 - ((o) & 7))) & 1)
					s_spr[t * 128 + (uint32_t)y * 8 + (uint32_t)x] =
					    (uint8_t)(BIT(bit + 4) << 2 | BIT(half * 8 + bit) << 1 | BIT(half * 8 + bit + 4));
#undef BIT
				}
	weights();
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	static const char *const ln[4] = { "LETA0", "LETA1", "LETA2", "LETA3" };
	for (int i = 0; i < 4; i++)
		s_leta[i] = rbx_port_find(ln[i]);
	for (int i = 0; i < 2; i++)
		pokey_init(&s_pokey[i], 1250000);
	s_pokey[1].allpot_r = allpot;
	const uint32_t rate = pokey_rate(&s_pokey[0]);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int16_t *)calloc((size_t)s_mix_cap, sizeof(int16_t));
	s_lbuf = (uint8_t *)calloc(VIS_W * LINES, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_spr || !s_mix || !s_tmp || !s_lbuf || !s_snap || rbx_audio_setup(rate) ||
	    rbx_video_setup(VIS_W, s_vb_start - s_vb_end, 33)) {
		rbx_fail("%s: out of memory", g->set);
		cc_exit();
		return -1;
	}
	memset(b.nv_e2, 0, sizeof(b.nv_e2));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(b.nv_e2, 1, sizeof(b.nv_e2), f) != sizeof(b.nv_e2))
					memset(b.nv_e2, 0, sizeof(b.nv_e2));
				fclose(f);
			}
		}
	}
	cc_reset();
	return 0;
}

static int cc_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, (uint32_t)offsetof(m6502_t, cycles) + sizeof(c.cycles));
	rc |= rbx_state_io(ctx, "ccastles", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= pokey_state(&s_pokey[0], ctx, load, "pokey1");
	rc |= pokey_state(&s_pokey[1], ctx, load, "pokey2");
	if (!rc && load) {
		memcpy(&s_cpu, &c, offsetof(m6502_t, cycles) + sizeof(c.cycles));
		set_bank();
		s_next_line = 0;
	}
	return rc ? -1 : 0;
}

static int cc_save(void *ctx) { return cc_state(ctx, 0); }
static int cc_load(void *ctx) { return cc_state(ctx, 1); }
static int cc_supported(const char *machine) { return !strcmp(machine, "ccastles"); }

const rbx_driver rbx_drv_ccastles = { "Atari Crystal Castles", cc_init, cc_exit, cc_reset, cc_frame, cc_save, cc_load,
                                      cc_supported, cc_render, NULL };
