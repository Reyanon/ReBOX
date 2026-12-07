/*  T.I.C. The Hand / Game-A-Tron Got-Ya.
    Ported from MAME 0.289 src/mame/gametron/gotya.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari).
    One Z80 at 3.072 MHz (the vblank IRQ, HOLD). The screen: 288 x 224 of 288 x 256 at 60 Hz, a 64 x 32 tilemap of
    2-bit 8 x 8 tiles scrolled horizontally (9 bits), six 16 x 16 sprites, six status columns drawn over everything;
    32 colours from a PROM (resistor weighted), 64 pens by a lookup PROM. The sound (an Epson 7910 and HD38880
    speech) is MAME's samples set "thehand" on 4 channels: silent without it, as MAME.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/samples.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 3072000u
#define LINES 256
#define LINE_CYC 200              // 3.072 MHz / 60 / 256
#define VIS_Y0 16
#define VIS_W 288
#define VIS_H 224
#define SND_RATE 48000
#define NSAMP 20
#define NCH 4

static uint8_t *s_rom, *s_proms;
static uint32_t s_rom_size;
static rbx_gfx s_chars, s_sprites;
static int s_port[3];
static z80 s_cpu;
static const uint8_t *s_map[256];
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];

static struct gotya_state {
	uint8_t ram[0x1000], vram[0x800], cram[0x800], vram1[0x400];   // (vram1: d000-d3df text, d3e0-d3ff sprites)
	uint8_t scroll, scroll_bit8, flip, theme_playing;
	uint8_t smp_on[NCH], smp_id[NCH], smp_loop[NCH];
	uint32_t smp_pos[NCH];
	uint64_t snd_frac;
	int irq;
	unsigned long t;
	uint8_t state_end;
} *b;   // (calloc: ADR-040)

static struct {
	uint8_t vram[0x800], cram[0x800], vram1[0x400];
	uint8_t scroll, scroll_bit8, flip;
} *s_snap;

static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff; }

// ---- sound: the samples (soundlatch_w) ----
static const struct { int8_t cmd; uint8_t ch, loop; } s_cmds[NSAMP] = {
	{ 0x01, 0, 0 }, { 0x02, 1, 0 }, { 0x03, 2, 0 }, { 0x05, 2, 0 }, { 0x06, 3, 0 }, { 0x07, 3, 0 }, { 0x08, 0, 1 },
	{ 0x0a, 0, 0 }, { 0x0b, 0, 0 }, { 0x10, 3, 0 }, { 0x11, 3, 0 }, { 0x12, 0, 0 }, { 0x13, 3, 0 }, { 0x14, 3, 0 },
	{ 0x15, 3, 0 }, { 0x16, 3, 0 }, { 0x17, 3, 0 }, { 0x18, 3, 0 }, { 0x19, 3, 0 }, { 0x1a, 3, 0 },
};
static const char *const s_names[NSAMP] = { "01", "02", "03", "05", "06", "07", "08", "0a", "0b", "10", "11", "12",
                                             "13", "14", "15", "16", "17", "18", "19", "1a" };

static void soundlatch_w(uint8_t data)
{
	if (!data) {
		b->smp_on[0] = 0;
		b->theme_playing = 0;
		return;
	}
	for (int i = 0; i < NSAMP; i++)
		if ((uint8_t)s_cmds[i].cmd == data) {
			if (s_cmds[i].loop && b->theme_playing)
				return;
			const int c = s_cmds[i].ch;
			b->smp_on[c] = 1;
			b->smp_id[c] = (uint8_t)i;
			b->smp_pos[c] = 0;
			b->smp_loop[c] = s_cmds[i].loop;
			if (c == 0)
				b->theme_playing = s_cmds[i].loop;
			return;
		}
}

static int32_t snd_step(void)
{
	int32_t out = 0;
	for (int c = 0; c < NCH; c++) {
		if (!b->smp_on[c])
			continue;
		const int id = b->smp_id[c];
		if (!s_samp[id] || !s_samp_len[id]) {
			b->smp_on[c] = 0;
			continue;
		}
		if (b->smp_pos[c] >= s_samp_len[id]) {
			if (!b->smp_loop[c]) {
				b->smp_on[c] = 0;
				continue;
			}
			b->smp_pos[c] = 0;
		}
		out += s_samp[id][b->smp_pos[c]++];
	}
	return out;
}

// ---- video ----
static void put_tile(uint16_t *bm, int pitch, const uint8_t *g, int w, int h, int pen, int flipx, int flipy, int sx,
                     int sy, int opaque)
{
	for (int y = 0; y < h; y++) {
		const int dy = sy + y - VIS_Y0;
		if ((unsigned)dy >= VIS_H)
			continue;
		const uint8_t *r = g + (flipy ? h - 1 - y : y) * w;
		uint16_t *d = bm + dy * pitch;
		for (int x = 0; x < w; x++) {
			const int dx = sx + x;
			if ((unsigned)dx >= VIS_W)
				continue;
			const uint8_t p = r[flipx ? w - 1 - x : x];
			if (p || opaque)
				d[dx] = (uint16_t)(pen + p);
		}
	}
}

static void gy_render(void)
{
	// the palette (resistor weights 1k / 470 / 220, blue 470 / 220, no pull-down) through the lookup PROM
	static const double wr[3] = { 255.0 * (1 / 1000.0) / (1 / 1000.0 + 1 / 470.0 + 1 / 220.0),
	                              255.0 * (1 / 470.0) / (1 / 1000.0 + 1 / 470.0 + 1 / 220.0),
	                              255.0 * (1 / 220.0) / (1 / 1000.0 + 1 / 470.0 + 1 / 220.0) },
	                    wb[2] = { 255.0 * (1 / 470.0) / (1 / 470.0 + 1 / 220.0), 255.0 * (1 / 220.0) / (1 / 470.0 + 1 / 220.0) };
	for (int i = 0; i < 64; i++) {
		const uint8_t c = s_proms[s_proms[0x20 + i] & 7];
		const int r = (int)(wr[0] * (c & 1) + wr[1] * ((c >> 1) & 1) + wr[2] * ((c >> 2) & 1) + 0.5);
		const int g = (int)(wr[0] * ((c >> 3) & 1) + wr[1] * ((c >> 4) & 1) + wr[2] * ((c >> 5) & 1) + 0.5);
		const int bl = (int)(wb[0] * ((c >> 6) & 1) + wb[1] * ((c >> 7) & 1) + 0.5);
		rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s_snap->flip;
	// the tilemap (tilemap_scan_rows: row 31 - row, column 63 - column), scrollx -(scroll + bit 8 x 256) - 16;
	// flipped as MAME's flipped tilemap (the screen 288 wide of the map's 512)
	const int scrollx = -(s_snap->scroll + s_snap->scroll_bit8 * 256) - 16;
	const int value = flip ? VIS_W - 512 + scrollx : -scrollx;   // (effective_rowscroll, dx 0)
	for (int y = 0; y < VIS_H; y++) {
		const int sy = y + VIS_Y0;
		const int ly = flip ? 255 - sy : sy;
		const int row = 31 - (ly >> 3);
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int px = (x - value) & 511;
			const int lx = flip ? 511 - px : px;
			const int col = 63 - (lx >> 3);
			const int idx = row * 32 + (col & 31) + (col >> 5) * 0x400;
			const uint8_t p = s_chars.pix[s_snap->vram[idx] * 64 + (ly & 7) * 8 + (lx & 7)];
			d[x] = (uint16_t)((s_snap->cram[idx] & 0x0f) * 4 + p);
		}
	}
	// the sprites
	const uint8_t *sp = s_snap->vram1 + 0x3e0;
	for (int offs = 2; offs < 0x0e; offs += 2) {
		const int code = sp[offs + 1] >> 2, color = sp[offs + 0x11] & 0x0f;
		const int sx = 256 - sp[offs + 0x10] + (sp[offs + 1] & 1) * 256;
		int sy = sp[offs];
		if (flip)
			sy = 240 - sy;
		put_tile(bm, pitch, s_sprites.pix + (code % s_sprites.count) * 256, 16, 16, color * 4, flip, flip, sx, sy, 0);
	}
	// the status columns (draw_status_row)
	static const int cols[6][2] = { { 0, 1 }, { 1, 0 }, { 2, 2 }, { 33, 13 }, { 35, 14 }, { 34, 15 } };
	for (int k = 0; k < 6; k++) {
		const int sx = flip ? 35 - cols[k][0] : cols[k][0], col = cols[k][1];
		for (int row = 29; row >= 0; row--) {
			const int sy = flip ? row : 31 - row;
			const uint8_t *v = s_snap->vram1 + row * 32 + col;
			put_tile(bm, pitch, s_chars.pix + v[0] * 64, 8, 8, (v[0x10] & 0x0f) * 4, flip, flip, 8 * sx, 8 * sy, 1);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b->vram, sizeof(s_snap->vram));
	memcpy(s_snap->cram, b->cram, sizeof(s_snap->cram));
	memcpy(s_snap->vram1, b->vram1, sizeof(s_snap->vram1));
	s_snap->scroll = b->scroll;
	s_snap->scroll_bit8 = b->scroll_bit8;
	s_snap->flip = b->flip;
	rbx_video_frame_done();
}

// ---- the CPU ----
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x5000 && a < 0x6000) return b->ram[a & 0xfff];
	if (a >= 0xc000 && a < 0xc800) return b->vram[a & 0x7ff];
	if (a >= 0xc800 && a < 0xd000) return b->cram[a & 0x7ff];
	if (a >= 0xd000 && a < 0xd400) return b->vram1[a & 0x3ff];
	switch (a) {
	case 0x6000: return port(0);
	case 0x6001: return port(1);
	case 0x6002: return port(2);
	default: return 0;
	}
}

static void mem_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x5000 && a < 0x6000) b->ram[a & 0xfff] = v;
	else if (a >= 0xc000 && a < 0xc800) b->vram[a & 0x7ff] = v;
	else if (a >= 0xc800 && a < 0xd000) b->cram[a & 0x7ff] = v;
	else if (a >= 0xd000 && a < 0xd400) b->vram1[a & 0x3ff] = v;
	else if (a == 0x6004) {   // video_control_w
		b->scroll_bit8 = v & 1;
		b->flip = (v >> 1) & 1;
	} else if (a == 0x6005)
		soundlatch_w(v);
	else if (a == 0x6006)
		b->scroll = v;
}

static uint8_t io_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void io_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static void cpu_setup(void)
{
	s_cpu.read_byte = mem_r;
	s_cpu.write_byte = mem_w;
	s_cpu.port_in = io_in;
	s_cpu.port_out = io_out;
	s_cpu.userdata = NULL;
	s_cpu.op_rom = NULL;
	s_cpu.read_map = s_map;
}

static void gy_frame(void)
{
	rbx_audio.frame_mhz = 60000;
	for (int l = 0; l < LINES; l++) {
		const unsigned long end = b->t + LINE_CYC;
		z80_run(&s_cpu, end, &b->irq, 1);
		b->t = end;
		const int n = rbx_line_cycles(&b->snd_frac, SND_RATE, 60000, LINES);
		for (int i = 0; i < n; i++)
			rbx_audio_put(snd_step());
	}
	vblank_capture();
	b->irq = 1;   // (irq0_line_hold)
	s_cpu.cyc -= b->t;
	b->t = 0;
}

static void gy_reset(void)
{
	rbx_video_wait_idle();
	memset(b, 0, offsetof(struct gotya_state, state_end));
	z80_init(&s_cpu);
	cpu_setup();
	s_cpu.int_data = 0xff;
}

static int gy_supported(const char *machine) { return !strcmp(machine, "gotya"); }

static void gy_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chars);
	rbx_gfx_free(&s_sprites);
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
		s_samp_len[i] = 0;
	}
	free(s_snap);
	free(b);
	s_snap = NULL;
	b = NULL;
}

static int gy_init(const rbx_game *g)
{
	uint32_t nc = 0, ns = 0, np = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *gc = rbx_region("chars", &nc), *gs = rbx_region("sprites", &ns);
	s_proms = rbx_region("proms", &np);
	if (!s_rom || !gc || nc < 0x1000 || !gs || ns < 0x1000 || !s_proms || np < 0x120) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const uint32_t pl[2] = { 0, 4 }, cx[8] = { 0, 1, 2, 3, 64, 65, 66, 67 },
	                      cy[8] = { 56, 48, 40, 32, 24, 16, 8, 0 },
	                      sx[16] = { 0, 1, 2, 3, 192, 193, 194, 195, 128, 129, 130, 131, 64, 65, 66, 67 },
	                      sy[16] = { 312, 304, 296, 288, 280, 272, 264, 256, 56, 48, 40, 32, 24, 16, 8, 0 };
	static const rbx_gfx_layout charlayout = { 8, 8, 2, pl, cx, cy, 128 }, spritelayout = { 16, 16, 2, pl, sx, sy, 512 };
	b = calloc(1, sizeof(*b));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!b || !s_snap || rbx_gfx_decode(&s_chars, &charlayout, gc, 0x1000) ||
	    rbx_gfx_decode(&s_sprites, &spritelayout, gs, 0x1000) || rbx_audio_setup(SND_RATE) ||
	    rbx_video_setup(VIS_W, VIS_H, 64)) {
		rbx_fail("%s: out of memory", g->set);
		gy_exit();
		return -1;
	}
	rbx_zip *z = rbx_samples_open("thehand");
	if (z) {
		for (int i = 0; i < NSAMP; i++)
			s_samp[i] = rbx_sample_load(z, s_names[i], SND_RATE, &s_samp_len[i]);
		rbx_zip_close(z);
	}
	memset(s_map, 0, sizeof(s_map));
	for (uint32_t p = 0; p < 0x40; p++)
		if (p * 256 + 256 <= s_rom_size)
			s_map[p] = s_rom + p * 256;
	static const char *const names[3] = { "P1", "P2", "DSW" };
	for (int i = 0; i < 3; i++)
		s_port[i] = rbx_port_find(names[i]);
	gy_reset();
	return 0;
}

static int gy_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "gotya", b, (uint32_t)offsetof(struct gotya_state, state_end));
	z80 c = s_cpu;
	rc |= rbx_state_io(ctx, "cpu", &c, sizeof(c));
	if (!rc && load) {
		s_cpu = c;
		cpu_setup();
	}
	return rc ? -1 : 0;
}

static int gy_save(void *ctx) { return gy_state(ctx, 0); }
static int gy_load(void *ctx) { return gy_state(ctx, 1); }

const rbx_driver rbx_drv_gotya = { "Game-A-Tron Got-Ya", gy_init, gy_exit, gy_reset, gy_frame, gy_save, gy_load,
                                   gy_supported, gy_render, NULL };
