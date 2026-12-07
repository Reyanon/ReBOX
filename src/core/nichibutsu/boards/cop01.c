/*  Nichibutsu Cop 01 hardware (Cop 01, Mighty Guy). Ported from MAME 0.289 src/mame/nichibutsu/cop01.cpp
    (BSD-3-Clause, copyright-holders: Carlos A. Lozano), with the NB1412M2 of nb1412m2.cpp (machine/nb1412m2.c).
    A Z80 at 6 MHz (IRQ 0 asserted at vblank, cleared by OUT 45h); a 512x256 background of 8x8 tiles in two halves
    (tiles of group 1 put their pens 12-15 over the sprites), 64 16x16 sprites through a lookup PROM (indirect colour
    0x8f transparent), a 32x32 text layer. Sound: a Z80 at 2.5 MHz (IRQ while the sound latch is pending); Cop 01 three
    AY-3-8910 at 1.25 MHz, Mighty Guy a YM3526 at 4 MHz and the NB1412M2's timer and DAC playback. Screen: 60 Hz,
    256 x 256, 256x224 visible; the flipped screen is the whole 256 x 256 turned.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../machine/nb1412m2.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define FRAME_MHZ 60000
#define LINES 256
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define VBLANK_LINE 240
#define CPU_CLOCK 6000000
#define Z80_CLOCK 2500000
#define AY_CLOCK 1250000
#define PROT_CLOCK 4000000
#define NPENS (16 + 8 * 16 + 16 * 16)

// ---- configuration ----
static int s_mg;   // Mighty Guy
static uint8_t *s_rom, *s_zrom, *s_prom, *s_protrom;
static uint32_t s_rom_size, s_zrom_size, s_protrom_size;
static rbx_gfx s_gch, s_gtile, s_gspr;
static uint32_t s_pal[NPENS];
static uint8_t s_sprtrans[16 * 16];
static int s_port[6];
static z80 s_cpu, s_snd;
static const uint8_t *s_map[256], *s_zmap[256];
static ay8910_t s_ay[3];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint32_t s_rate;

// ---- state ----
static struct {
	uint8_t ram[0x1000];
	uint8_t bg[0x1000];
	uint8_t spr[0x100];
	uint8_t fg[0x400];
	uint8_t zram[0x800];
	uint8_t vreg[4];
	uint8_t latch, pending, ls74_clr, ls74_q;
	int irq, zirq;
	nb1412m2_t prot;
	uint64_t cpu_frac, z_frac, ay_frac, prot_frac;
	unsigned long cpu_end, z_end;
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

static struct {
	uint8_t bg[0x1000], spr[0x100], fg[0x400], vreg[4];
	uint8_t front[VIS_H][VIS_W];   // (render scratch: the background pixels drawn over the sprites)
} *s_snap;

// ---- main CPU ----
static uint8_t cpu_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0xc000) return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xd000) return t->ram[a - 0xc000];
	if (a < 0xe000) return t->bg[a - 0xd000];
	return 0;
}
static void cpu_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xd000) t->ram[a - 0xc000] = v;
	else if (a < 0xe000) t->bg[a - 0xd000] = v;
	else if (a < 0xe100) t->spr[a - 0xe000] = v;
	else if (a >= 0xf000 && a < 0xf400) t->fg[a - 0xf000] = v;
}
static uint8_t cpu_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port <= 4) {
		if (s_mg && (port == 3 || port == 4)) {   // area_r: the "Starting Area" fake DIP switch
			const uint32_t fake = rbx_port_read(s_port[5]);
			if (port == 3)
				rbx_port_custom(s_port[3], 0x80, (fake & 4) ? 0x80 : 0);
			else
				rbx_port_custom(s_port[4], 0xc0, ((fake & 1) ? 0x40 : 0) | ((fake & 2) ? 0x80 : 0));
		}
		return (uint8_t)rbx_port_read(s_port[port]);
	}
	return 0;
}
static void cpu_out(z80 *z, uint8_t port, uint8_t v)
{
	if (port >= 0x40 && port <= 0x43)
		t->vreg[port - 0x40] = v;
	else if (port == 0x44) {
		t->latch = v;
		t->pending = 1;
	} else if (port == 0x45) {   // irq_ack_w (the line drops at once: the ISR's EI; OUT (45h); RET takes no second one)
		t->irq = 0;
		z->int_pending = 0;
	}
}

// ---- sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a == 0x8000) {   // (acknowledge_r)
		t->pending = 0;
		return 0xff;
	}
	if (a >= 0xc000 && a < 0xc800) return t->zram[a - 0xc000];
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a == 0x8000)
		t->pending = 0;
	else if (a >= 0xc000 && a < 0xc800)
		t->zram[a - 0xc000] = v;
}
static uint8_t snd_in(z80 *z, uint8_t port)
{
	(void)z;
	if (port == 6)
		return (uint8_t)((t->latch << 1) | (s_mg ? 0 : t->ls74_q));
	if (s_mg && port == 3)
		return nb1412m2_data_r(&t->prot, s_protrom, s_protrom_size);
	return 0;
}
static void snd_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	if (!s_mg) {
		if (port < 6)
			ay8910_write(&s_ay[port >> 1], port & 1, v);
		return;
	}
	if (port <= 1) rbx_ym_write(0, port, v);
	else if (port == 2) nb1412m2_command_w(&t->prot, v);
	else if (port == 3) nb1412m2_data_w(&t->prot, v);
}
static void portb_w(void *u, uint8_t data)   // ay8910_portb_0_w: the LS74's CLR
{
	(void)u;
	t->ls74_clr = data & 1;
	t->ls74_q &= t->ls74_clr;
}

static void sound_line(void)
{
	const int cs = rbx_line_cycles(&t->z_frac, Z80_CLOCK, FRAME_MHZ, LINES);
	t->z_end += (unsigned long)cs;
	while ((long)(s_snd.cyc - t->z_end) < 0) {
		t->zirq = t->pending;
		z80_run(&s_snd, t->z_end, &t->zirq, 0);
	}
	if (!s_mg) {
		const uint32_t clocks = (uint32_t)rbx_line_cycles(&t->ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		int n = 0;
		for (int i = 0; i < 3; i++) {
			const int k = ay8910_render(&s_ay[i], clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
			if (k > n)
				n = k;
		}
		s_mix_n += n;
		return;
	}
	const uint32_t pc = (uint32_t)rbx_line_cycles(&t->prot_frac, PROT_CLOCK, FRAME_MHZ, LINES);
	nb1412m2_advance(&t->prot, pc);
	nb1412m2_dac_advance(&t->prot, s_protrom, s_protrom_size, pc);
	static int32_t tmp[64];
	memset(tmp, 0, sizeof(tmp));   // (rbx_ym_advance adds to it)
	int n = rbx_ym_advance(0, pc, tmp, 64);
	if (s_mix_n + n > s_mix_cap)
		n = s_mix_cap - s_mix_n;
	const int32_t dac = ((int32_t)t->prot.dac_out - 0x80) * 128;   // (8-bit R2R at 0.5, centred)
	for (int i = 0; i < n; i++)
		s_mix[s_mix_n + i] = tmp[i] + dac;
	s_mix_n += n;
}

// ---- video ----
static void make_palette(void)
{
	uint32_t rgb[256];
	for (int i = 0; i < 256; i++) {
		const uint32_t r = (s_prom[i] & 15) * 17, g = (s_prom[i + 0x100] & 15) * 17, b = (s_prom[i + 0x200] & 15) * 17;
		rgb[i] = r << 16 | g << 8 | b;
	}
	const uint8_t *lut = s_prom + 0x300;
	for (int i = 0; i < 0x10; i++)
		s_pal[i] = rgb[i];
	for (int i = 0; i < 0x80; i++)
		s_pal[0x10 + i] = rgb[0xc0 | (i & 0x30) | (lut[((i & 0x40) >> 2) | (i & 0x0f)] & 0x0f)];
	for (int i = 0; i < 0x100; i++) {
		const int e = 0x80 | (lut[i + 0x100] & 0x0f);
		s_pal[0x90 + i] = rgb[e];
		s_sprtrans[i] = e == 0x8f;
	}
}

static void draw_bg(void)
{
	const uint8_t *vreg = s_snap->vreg;
	const uint32_t sx = vreg[1] + 256u * (vreg[2] & 1), sy = vreg[3];
	for (int vy = 0; vy < VIS_H; vy++) {
		const uint32_t ty = ((uint32_t)(vy + VIS_Y0) + sy) & 255, py = ty & 7;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		uint8_t *fr = s_snap->front[vy];
		for (int vx = 0; vx < VIS_W; vx++) {
			const uint32_t tx = ((uint32_t)vx + sx) & 511;
			const uint32_t idx = (ty >> 3) * 64 + (tx >> 3);
			const uint8_t attr = s_snap->bg[idx + 0x800];
			const uint32_t tile = s_snap->bg[idx] + ((attr & 0x03u) << 8);
			const uint8_t p = s_gtile.pix[rbx_wrap(tile, s_gtile.count) * 64 + py * 8 + (tx & 7)];
			const int grp = (attr & 0x10) ? 0 : (attr & 0x80) >> 7;
			d[vx] = (uint16_t)(0x10 + 16 * ((attr & 0x1c) >> 2) + p);
			fr[vx] = (uint8_t)(grp && p >= 12);
		}
	}
}

static void draw_sprites(void)
{
	const uint8_t *spr = s_snap->spr;
	for (int offs = 0; offs < 0x100; offs += 4) {
		int code = spr[offs + 1];
		const int attr = spr[offs + 2];
		const int color = attr >> 4;
		const int flipx = attr & 0x04, flipy = attr & 0x08;
		const int sx = (spr[offs + 3] - 0x80) + 256 * (attr & 0x01);
		const int sy = 240 - spr[offs] - VIS_Y0;
		if (code & 0x80)
			code += (s_snap->vreg[0] & 0x30) << 3;
		const uint8_t *g = s_gspr.pix + rbx_wrap((uint32_t)code, s_gspr.count) * 256;
		const uint8_t *tr = s_sprtrans + color * 16;
		const uint16_t base = (uint16_t)(0x90 + color * 16);
		for (int y = 0; y < 16; y++) {
			const int dy = sy + y;
			if (dy < 0 || dy >= VIS_H)
				continue;
			const uint8_t *row = g + (flipy ? 15 - y : y) * 16;
			uint16_t *d = rbx_video.bitmap + dy * rbx_video.pitch;
			for (int x = 0; x < 16; x++) {
				const int dx = sx + x;
				if (dx < 0 || dx >= VIS_W)
					continue;
				const uint8_t c = row[flipx ? 15 - x : x];
				if (!tr[c])
					d[dx] = (uint16_t)(base + c);
			}
		}
	}
}

static void cp_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	draw_bg();
	draw_sprites();
	const uint8_t *vreg = s_snap->vreg;
	const uint32_t sx = vreg[1] + 256u * (vreg[2] & 1), sy = vreg[3];
	for (int vy = 0; vy < VIS_H; vy++) {   // the background's front half (group 1, pens 12-15)
		const uint8_t *fr = s_snap->front[vy];
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		const uint32_t ty = ((uint32_t)(vy + VIS_Y0) + sy) & 255, py = ty & 7;
		for (int vx = 0; vx < VIS_W; vx++) {
			if (!fr[vx])
				continue;
			const uint32_t tx = ((uint32_t)vx + sx) & 511;
			const uint32_t idx = (ty >> 3) * 64 + (tx >> 3);
			const uint8_t attr = s_snap->bg[idx + 0x800];
			const uint32_t tile = s_snap->bg[idx] + ((attr & 0x03u) << 8);
			d[vx] = (uint16_t)(0x10 + 16 * ((attr & 0x1c) >> 2) +
			                   s_gtile.pix[rbx_wrap(tile, s_gtile.count) * 64 + py * 8 + (tx & 7)]);
		}
	}
	for (int vy = 0; vy < VIS_H; vy++) {   // the text layer (pen 15 transparent)
		const int ty = vy + VIS_Y0;
		uint16_t *d = rbx_video.bitmap + vy * rbx_video.pitch;
		for (int col = 0; col < 32; col++) {
			const uint8_t *src = s_gch.pix + rbx_wrap(s_snap->fg[(ty >> 3) * 32 + col], s_gch.count) * 64 + (ty & 7) * 8;
			for (int i = 0; i < 8; i++)
				if (src[i] != 15)
					d[col * 8 + i] = src[i];
		}
	}
	if (vreg[0] & 4) {   // flip_screen: the whole 256 x 256 screen turned (the visible rows are centred)
		for (int y = 0; y < VIS_H / 2; y++) {
			uint16_t *a = rbx_video.bitmap + y * rbx_video.pitch, *b = rbx_video.bitmap + (VIS_H - 1 - y) * rbx_video.pitch;
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t v = a[x];
				a[x] = b[VIS_W - 1 - x];
				b[VIS_W - 1 - x] = v;
			}
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->bg, t->bg, sizeof(t->bg));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	memcpy(s_snap->fg, t->fg, sizeof(t->fg));
	memcpy(s_snap->vreg, t->vreg, sizeof(t->vreg));
	rbx_video_frame_done();
}

// ---- init / frame ----
static void z_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map,
                    uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t))
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = in;
	z->port_out = out;
	z->read_map = map;
	z->int_data = 0xff;
}

static void cp_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	nb1412m2_reset(&t->prot);
	z_setup(&s_cpu, cpu_read, cpu_write, s_map, cpu_in, cpu_out);
	z_setup(&s_snd, snd_read, snd_write, s_zmap, snd_in, snd_out);
	if (s_mg)
		rbx_ym_reset(0);
	else
		for (int i = 0; i < 3; i++)
			ay8910_reset(&s_ay[i]);
	s_mix_n = 0;
}

static void cp_exit(void)
{
	rbx_video_wait_idle();
	if (s_mg)
		rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	rbx_gfx_free(&s_gch);
	rbx_gfx_free(&s_gtile);
	rbx_gfx_free(&s_gspr);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int decode_gfx(void)
{
	uint32_t cs, ts, ss;
	const uint8_t *cr = rbx_region("chars", &cs), *tr = rbx_region("tiles", &ts), *sr = rbx_region("sprites", &ss);
	if (!cr || !tr || !sr)
		return -1;
	static const uint32_t pl[4] = { 0, 1, 2, 3 };
	static uint32_t x8[8], y8[8], xs[16], ys[16];
	for (int i = 0; i < 8; i++) {   // gfx_8x8x4_packed_lsb
		x8[i] = (uint32_t)((i ^ 1) * 4);
		y8[i] = (uint32_t)i * 32;
	}
	const uint32_t half = ss / 2 * 8;
	for (int i = 0; i < 16; i++) {   // spritelayout: { H+4, H+0, 4, 0, H+12, H+8, 12, 8, ... }, H = RGN_FRAC(1, 2)
		xs[i] = (uint32_t)((i >> 2) * 8 + ((i & 1) ? 0 : 4)) + ((i & 2) ? 0 : half);
		ys[i] = (uint32_t)i * 32;
	}
	const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 8 * 32 }, ls = { 16, 16, 4, pl, xs, ys, 64 * 8 };
	if (rbx_gfx_decode(&s_gch, &l8, cr, cs) || rbx_gfx_decode(&s_gtile, &l8, tr, ts) ||
	    rbx_gfx_decode(&s_gspr, &ls, sr, ss / 2))
		return -2;
	return 0;
}

static int cp_init(const rbx_game *g)
{
	s_mg = !strcmp(g->machine, "mightguy");
	free(t);
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!t || !s_snap) {
		rbx_fail("%s: out of memory", g->set);
		cp_exit();
		return -1;
	}
	uint32_t ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_prom = rbx_region("proms", &ps);
	s_protrom = s_mg ? rbx_region("prot_chip", &s_protrom_size) : NULL;
	if (!s_rom || !s_zrom || !s_prom || ps < 0x500 || (s_mg && !s_protrom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		cp_exit();
		return -1;
	}
	const int rc = decode_gfx();
	if (rc) {
		rbx_fail(rc == -1 ? "%s: ROM regions missing" : "%s: out of memory (graphics)", g->set);
		cp_exit();
		return -1;
	}
	make_palette();
	if (s_mg) {
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM3526;
		yc.clock = PROT_CLOCK;
		yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 256;
		if (rbx_ym_init(0, &yc)) {
			rbx_fail("%s: out of memory", g->set);
			cp_exit();
			return -1;
		}
		s_rate = rbx_ym_rate(0);
	} else {
		for (int i = 0; i < 3; i++)
			ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 64, 5, 0);   // (0.25 each; 31250 Hz)
		s_ay[0].port_b_write = portb_w;
		s_rate = ay8910_rate(&s_ay[0]);
	}
	s_mix_cap = (int)(s_rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(s_rate) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		cp_exit();
		return -1;
	}
	memset(s_map, 0, sizeof(s_map));
	memset(s_zmap, 0, sizeof(s_zmap));
	for (uint32_t p = 0; p < 0xc0 && p * 256 + 256 <= s_rom_size; p++)
		s_map[p] = s_rom + p * 256;
	for (uint32_t p = 0; p < 0x80 && p * 256 + 256 <= s_zrom_size; p++)
		s_zmap[p] = s_zrom + p * 256;
	static const char *const names[6] = { "P1", "P2", "SYSTEM", "DSW1", "DSW2", "FAKE" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	cp_reset();
	return 0;
}

static void cp_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		if (line == VBLANK_LINE) {
			vblank_capture();
			t->irq = 1;   // irq0_line_assert
		}
		if (line == 64 || line == 192)   // sound_timer (Cop 01)
			t->ls74_q = t->ls74_clr;
		t->cpu_end += (unsigned long)rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		while ((long)(s_cpu.cyc - t->cpu_end) < 0)
			z80_run(&s_cpu, t->cpu_end, &t->irq, 0);
		sound_line();
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static int z_state(void *ctx, const char *tag, z80 *z, int load, uint8_t (*rd)(void *, uint16_t),
                   void (*wr)(void *, uint16_t, uint8_t), const uint8_t **map, uint8_t (*in)(z80 *, uint8_t),
                   void (*out)(z80 *, uint8_t, uint8_t))
{
	z80 c = *z;
	const int rc = rbx_state_io(ctx, tag, &c, sizeof(c));
	if (!rc && load) {
		c.read_byte = rd;
		c.write_byte = wr;
		c.port_in = in;
		c.port_out = out;
		c.userdata = NULL;
		c.read_map = map;
		c.op_rom = NULL;
		*z = c;
	}
	return rc;
}

static int cp_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "cop01", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= z_state(ctx, "cp_cpu", &s_cpu, load, cpu_read, cpu_write, s_map, cpu_in, cpu_out);
	rc |= z_state(ctx, "cp_snd", &s_snd, load, snd_read, snd_write, s_zmap, snd_in, snd_out);
	if (s_mg)
		rc |= rbx_ym_state(0, ctx, load);
	else {
		rc |= rbx_state_io(ctx, "cp_ay0", &s_ay[0], (uint32_t)AY8910_STATE_END);
		rc |= rbx_state_io(ctx, "cp_ay1", &s_ay[1], (uint32_t)AY8910_STATE_END);
		rc |= rbx_state_io(ctx, "cp_ay2", &s_ay[2], (uint32_t)AY8910_STATE_END);
	}
	return rc ? -1 : 0;
}

static int cp_save(void *ctx) { return cp_state(ctx, 0); }
static int cp_load(void *ctx) { return cp_state(ctx, 1); }
static int cp_supported(const char *machine) { return !strcmp(machine, "cop01") || !strcmp(machine, "mightguy"); }

const rbx_driver rbx_drv_cop01 = { "Nichibutsu Cop 01", cp_init, cp_exit, cp_reset, cp_frame, cp_save, cp_load,
                                   cp_supported, cp_render, NULL };
