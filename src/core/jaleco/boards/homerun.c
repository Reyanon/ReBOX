/*  Moero!! Pro Yakyuu Homerun Kyousou / Dynamic Shoot Kyousou / Ganbare Jajamaru (Jaleco). Ported from MAME 0.289
    src/mame/jaleco/homerun.cpp (BSD-3-Clause, copyright-holders: Tomasz Slanina).
    Z80 at 5 MHz (IRQ at the vblank; Ganjaja 240 Hz too), 8255 PPI for the scroll, YM2203 at 2.5 MHz (port A the DIP
    switches, port B the ROM / graphics banks), uPD7756 speech. Screen raw 5 MHz 328x253, visible 256x240. NES-like
    video: a 64x64 8x8 tilemap and 16x16 sprites, 2 bits per pixel; the graphics bank changes in the middle of the
    screen (MAME's partial updates: the lines are drawn up to the line of the change) after a sprite-0 hit poll.
    Homerun's samples (MAME's "samples" files) are not played: their busy line reads idle, as MAME without the files.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/upd7759.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define LINES 253
#define LINE_CYCLES 328
#define FRAME_MHZ 60255            // (5 MHz / 328 / 253)
#define VIS_W 256
#define VIS_H 240
#define IRQ240_CYCLES (5000000.0 / 240.0)

enum { M_HOMERUN, M_DYNASHOT, M_GANJAJA };

static int s_m;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static uint8_t s_d7756_blank[0x8000];
static rbx_gfx s_gtile, s_gspr;
static int s_port_in0, s_port_in1, s_port_in2, s_port_dsw;
static z80 s_main;
static const uint8_t *s_mmap[256];
static i8255_t s_ppi;
static upd7759_t s_upd;
static int32_t *s_mix, *s_updbuf;
static int s_mix_n, s_mix_cap;
static uint16_t *s_fb;            // (the frame being drawn by the partial updates, emulation side)
static uint16_t *s_shown;         // (the captured frame)
static uint32_t s_shown_pal[64];

static struct hr_state {
	uint8_t vram[0x2000], spr[0x100], pal[0x40], ram[0x2000];
	uint8_t control, sample, gfx_ctrl, pad_;
	uint16_t scrollx, scrolly;
	int vpos, last_line;          // (the current line, the first line not drawn yet)
	int main_irq;
	double irq240_next;           // (Ganjaja's periodic IRQ, in main CPU cycles from the frame's start)
	unsigned long ym_busy_until;  // (the YM2203's busy flag: to this main CPU cycle)
	uint8_t state_end;
} *t;   // (calloc in init: ADR-040)

// ---- video (the partial updates, on the emulation side) ----
static void draw_lines(int y0, int y1)   // lines y0..y1 (inclusive), with the state as it is now
{
	if (y0 < 0) y0 = 0;
	if (y1 > VIS_H - 1) y1 = VIS_H - 1;
	if (y0 > y1) return;
	const int bank = (t->gfx_ctrl & 1) << 11;
	for (int y = y0; y <= y1; y++) {
		const int ly = (y + t->scrolly) & 511;
		uint16_t *d = s_fb + y * VIS_W;
		const int row = (ly >> 3) * 64;
		for (int x = 0; x < VIS_W; x++) {
			const int lx = (x + t->scrollx) & 511;
			const int idx = row + (lx >> 3);
			const uint8_t attr = t->vram[idx | 0x1000];
			const uint32_t code = (uint32_t)(t->vram[idx] | ((attr & 0x38) << 5) | bank);
			const uint8_t p = s_gtile.pix[(code % s_gtile.count) * 64 + (ly & 7) * 8 + (lx & 7)];
			d[x] = (uint16_t)((attr & 7) * 4 + p);
		}
	}
	for (int offs = 0x100 - 4; offs >= 0; offs -= 4) {   // (draw_sprites)
		const uint8_t *s = t->spr + offs;
		if (s[0] == 0) continue;
		const int sy = s[0] - 16 + 1, sx0 = s[3];
		if (sy < 0) continue;
		const uint32_t code = (uint32_t)(s[1] | ((s[2] & 0x08) << 5) | ((t->gfx_ctrl & 3) << 9));
		const int color = (s[2] & 7) | 8;
		const int fx = (s[2] & 0x40) != 0, fy = (s[2] & 0x80) != 0;
		const uint8_t *src = s_gspr.pix + (code % s_gspr.count) * 256;
		for (int j = 0; j < 16; j++) {
			const int yy = sy + j;
			if (yy < y0 || yy > y1) continue;
			uint16_t *d = s_fb + yy * VIS_W;
			const uint8_t *r = src + (fy ? 15 - j : j) * 16;
			for (int k = 0; k < 2; k++) {
				const int sx = k ? sx0 - 256 : sx0;
				for (int i = 0; i < 16; i++) {
					const int xx = sx + i;
					if (xx < 0 || xx >= VIS_W) continue;
					const uint8_t p = r[fx ? 15 - i : i];
					if (p) d[xx] = (uint16_t)(color * 4 + p);
				}
			}
		}
	}
}

static void update_partial(int line)   // (screen_device::update_partial: up to and including the line)
{
	if (line > VIS_H - 1) line = VIS_H - 1;
	if (line < t->last_line) return;
	draw_lines(t->last_line, line);
	t->last_line = line + 1;
}

// ---- main ----
static void map_bank(void)
{
	const uint32_t base = (uint32_t)((t->gfx_ctrl >> 5) & 7) * 0x4000;
	for (int p = 0; p < 0x40; p++) {
		const uint32_t o = base + (uint32_t)p * 256;
		s_mmap[0x40 + p] = o + 256 <= s_rom_size ? s_rom + o : s_d7756_blank;
	}
}

static void banking_w(uint8_t v)
{
	if (t->gfx_ctrl != v) {
		if ((t->gfx_ctrl ^ v) & 3)
			update_partial(t->vpos);
		const int bank = (t->gfx_ctrl ^ v) >> 5 & 7;
		t->gfx_ctrl = v;
		if (bank)
			map_bank();
	}
}
static void ym_port_b_w(uint8_t v) { banking_w(v); }
// (ymfm_set_busy_end / ymfm_is_busy against the main CPU's time: the game waits for the flag to rise and fall)
static void ym_busy_end(uint32_t clocks) { t->ym_busy_until = s_main.cyc + clocks * 2; }
static int ym_is_busy(void) { return (long)(s_main.cyc - t->ym_busy_until) < 0; }
static uint8_t ym_port_a_r(void) { return (uint8_t)rbx_port_read(s_port_dsw); }

static void ppi_pa(void *u, uint8_t v)   // (scrollhi_w)
{
	(void)u;
	t->scrolly = (uint16_t)((t->scrolly & 0xff) | (v << 8 & 0x100));
	t->scrollx = (uint16_t)((t->scrollx & 0xff) | (v << 7 & 0x100));
}
static void ppi_pb(void *u, uint8_t v) { (void)u; t->scrolly = (uint16_t)((t->scrolly & 0xff00) | v); }
static void ppi_pc(void *u, uint8_t v) { (void)u; t->scrollx = (uint16_t)((t->scrollx & 0xff00) | v); }

static void control_w(uint8_t v)
{
	upd7759_reset_w(&s_upd, !((v >> 5) & 1));
	upd7759_start_w(&s_upd, (v >> 4) & 1);
	t->control = v;
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_mmap[a >> 8][a & 0xff];
	if (a < 0xa000) return t->vram[a - 0x8000];
	if (a < 0xa100) return t->spr[a - 0xa000];
	if (a >= 0xb000 && a < 0xb040) return t->pal[a - 0xb000];
	if (a >= 0xc000 && a < 0xe000) return t->ram[a - 0xc000];
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0xa000) t->vram[a - 0x8000] = v;
	else if (a < 0xa100) t->spr[a - 0xa000] = v;
	else if (a >= 0xb000 && a < 0xb040) t->pal[a - 0xb000] = v;
	else if (a >= 0xc000 && a < 0xe000) t->ram[a - 0xc000] = v;
}

static uint8_t main_in(z80 *z, uint8_t port)
{
	(void)z;
	switch (port) {
	case 0x30: case 0x31: case 0x32: case 0x33: return i8255_read(&s_ppi, port & 3);
	case 0x40: {
		uint8_t v = (uint8_t)(rbx_port_read(s_port_in0) & 0x3f);
		if (t->vpos > t->spr[0] - 16 + 1) v |= 0x40;   // (sprite0_r)
		if (s_m == M_HOMERUN) v |= 0x80;                   // (the samples' busy: never playing)
		else if (s_m == M_GANJAJA && upd7759_busy_r(&s_upd)) v |= 0x80;
		return v;
	}
	case 0x50: return (uint8_t)rbx_port_read(s_port_in2);
	case 0x60: {
		uint8_t v = (uint8_t)rbx_port_read(s_port_in1);
		if (s_m == M_GANJAJA) v &= (uint8_t)~0x30;   // (ganjaja_hopper_status_r: 0)
		return v;
	}
	case 0x70: case 0x71: return rbx_ym_read(0, port & 1);
	}
	return 0;
}
static void main_out(z80 *z, uint8_t port, uint8_t v)
{
	(void)z;
	switch (port) {
	case 0x10: t->sample = v; upd7759_port_w(&s_upd, v); break;
	case 0x20: control_w(v); break;
	case 0x30: case 0x31: case 0x32: case 0x33: i8255_write(&s_ppi, port & 3, v); break;
	case 0x70: case 0x71: rbx_ym_write(0, port & 1, v); break;
	}
}

// ---- frame ----
static void vblank_capture(void)
{
	update_partial(VIS_H - 1);
	rbx_video_wait_idle();
	memcpy(s_shown, s_fb, VIS_W * VIS_H * sizeof(uint16_t));
	for (int i = 0; i < 64; i++) {   // (homerun_RGB332)
		const uint8_t raw = t->pal[i];
		const int r = 0x21 * (raw & 1) + 0x47 * (raw >> 1 & 1) + 0x97 * (raw >> 2 & 1);
		const int g = 0x21 * (raw >> 3 & 1) + 0x47 * (raw >> 4 & 1) + 0x97 * (raw >> 5 & 1);
		const int b = 0x47 * (raw >> 6 & 1) + 0x97 * (raw >> 7 & 1);
		s_shown_pal[i] = (uint32_t)(r << 16 | g << 8 | b);
	}
	rbx_video_frame_done();
}

static void hr_render(void)
{
	memcpy(rbx_video.palette, s_shown_pal, sizeof(s_shown_pal));
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_shown + y * VIS_W, VIS_W * sizeof(uint16_t));
}

static void hr_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (MAME's time 0 is the start of a vblank (line 240): a frame runs lines 240-252 and 0-239; the IRQ and the
	// screen update come at the next vblank)
	const unsigned long c0 = s_main.cyc;
	for (int i = 0; i < LINES; i++) {
		t->vpos = (i + 240) % LINES;
		if (t->vpos == 0)
			t->last_line = 0;   // (reset_partial_updates)
		const unsigned long end = s_main.cyc + LINE_CYCLES;
		if (s_m == M_GANJAJA) {
			while ((double)(end - c0) > t->irq240_next) {
				const unsigned long at = c0 + (unsigned long)t->irq240_next;
				if (at > s_main.cyc) z80_run(&s_main, at, &t->main_irq, 1);
				s_main.int_data = 0xff;
				t->main_irq = 1;
				t->irq240_next += IRQ240_CYCLES;
			}
		}
		z80_run(&s_main, end, &t->main_irq, 1);
		const int n = rbx_ym_advance(0, LINE_CYCLES / 2, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		if (n > 0) {   // (the uPD7756 at the YM's rate, 0.75)
			upd7759_render(&s_upd, s_updbuf, n);
			for (int k = 0; k < n; k++)
				s_mix[s_mix_n + k] += s_updbuf[k] * 192 / 256;
		}
		s_mix_n += n;
	}
	if (s_m == M_GANJAJA)
		t->irq240_next -= (double)(s_main.cyc - c0);
	t->vpos = VIS_H;
	vblank_capture();
	s_main.int_data = 0xff;   // (irq0_line_hold at the vblank: Ganjaja's periodic one besides)
	t->main_irq = 1;
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void main_setup(void)
{
	z80_init(&s_main);
	s_main.read_byte = main_read;
	s_main.write_byte = main_write;
	s_main.port_in = main_in;
	s_main.port_out = main_out;
	s_main.read_map = s_mmap;
}

static void hr_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct hr_state, state_end));
	t->irq240_next = IRQ240_CYCLES;
	map_bank();
	main_setup();
	t->ym_busy_until = s_main.cyc;
	i8255_reset(&s_ppi);
	rbx_ym_reset(0);
	upd7759_reset(&s_upd);
	control_w(0);           // (machine_reset)
	t->sample = 0;
	upd7759_port_w(&s_upd, 0);
	memset(s_fb, 0, VIS_W * VIS_H * sizeof(uint16_t));
	s_mix_n = 0;
}

static void hr_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	free(s_mix);
	s_mix = NULL;
	free(s_updbuf);
	s_updbuf = NULL;
	rbx_gfx_free(&s_gtile);
	rbx_gfx_free(&s_gspr);
	free(s_fb);
	s_fb = NULL;
	free(s_shown);
	s_shown = NULL;
	free(t);
	t = NULL;
}

static int hr_supported(const char *machine)
{
	return !strcmp(machine, "homerun") || !strcmp(machine, "dynashot") || !strcmp(machine, "ganjaja");
}

static int hr_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "ganjaja") ? M_GANJAJA : !strcmp(g->machine, "dynashot") ? M_DYNASHOT : M_HOMERUN;
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	uint32_t s1, s2, s3 = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *tiles = rbx_region("tiles", &s1), *spr = rbx_region("sprites", &s2);
	const uint8_t *d7756 = rbx_region("d7756", &s3);
	if (!s_rom || s_rom_size < 0x8000 || !tiles || !spr) {
		rbx_fail("%s: ROM regions missing", g->set);
		hr_exit();
		return -1;
	}
	if (!d7756 || s3 == 0) {
		d7756 = s_d7756_blank;
		s3 = sizeof(s_d7756_blank);
	}
	{	// gfxlayout (8x8x2, planes 8 bytes apart), spritelayout (16x16x2 of four of them)
		static const uint32_t pl[2] = { 64, 0 };
		static const uint32_t x8[8] = { 0, 1, 2, 3, 4, 5, 6, 7 }, y8[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
		uint32_t x16[16], y16[16];
		for (int i = 0; i < 8; i++) {
			x16[i] = (uint32_t)i;
			x16[i + 8] = (uint32_t)(128 + i);
			y16[i] = (uint32_t)i * 8;
			y16[i + 8] = (uint32_t)(256 + i * 8);
		}
		const rbx_gfx_layout l8 = { 8, 8, 2, pl, x8, y8, 128 }, l16 = { 16, 16, 2, pl, x16, y16, 512 };
		if (rbx_gfx_decode(&s_gtile, &l8, tiles, s1) || rbx_gfx_decode(&s_gspr, &l16, spr, s2)) {
			rbx_fail("%s: out of memory (graphics)", g->set);
			hr_exit();
			return -1;
		}
	}
	s_fb = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	s_shown = (uint16_t *)calloc(VIS_W * VIS_H, sizeof(uint16_t));
	memset(&s_ppi, 0, sizeof(s_ppi));
	s_ppi.out_pa = ppi_pa;
	s_ppi.out_pb = ppi_pb;
	s_ppi.out_pc = ppi_pc;
	s_ppi.tri_pa = s_ppi.tri_pb = s_ppi.tri_pc = 0xff;
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = 2500000;
	yc.gain[0] = yc.gain[1] = yc.gain[2] = yc.gain[3] = 128;   // (ALL_OUTPUTS 0.50)
	yc.port_a_read = ym_port_a_r;
	yc.port_b_write = ym_port_b_w;
	yc.busy_end = ym_busy_end;
	yc.is_busy = ym_is_busy;
	if (!s_fb || !s_shown || rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		hr_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_updbuf = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || !s_updbuf || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(VIS_W, VIS_H, 64)) {
		rbx_fail("%s: out of memory", g->set);
		hr_exit();
		return -1;
	}
	upd7759_init(&s_upd, d7756, s3, 640000, rbx_ym_rate(0));
	s_upd.offset_shift = 0;   // (uPD7756)
	memset(s_mmap, 0, sizeof(s_mmap));
	for (int p = 0; p < 0x40; p++)
		s_mmap[p] = s_rom + p * 256;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_in2 = rbx_port_find("IN2");
	s_port_dsw = rbx_port_find("DSW");
	hr_reset();
	return 0;
}

static int hr_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "homerun", t, (uint32_t)offsetof(struct hr_state, state_end));
	z80 c = s_main;
	rc |= rbx_state_io(ctx, "hr_main", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "hr_ppi", (uint8_t *)&s_ppi + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	rc |= rbx_ym_state(0, ctx, load);
	rc |= upd7759_state(&s_upd, ctx, load, "hr_upd");
	rc |= rbx_state_io(ctx, "hr_fb", s_fb, VIS_W * VIS_H * sizeof(uint16_t));
	if (!rc && load) {
		s_main = c;
		s_main.read_byte = main_read;
		s_main.write_byte = main_write;
		s_main.port_in = main_in;
		s_main.port_out = main_out;
		s_main.userdata = NULL;
		s_main.read_map = s_mmap;
		map_bank();
	}
	return rc ? -1 : 0;
}

static int hr_save(void *ctx) { return hr_state(ctx, 0); }
static int hr_load(void *ctx) { return hr_state(ctx, 1); }

const rbx_driver rbx_drv_homerun = { "Jaleco Moero!! Pro Yakyuu Homerun", hr_init, hr_exit, hr_reset, hr_frame, hr_save,
                                     hr_load, hr_supported, hr_render, NULL };
