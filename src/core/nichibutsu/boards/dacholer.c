/*  Nichibutsu Dacholer / Kick Boy / Itazura Tenshi. Ported from MAME 0.289 src/mame/nichibutsu/dacholer.cpp
    (BSD-3-Clause, copyright-holders: Pierpaolo Prazzoli, Tomasz Slanina) and the resistor weights of
    src/emu/video/resnet.cpp (BSD-3-Clause, copyright-holders: Couriersud).
    A Z80 at 4 MHz (IRQ 0 asserted at vblank, cleared by a port write): a scrolling 32x32 background of 8x8 tiles,
    64 16x16 sprites and a fixed foreground, 32 PROM colours. Sound: a Z80 at 2.496 MHz (NMI from the latch; the
    vblank IRQ and the MSM5205's sample IRQ, both enabled by ports; Itazura Tenshi only the latch) with three
    AY-3-8910s at 1.248 MHz and an MSM5205 at 384 kHz (1/96, 4-bit). The cocktail flip is not done.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../sound/msm5205.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define AY_CLOCK 1248000
#define MSM_CLOCK 384000
#define VIS_Y0 16
#define VIS_W 256
#define VIS_H 224
#define FRAME_MHZ 60000
// MAME's scheduler on one time base of 1/624 MHz: a main CPU cycle 156, a sound CPU cycle 250, an AY clock 500, the
// MSM5205's sample period (96 clocks of 384 kHz) 156000; a frame 10.4 M
#define T_MAIN 156
#define T_SND 250
#define T_AY 500
#define T_VCK 156000
#define T_FRAME 10400000

static int s_itaten;
static uint8_t *s_rom, *s_srom, *s_prom;
static uint32_t s_rom_size, s_srom_size, s_prom_size;
static rbx_gfx s_gfx[3];
static z80 s_main, s_snd;
static ay8910_t s_ay[3];
static msm5205_t s_msm;
static int s_port[5];
static int32_t s_mix[4096];

static struct dc_state {
	uint8_t ram[0x2000];      // 0x8800 - 0x97ff (itaten: 0xa000 - 0xb7ff)
	uint8_t bg[0x400], fg[0x400], spr[0x100];
	uint8_t sram[0x1800];     // 0xd000 - 0xe7ff
	uint8_t bg_bank, scroll_x, scroll_y;
	uint8_t latch, latch_pending;
	uint8_t snd_irq_en, music_irq_en, snd_ack;
	int msm_data, msm_toggle;
	int main_irq, snd_irq;
	uint8_t wr_pending, wr_value;
	uint32_t msm_acc;
	uint64_t base, frame_end, main_t, snd_t, ay_t, next_vck;
	uint8_t state_end;
} *t;

static struct { uint8_t bg[0x400], fg[0x400], spr[0x100]; uint8_t bank, sx, sy; } *s_snap;

// ---- main CPU ----
static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < (s_itaten ? 0xa000 : 0x8000))
		return a < s_rom_size ? s_rom[a] : 0;
	if (!s_itaten && a >= 0x8800 && a < 0x9800)
		return t->ram[a - 0x8800];
	if (s_itaten && a >= 0xa000 && a < 0xb800)
		return t->ram[a - 0xa000];
	if (a >= 0xc000 && a < 0xc800)
		return t->bg[a & 0x3ff];
	if (a >= 0xd000 && a < 0xd400)
		return t->fg[a & 0x3ff];
	if (a >= 0xe000 && a < 0xe100)
		return t->spr[a & 0xff];
	return 0;
}
static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (!s_itaten && a >= 0x8800 && a < 0x9800)
		t->ram[a - 0x8800] = v;
	else if (s_itaten && a >= 0xa000 && a < 0xb800)
		t->ram[a - 0xa000] = v;
	else if (a >= 0xc000 && a < 0xc800)
		t->bg[a & 0x3ff] = v;
	else if (a >= 0xd000 && a < 0xd400)
		t->fg[a & 0x3ff] = v;
	else if (a >= 0xe000 && a < 0xe100)
		t->spr[a & 0xff] = v;
}
static uint8_t main_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p < 5) {
		if (p == 3 && !s_itaten)   // (DSWA bit 4: the sound CPU's acknowledge)
			rbx_port_custom(s_port[3], 0x10, (t->snd_ack & 1) ? 0x10 : 0);
		return (uint8_t)rbx_port_read(s_port[p]);
	}
	return 0;
}
static void main_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	switch (p) {
	case 0x21: t->bg_bank = v & 3; break;
	case 0x22: t->scroll_x = v; break;
	case 0x23: t->scroll_y = v; break;
	case 0x24:   // main_irq_ack_w (the line low at once: an interrupt after this instruction is not taken)
		t->main_irq = 0;
		s_main.int_pending = 0;
		break;
	case 0x27:   // the sound latch (MAME synchronize: the main CPU's timeslice ends; applied when the sound CPU caught up)
		t->wr_pending = 1;
		t->wr_value = v;
		z80_break = 1;
		break;
	}
}

// ---- sound CPU ----
static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < (s_itaten ? 0x3000 : 0x6000))
		return a < s_srom_size ? s_srom[a] : 0;
	if (a >= (s_itaten ? 0xe000 : 0xd000) && a < 0xe800)
		return t->sram[a - 0xd000];
	return 0;
}
static void snd_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= (s_itaten ? 0xe000 : 0xd000) && a < 0xe800)
		t->sram[a - 0xd000] = v;
}
static uint8_t snd_in(z80 *z, uint8_t p)
{
	(void)z;
	if (p)
		return 0;
	t->latch_pending = 0;   // (the generic latch's read clears its data pending)
	return t->latch;
}
static void snd_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00)
		t->latch_pending = 0;   // (acknowledge_w)
	else if (p >= 0x86 && p <= 0x8f && ((p - 0x86) & 3) < 2)   // data_address_w: offset 1 the address
		ay8910_write(&s_ay[(p - 0x86) >> 2], !(p & 1), v);
	else if (!s_itaten) {
		if (p == 0x04)
			t->music_irq_en = v;
		else if (p == 0x08)
			t->snd_irq_en = v;
		else if (p == 0x0c)
			t->snd_ack = v;
		else if (p == 0x80) {
			t->msm_data = v;
			t->msm_toggle = 0;
		}
	}
}

static void adpcm_int(void)
{
	if (t->snd_irq_en == 1 || (t->snd_irq_en == 0 && t->msm_toggle == 1)) {
		msm5205_data_w(&s_msm, (uint8_t)(t->msm_data >> 4));
		t->msm_data <<= 4;
		t->msm_toggle ^= 1;
		if (!t->msm_toggle) {
			s_snd.int_data = 0x38;
			t->snd_irq = 1;
		}
	}
}

static void z80_hook(void)
{
	s_main.read_byte = main_read;
	s_main.write_byte = main_write;
	s_main.port_in = main_in;
	s_main.port_out = main_out;
	s_snd.read_byte = snd_read;
	s_snd.write_byte = snd_write;
	s_snd.port_in = snd_in;
	s_snd.port_out = snd_out;
}

// ---- video ----
static void dc_render(void)
{
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int ly = y + VIS_Y0, by = (ly + s_snap->sy) & 255;
		const uint16_t bgc = s_itaten ? 0 : 0x10;
		for (int x = 0; x < VIS_W; x++) {
			const int bx = (x + s_snap->sx) & 255;
			const uint32_t code = ((uint32_t)s_snap->bg[(by >> 3) * 32 + (bx >> 3)] + s_snap->bank * 0x100u) % s_gfx[1].count;
			d[x] = (uint16_t)(bgc + s_gfx[1].pix[code * 64 + (by & 7) * 8 + (bx & 7)]);
		}
	}
	for (int offs = 0; offs < 0x100; offs += 4) {
		const uint8_t *s = s_snap->spr + offs;
		const uint32_t code = s[1] % s_gfx[2].count;
		const int attr = s[2], flipx = attr & 0x10, flipy = attr & 0x20;
		const int sx = (s[3] - 128) + 256 * (attr & 1), sy = 255 - s[0] - VIS_Y0;
		if (!s_gfx[2].used[code])
			continue;
		const uint8_t *g = s_gfx[2].pix + code * 256;
		for (int j = 0; j < 16; j++) {
			const int yy = sy + j;
			if (yy < 0 || yy >= VIS_H)
				continue;
			uint16_t *d = rbx_video.bitmap + yy * rbx_video.pitch;
			const uint8_t *r = g + (flipy ? 15 - j : j) * 16;
			for (int k = 0; k < 16; k++) {
				const int xx = sx + k;
				const uint8_t p = r[flipx ? 15 - k : k];
				if (p && xx >= 0 && xx < VIS_W)
					d[xx] = (uint16_t)(0x10 + p);
			}
		}
	}
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const int ly = y + VIS_Y0;
		for (int x = 0; x < VIS_W; x++) {
			const uint32_t code = s_snap->fg[(ly >> 3) * 32 + (x >> 3)] % s_gfx[0].count;
			const uint8_t p = s_gfx[0].pix[code * 64 + (ly & 7) * 8 + (x & 7)];
			if (p)
				d[x] = p;
		}
	}
}

// ---- init / frame ----
static void dc_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct dc_state, state_end));
	z80_init(&s_main);
	z80_init(&s_snd);
	s_main.int_data = 0xff;
	z80_hook();
	for (int i = 0; i < 3; i++)
		ay8910_reset(&s_ay[i]);
	msm5205_reset(&s_msm);
	t->next_vck = T_VCK;
}

static void dc_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < 3; i++)
		rbx_gfx_free(&s_gfx[i]);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int dc_supported(const char *machine) { return !strcmp(machine, "dacholer") || !strcmp(machine, "itaten"); }

static int dc_init(const rbx_game *g)
{
	uint32_t s1 = 0, s2 = 0, s3 = 0;
	s_itaten = !strcmp(g->machine, "itaten");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	s_prom = rbx_region("proms", &s_prom_size);
	uint8_t *g1 = rbx_region("gfx1", &s1), *g2 = rbx_region("gfx2", &s2), *g3 = rbx_region("gfx3", &s3);
	if (!s_rom || !s_srom || !s_prom || s_prom_size < 32 || !g1 || !g2 || !g3) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	{	// gfx_8x8x4_packed_lsb, gfx_16x16x4_packed_lsb
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static uint32_t x8[8], y8[8], x16[16], y16[16];
		for (int i = 0; i < 8; i++) {
			x8[i] = (uint32_t)((i ^ 1) * 4);
			y8[i] = (uint32_t)(i * 32);
		}
		for (int i = 0; i < 16; i++) {
			x16[i] = (uint32_t)((i ^ 1) * 4);
			y16[i] = (uint32_t)(i * 64);
		}
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 32 * 8 }, l16 = { 16, 16, 4, pl, x16, y16, 128 * 8 };
		if (!t || !s_snap || rbx_gfx_decode(&s_gfx[0], &l8, g1, s1) || rbx_gfx_decode(&s_gfx[1], &l8, g2, s2) ||
		    rbx_gfx_decode(&s_gfx[2], &l16, g3, s3)) {
			rbx_fail("%s: out of memory", g->set);
			dc_exit();
			return -1;
		}
	}
	for (int i = 0; i < 3; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 38, 4, 0);   // (0.15)
	msm5205_init(&s_msm, MSM_CLOCK, MSM5205_S96_4B, adpcm_int);
	if (rbx_audio_setup(ay8910_rate(&s_ay[0])) || rbx_video_setup(VIS_W, VIS_H, 32)) {
		rbx_fail("%s: out of memory", g->set);
		dc_exit();
		return -1;
	}
	{	// compute_resistor_weights(1000, 470, 220; blue 470, 220), no pull-down: the full-on level 255
		const double rr[3] = { 1000, 470, 220 };
		double wr[3], wb[2], sum = 0;
		for (int i = 0; i < 3; i++) sum += 1.0 / rr[i];
		for (int i = 0; i < 3; i++) wr[i] = (1.0 / rr[i]) / sum * 255.0;
		const double sb = 1.0 / 470 + 1.0 / 220;
		wb[0] = (1.0 / 470) / sb * 255.0;
		wb[1] = (1.0 / 220) / sb * 255.0;
		for (int i = 0; i < 32; i++) {
			const uint8_t c = s_prom[i];
			const int r = (int)(wr[0] * (c & 1) + wr[1] * ((c >> 1) & 1) + wr[2] * ((c >> 2) & 1) + 0.5);
			const int gg = (int)(wr[0] * ((c >> 3) & 1) + wr[1] * ((c >> 4) & 1) + wr[2] * ((c >> 5) & 1) + 0.5);
			const int b = (int)(wb[0] * ((c >> 6) & 1) + wb[1] * ((c >> 7) & 1) + 0.5);
			rbx_video.palette[i] = (uint32_t)(r << 16 | gg << 8 | b);
		}
	}
	static const char *const names[5] = { "P1", "P2", "SYSTEM", "DSWA", "DSWB" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(names[i]);
	dc_reset();
	return 0;
}

static void latch_sync(void)
{
	if (!t->wr_pending)
		return;
	t->wr_pending = 0;
	t->latch = t->wr_value;
	if (!t->latch_pending)   // (its data pending drives the sound CPU's NMI)
		z80_gen_nmi(&s_snd);
	t->latch_pending = 1;
}

static void sound_to(uint64_t when)
{
	const uint32_t rate = ay8910_rate(&s_ay[0]);
	const uint32_t clocks = (uint32_t)((when - t->ay_t) / T_AY);
	t->ay_t += (uint64_t)clocks * T_AY;
	int n = 0;
	for (int i = 0; i < 3; i++)
		n = ay8910_render(&s_ay[i], clocks, s_mix, 4096);
	for (int i = 0; i < n; i++) {
		int32_t v = s_mix[i];
		if (!s_itaten) {
			t->msm_acc += MSM_CLOCK;
			const uint32_t k = t->msm_acc / rate;
			t->msm_acc -= k * rate;
			msm5205_advance(&s_msm, k);
			v += msm5205_output(&s_msm) * 3 / 10;   // (0.30; the output is MAME's 1.0)
		}
		rbx_audio_put(v);
	}
	memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
}

// run a CPU from its time to target (whole cycles, the last instruction may pass it); returns its time after
static uint64_t cpu_to(z80 *z, uint64_t at, uint64_t target, int unit, int *line, int hold)
{
	if (target <= at)
		return at;
	const unsigned long n = (unsigned long)((target - at + (uint64_t)unit - 1) / (uint64_t)unit), c0 = z->cyc;
	z80_break = 0;
	z80_run(z, c0 + n, line, hold);
	z80_break = 0;
	return at + (uint64_t)(z->cyc - c0) * (uint64_t)unit;
}

static void dc_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// as MAME's screen (vblank time 0), a frame runs from one vblank (line 240) to the next; MAME's timeslices end at
	// the MSM5205's sample timer (Itazura Tenshi: at the frame) and at a sound latch write, the main CPU first
	t->frame_end += T_FRAME;
	while (t->base < t->frame_end) {
		uint64_t target = t->frame_end;
		if (!s_itaten && t->next_vck < target)
			target = t->next_vck;
		t->main_t = cpu_to(&s_main, t->main_t, target, T_MAIN, &t->main_irq, 0);
		if (t->wr_pending && t->main_t < target)
			target = t->main_t > t->base ? t->main_t : t->base;
		t->snd_t = cpu_to(&s_snd, t->snd_t, target, T_SND, &t->snd_irq, 1);
		t->base = target;
		latch_sync();
		sound_to(t->base);
		if (!s_itaten && t->base >= t->next_vck)
			t->next_vck += T_VCK;
	}
	rbx_video_wait_idle();
	memcpy(s_snap->bg, t->bg, sizeof(t->bg));
	memcpy(s_snap->fg, t->fg, sizeof(t->fg));
	memcpy(s_snap->spr, t->spr, sizeof(t->spr));
	s_snap->bank = t->bg_bank;
	s_snap->sx = t->scroll_x;
	s_snap->sy = t->scroll_y;
	rbx_video_frame_done();
	t->main_irq = 1;   // (irq0_line_assert)
	if (!s_itaten && t->music_irq_en == 1) {   // (sound_irq: HOLD_LINE, vector 0x30)
		s_snd.int_data = 0x30;
		t->snd_irq = 1;
	}
}

static int dc_state(void *ctx, int load)
{
	rbx_video_wait_idle();
	z80 zm = s_main, zs = s_snd;
	int rc = 0;
	rc |= rbx_state_io(ctx, "main", &zm, sizeof(zm));
	rc |= rbx_state_io(ctx, "snd", &zs, sizeof(zs));
	rc |= rbx_state_io(ctx, "dacholer", t, (uint32_t)offsetof(struct dc_state, state_end));
	for (int i = 0; i < 3; i++)
		rc |= rbx_state_io(ctx, "ay", &s_ay[i], ay8910_state_size());
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	if (!rc && load) {
		s_main = zm;
		s_snd = zs;
		z80_hook();
	}
	return rc ? -1 : 0;
}
static int dc_save(void *ctx) { return dc_state(ctx, 0); }
static int dc_load(void *ctx) { return dc_state(ctx, 1); }

const rbx_driver rbx_drv_dacholer = { "Nichibutsu Dacholer", dc_init, dc_exit, dc_reset, dc_frame, dc_save, dc_load,
                                      dc_supported, dc_render, NULL };
