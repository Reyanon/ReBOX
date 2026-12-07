/*  The Game Room Lethal Justice hardware (Lethal Justice, Egg Venture, Ripper Ribbit, Chicken Farm, Crazzy Clownz),
    ported to C from MAME src/mame/ice/lethalj.cpp (BSD-3-Clause, copyright-holders: Aaron Giles) and
    src/devices/machine/ticket.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    TMS34010 (src/core/cpu/tms34010), the memory map, the blitter (two pages, its interrupt after its time at 32 MHz
    a pixel), the light guns latched on a read (the palette flashed white for the frame), the control outputs and the
    ticket dispenser, three OKI MSM6295, as MAME. Frantic Fred (MAME: not working) is left out.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../cheat_cpu.h"
#include "../../rbx.h"
#include "../../cpu/tms34010/tms34010.h"
#include "../../sound/okim6295.h"

#include <stdlib.h>
#include <string.h>

#define DEST_W 512
#define DEST_H 512
#define SRC_W 1024

enum { CTL_NONE, CTL_RIPRIBIT, CTL_CFARM, CTL_CCLOWNZ };

// the machine configuration
static uint32_t s_clock, s_dot;
static int s_ctl;
static int s_port_in0, s_port_in1, s_port_paddle, s_port_gun[2][2];
static uint32_t s_ticket_period;   // in TMS34010 cycles

// memory (heap, ADR-040)
static uint16_t *s_ram;        // 0x40000 words
static uint16_t *s_screen;     // DEST_W * DEST_H
static uint16_t *s_fb;         // the visible lines (512 x 256)
static const uint16_t *s_gfx;
static int s_gfx_rows;
static uint16_t *s_rom;
static uint32_t s_rom_size;

static okim6295_t s_oki[3];

// state (saved)
static struct {
	uint16_t blitter_data[8];
	uint16_t gunx, guny;
	uint8_t vispage, blank_palette, blit_pending, tk_power, tk_status, pad[3];
	uint64_t blit_at;     // TMS34010 cycle of the blitter's interrupt
	uint64_t tk_at;       // the ticket's next toggle (cycle)
	uint64_t ticks, cyc_frac, cyc_target;
	uint64_t snd_frac;
} S;

static uint64_t now_cyc(void) { return tms34010_total_cycles(); }

// ---- ticket dispenser (200 ms) ----
static void ticket_update(uint64_t t)
{
	while (S.tk_power && S.tk_at <= t) {
		S.tk_status ^= 1;
		S.tk_at += s_ticket_period;
	}
}
static void ticket_motor(int state)
{
	uint64_t t = now_cyc();
	ticket_update(t);
	if (state && !S.tk_power) {
		S.tk_at = t + s_ticket_period;
		S.tk_power = 1;
		S.tk_status = 0;
	} else if (!state && S.tk_power)
		S.tk_power = 0;
}

static uint16_t port_rd(int which)
{
	int p = which ? s_port_in1 : s_port_in0;
	if (p < 0)
		return 0xffff;
	// (IPT_CUSTOM: the ticket line, cclownz's paddle)
	if (s_ctl == CTL_RIPRIBIT && which == 0) {
		ticket_update(now_cyc());
		rbx_port_custom(p, 0x20, S.tk_status ? 0x20 : 0);
	} else if (s_ctl == CTL_CFARM && which == 1) {
		ticket_update(now_cyc());
		rbx_port_custom(p, 0x01, S.tk_status ? 0x01 : 0);
	} else if (s_ctl == CTL_CCLOWNZ && which == 1) {
		ticket_update(now_cyc());
		uint32_t pv = s_port_paddle >= 0 ? rbx_port_read(s_port_paddle) & 0xff : 0;
		rbx_port_custom(p, 0x0f1f, ((pv << 4) & 0xf00) | (pv & 0x00f) | (S.tk_status ? 0x10 : 0));
	}
	return (uint16_t)rbx_port_read(p);
}

// ---- sound: the three OKIs at their rate, brought up to the TMS34010's time ----
static void sound_run(uint64_t cyc)
{
	// samples = cycles * rate / (clock / 8)
	uint64_t target = cyc * s_oki[0].rate / (s_clock / 8);
	while (S.snd_frac < target) {
		S.snd_frac++;
		rbx_audio_put(oki_sample(&s_oki[0]) + oki_sample(&s_oki[1]) + oki_sample(&s_oki[2]));
	}
}
static void sound_sync(void) { sound_run(now_cyc()); }

// ---- the blitter ----
static void do_blit(void)
{
	int dsty = (int16_t)S.blitter_data[1];
	int const srcx = (uint16_t)S.blitter_data[2];
	int srcy = (uint16_t)(S.blitter_data[3] + 1);
	int const width = (uint16_t)S.blitter_data[5];
	int const dstx = (int16_t)S.blitter_data[6];
	int const height = (uint16_t)S.blitter_data[7];
	for (int y = 0; y <= height; y++, srcy++, dsty++) {
		if (dsty >= 0 && dsty < DEST_H / 2) {
			uint16_t const *source = s_gfx + ((uint32_t)(srcy % s_gfx_rows) << 10);
			uint16_t *dest = &s_screen[(dsty + ((S.vispage ^ 1) << 8)) << 9];
			int sx = srcx, dx = dstx;
			for (int x = 0; x <= width; x++, sx++, dx++) {
				dx &= 0x1ff;
				int pix = source[sx & 0x3ff];
				if (pix)
					dest[dx] = (uint16_t)pix;
			}
		}
	}
}

static void blitter_w(int offset, uint16_t data)
{
	S.blitter_data[offset] = data;
	if (offset == 7) {
		if (S.blitter_data[6] == 2 && S.blitter_data[7] == 2)
			S.vispage ^= 1;
		else
			do_blit();
		// gen_ext1_int after (w + 1) (h + 1) periods of 32 MHz
		uint64_t n = (uint64_t)(S.blitter_data[5] + 1u) * (uint64_t)(S.blitter_data[7] + 1u);
		S.blit_at = now_cyc() + (n * (s_clock / 8) + 31999999u) / 32000000u;
		S.blit_pending = 1;
		tms34010_abort();
	} else if (offset == 0)
		tms34010_set_irq(0, 0);
}

static uint16_t gun_r(int offset)
{
	uint16_t result = 0;
	switch (offset) {
	case 4:
	case 5: {   // latch the crosshair position
		const int p = offset - 4;
		tms34010_screen_t *scr = &tms34010_screen;
		const int w = scr->max_x - scr->min_x + 1, h = scr->max_y - scr->min_y + 1;
		int gx = s_port_gun[p][0] >= 0 ? (int)(rbx_port_read(s_port_gun[p][0]) & 0xff) : 0;
		int gy = s_port_gun[p][1] >= 0 ? (int)(rbx_port_read(s_port_gun[p][1]) & 0xff) : 0;
		S.gunx = (uint16_t)((gx * w) / 255);
		S.guny = (uint16_t)((gy * h) / 255);
		S.blank_palette = 1;
		break;
	}
	case 6: result = S.gunx / 2; break;
	case 7: result = (uint16_t)(S.guny + 4); break;
	}
	return result;
}

static void control_w(uint16_t data)
{
	switch (s_ctl) {
	case CTL_RIPRIBIT: ticket_motor((data >> 1) & 1); break;
	case CTL_CFARM: ticket_motor(data & 1); break;
	case CTL_CCLOWNZ: ticket_motor(data & 1); break;
	}
}

// ---- the bus ----
static uint16_t bus_read(uint32_t a)
{
	if (a >= 0x04000000 && a < 0x04000020) { sound_sync(); return oki_read(&s_oki[(a >> 4) & 1]) | 0xff00; }
	if (a >= 0x04100000 && a < 0x04100010) { sound_sync(); return oki_read(&s_oki[2]) | 0xff00; }
	if (a >= 0x04300000 && a < 0x04300080) return gun_r((int)((a - 0x04300000) >> 4));
	if (a >= 0x04500010 && a < 0x04500020) return port_rd(0);
	if (a >= 0x04600000 && a < 0x04600010) return port_rd(1);
	return 0;
}
static void bus_write(uint32_t a, uint16_t v)
{
	if (a >= 0x04000000 && a < 0x04000020) { sound_sync(); oki_write(&s_oki[(a >> 4) & 1], (uint8_t)v); return; }
	if (a >= 0x04100000 && a < 0x04100010) { sound_sync(); oki_write(&s_oki[2], (uint8_t)v); return; }
	if (a >= 0x04100010 && a < 0x04100020 && s_ctl != CTL_NONE) { control_w(v); return; }
	if (a >= 0x04700000 && a < 0x04700080) { blitter_w((int)((a - 0x04700000) >> 4), v); return; }
	tms34010_unmapped();
}
static int lj_pure_read(uint32_t a)
{
	// (the OKIs' status follows the sound's time, the gun latch writes state, the ticket line the time)
	if (a >= 0x04000000 && a < 0x04100010)
		return 0;
	if (a >= 0x04300000 && a < 0x04300080)
		return 0;
	if (s_ctl != CTL_NONE && a >= 0x04500010 && a < 0x04600010)
		return 0;
	return 1;
}

static void scanline_update(int scanline, const tms34010_display_params *params, uint16_t *dest)
{
	uint16_t const *const src = &s_screen[((uint32_t)S.vispage << 17 | ((params->rowaddr << 9) & 0x3fe00)) & 0x3ffff];
	int coladdr = params->coladdr << 1;
	int hs = params->hsblnk > 1024 ? 1024 : params->hsblnk;
	if (S.blank_palette) {   // fill with white
		for (int x = params->heblnk; x < hs; x++)
			dest[x] = 0x7fff;
		if (scanline == tms34010_screen.max_y)
			S.blank_palette = 0;
	} else {
		for (int x = params->heblnk; x < hs; x++)
			dest[x] = src[coladdr++ & 0x1ff] & 0x7fff;
	}
}

// ---- machine ----
static void lj_exit(void);
static void lj_reset(void);

static int lj_supported(const char *m)
{
	return !strcmp(m, "lethalj") || !strncmp(m, "gameroom", 8);
}

static int lj_init(const rbx_game *g)
{
	rbx_cheat_prefer("tms34010");
	const char *m = g->machine;
	const char *init = strchr(m, ':');
	init = init ? init + 1 : "";
	memset(&S, 0, sizeof(S));
	const int lethal = !strcmp(m, "lethalj");
	s_clock = 40000000;
	s_dot = lethal ? 11059200 : 11289600;
	s_ctl = !strcmp(init, "ripribit") ? CTL_RIPRIBIT : !strcmp(init, "cfarm") ? CTL_CFARM :
	        !strcmp(init, "cclownz") ? CTL_CCLOWNZ : CTL_NONE;
	s_ticket_period = (s_clock / 8) / 5;   // 200 ms

	s_ram = (uint16_t *)calloc(0x40000, 2);
	s_screen = (uint16_t *)calloc(DEST_W * DEST_H, 2);
	s_fb = (uint16_t *)calloc(512 * 256, 2);
	if (!s_ram || !s_screen || !s_fb) {
		rbx_fail("%s: out of memory", g->set);
		lj_exit();
		return -1;
	}
	uint32_t gsz, o1, o2, o3;
	s_rom = (uint16_t *)rbx_region("maincpu", &s_rom_size);
	s_gfx = (const uint16_t *)rbx_region("gfx", &gsz);
	const uint8_t *k1 = rbx_region("oki1", &o1), *k2 = rbx_region("oki2", &o2), *k3 = rbx_region("oki3", &o3);
	if (!s_rom || s_rom_size < 0x100000 || !s_gfx || gsz < SRC_W * 2 || !k1 || !k2 || !k3) {
		lj_exit();
		return -1;
	}
	s_gfx_rows = (int)(gsz / 2 / SRC_W);
	oki_init(&s_oki[0], 2000000, 1, k1, o1, 84);   // (0.33 each)
	oki_init(&s_oki[1], 2000000, 1, k2, o2, 84);
	oki_init(&s_oki[2], 2000000, 1, k3, o3, 84);

	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_paddle = rbx_port_find("PADDLE");
	s_port_gun[0][0] = rbx_port_find("LIGHT0_X");
	s_port_gun[0][1] = rbx_port_find("LIGHT0_Y");
	s_port_gun[1][0] = rbx_port_find("LIGHT1_X");
	s_port_gun[1][1] = rbx_port_find("LIGHT1_Y");

	tms34010_config tc;
	memset(&tc, 0, sizeof(tc));
	tc.clock = s_clock;
	tc.pixclock = s_dot;
	tc.pixperclock = 1;
	if (lethal) { tc.htotal = 689; tc.vtotal = 259; }
	else { tc.htotal = 701; tc.vtotal = 263; }
	tc.hbend = 0; tc.hbstart = 512; tc.vbend = 0; tc.vbstart = 236;
	tc.read = bus_read;
	tc.write = bus_write;
	tc.pure_read = lj_pure_read;
	tc.scanline = scanline_update;
	tc.black_pen = 0;
	tc.bitmap = s_fb;
	tc.pitch = 512;
	tms34010_init(&tc);
	tms34010_map(0x00000000, 0x003fffff, s_ram, s_ram);
	tms34010_map(0xff800000, 0xffffffff, s_rom, NULL);
	tms34010_code_rom(0xff800000, 0xffffffff);

	if (rbx_audio_setup(s_oki[0].rate) || rbx_video_setup(512, 256, 0x8000)) {
		lj_exit();
		return -1;
	}
	for (int i = 0; i < 0x8000; i++) {   // RGB_555
		uint32_t r = (i >> 10) & 0x1f, gg = (i >> 5) & 0x1f, b = i & 0x1f;
		rbx_video.palette[i] = ((r << 3) | (r >> 2)) << 16 | ((gg << 3) | (gg >> 2)) << 8 | ((b << 3) | (b >> 2));
	}
	lj_reset();
	return 0;
}

static void lj_exit(void)
{
	free(s_ram); s_ram = NULL;
	free(s_screen); s_screen = NULL;
	free(s_fb); s_fb = NULL;
	tms34010_release();
}

static void lj_reset(void)
{
	memset(&S, 0, sizeof(S));
	tms34010_reset();
	for (int i = 0; i < 3; i++)
		oki_reset(&s_oki[i]);
	memset(s_fb, 0, 512 * 256 * 2);
}

// run the TMS34010 to its cycle target, with the blitter's interrupt on its cycle
static void run_main(uint64_t target)
{
	for (;;) {
		uint64_t now = tms34010_total_cycles();
		if (S.blit_pending && S.blit_at <= now) {
			S.blit_pending = 0;
			tms34010_set_irq(0, 1);
			continue;
		}
		if (now >= target)
			break;
		uint64_t lim = target;
		if (S.blit_pending && S.blit_at < lim)
			lim = S.blit_at;
		tms34010_execute((int)(lim - now));
	}
}

static void lj_frame(void)
{
	tms34010_screen_t *scr = &tms34010_screen;
	const uint64_t cpu = s_clock / 8;
	do {
		int len = tms34010_line_start();
		S.ticks += (uint64_t)len;
		S.cyc_frac += (uint64_t)len * cpu;
		uint64_t n = S.cyc_frac / s_dot;
		S.cyc_frac -= n * s_dot;
		S.cyc_target += n;
		run_main(S.cyc_target);
		sound_run(S.cyc_target);
	} while (!tms34010_line_end());
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)s_dot * 1000u / ((uint64_t)scr->width * (uint64_t)scr->height));

	rbx_video_wait_idle();
	int w = scr->max_x - scr->min_x + 1, h = scr->max_y - scr->min_y + 1;
	if (w > 512) w = 512;
	if (h > 256) h = 256;
	if (w < 1) w = 1;
	if (h < 1) h = 1;
	rbx_video.width = w;
	rbx_video.height = h;
	for (int y = 0; y < h; y++)
		memcpy(rbx_video.bitmap + (size_t)y * rbx_video.pitch, s_fb + (size_t)y * 512, (size_t)w * 2);
	rbx_video.palette_used = 0x8000;
	rbx_video_frame_done();
}

static int lj_state(void *ctx, int load)
{
	if (rbx_state_io(ctx, "ljS", &S, sizeof(S)) || rbx_state_io(ctx, "ljram", s_ram, 0x40000 * 2) ||
		rbx_state_io(ctx, "ljscr", s_screen, DEST_W * DEST_H * 2) || tms34010_state(ctx, load))
		return -1;
	for (int i = 0; i < 3; i++) {
		static const char *const t[3] = { "ljoki0", "ljoki1", "ljoki2" };
		if (rbx_state_io(ctx, t[i], s_oki[i].v, sizeof(s_oki[i].v) + sizeof(int)))
			return -1;
	}
	return 0;
}
static int lj_save(void *ctx) { return lj_state(ctx, 0); }
static int lj_load(void *ctx) { return lj_state(ctx, 1); }

const rbx_driver rbx_drv_lethalj = { "The Game Room Lethal Justice", lj_init, lj_exit, lj_reset, lj_frame, lj_save,
                                     lj_load, lj_supported, NULL, NULL };
