/*  Konami Hexion. Ported from MAME src/mame/konami/hexion.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria) and
    src/devices/machine/k053252.cpp (LGPL-2.1+, copyright-holders: Angelo Salese). A Z80 at 6 MHz with a banked ROM;
    two 64x32 tilemaps of 8x8 4bpp tiles in 8 KB of banked RAM each (the 052591's fills as MAME does them), the tile
    ROM readable by the CPU; the K053252 CCU (its interrupt acks and line counter; its screen timing changes the frame
    rate as MAME's res_change does: 768 x 288 clocks at 12 MHz, 54.25 Hz); the palette from three 4-bit PROMs; the
    sound: an OKIM6295 and a K051649 (the bootleg: a second OKIM6295 instead).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/k051649.h"
#include "../../sound/okim6295.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define Z80_CLOCK 6000000u      // (24 MHz / 4)
#define CCU_CLOCK 12000000u     // (24 MHz / 2)
#define SCC_CLOCK 3000000u      // (24 MHz / 8)
#define OKI_CLOCK 1056000u
#define SND_RATE 48000
#define LINES 288               // (set_size(64*8, 36*8), 60 Hz until the CCU sets its timing)
#define VIS_W 512
#define VIS_H 256
#define NPENS 256

static uint8_t *s_rom, *s_tiles_rom, *s_prom;
static uint32_t s_rom_size, s_tiles_size;
static uint8_t *s_gfx;   // (the tiles: a byte a pixel, 0x4000 of 8x8)
static z80 s_z;
static const uint8_t *s_zmap[256];
static k051649_t s_scc;
static okim6295_t s_oki, s_oki2;
static int s_boot;   // (hexionb: the second OKIM6295, no K051649)
static int s_port_dsw[3], s_port_p[2], s_port_sys;

static struct {
	uint8_t vram[2][0x2000];
	uint8_t pmcram[0x800];
	uint8_t ram[0x2000];   // a000-bfff
	uint8_t bankctrl, rambank, pmcbank, gfxrom_select, rombank, coincntr;
	uint8_t k53252[16];
	int32_t ccu_vc, ccu_int_time, ccu_int_time_count;
	uint8_t ccu_set;   // (HC, VBP, the sync widths written: res_change's m_hc, m_vbp, m_hsw / m_vsw not 0)
	int32_t irq;
	uint8_t nmi;
	int32_t vpos;
	int32_t oki_hold, oki2_hold;
	uint32_t oki_frac, oki2_frac;
	uint64_t cyc_frac, z_end, snd_frac;
	uint32_t frame;
	uint8_t state_end;
} h;

// ---- the drawing's snapshot ----
static struct { uint8_t vram[2][0x2000]; uint8_t flip; } s_vs;

static void decode_tiles(void)   // (charlayout: RGN_FRAC(1, 2), the x offsets alternating between the halves)
{
	const uint32_t half = s_tiles_size / 2, n = half / 16;
	for (uint32_t c = 0; c < n; c++)
		for (int y = 0; y < 8; y++) {
			const uint8_t *a = s_tiles_rom + half + c * 16 + (uint32_t)y * 2, *b = s_tiles_rom + c * 16 + (uint32_t)y * 2;
			uint8_t *d = s_gfx + c * 64 + (uint32_t)y * 8;
			d[0] = a[0] >> 4; d[1] = a[0] & 15; d[2] = b[0] >> 4; d[3] = b[0] & 15;
			d[4] = a[1] >> 4; d[5] = a[1] & 15; d[6] = b[1] >> 4; d[7] = b[1] & 15;
		}
}

static void capture(void)
{
	memcpy(s_vs.vram, h.vram, sizeof(s_vs.vram));
	s_vs.flip = (h.coincntr & 0x20) != 0;
}

// a tilemap (64x32, TILEMAP_SCAN_ROWS) with its scroll into the frame; opaque or pen 0 see-through
static void draw_map(const uint8_t *v, int scrollx, int scrolly, int opaque, int y0, int y1)
{
	const int pitch = rbx_video.pitch;
	for (int y = y0; y < y1; y++) {
		const int my = (y + scrolly) & 255;
		uint16_t *d = rbx_video.bitmap + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int mx = (x + scrollx) & 511;
			const int ti = ((my >> 3) * 64 + (mx >> 3)) * 4;
			const uint32_t code = (uint32_t)(v[ti] | (v[ti + 1] & 0x3f) << 8);
			const int p = s_gfx[(code & 0x3fff) * 64 + (uint32_t)((my & 7) * 8 + (mx & 7))];
			if (p || opaque)
				d[x] = (uint16_t)((v[ti + 2] & 0x0f) * 16 + p);
		}
	}
}

#define BANDS 8
static int s_band_next, s_band_left, s_band_active, s_band_helpers;
static void run_band(int band)
{
	const int y0 = VIS_H * band / BANDS, y1 = VIS_H * (band + 1) / BANDS;
	draw_map(s_vs.vram[1], -4, 4, 1, y0, y1);
	draw_map(s_vs.vram[0], 0, 0, 0, y0, y1);
}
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
static int hx_render_help(int helper)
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

static void hx_render(void)   // (screen_update: tilemap 1 (scroll -4, 4) then tilemap 0 over it)
{
	for (int i = 0; i < NPENS; i++) {   // (RGB_444_PROMS)
		const int r = s_prom[i] & 15, g = s_prom[0x100 + i] & 15, b = s_prom[0x200 + i] & 15;
		rbx_video.palette[i] = (uint32_t)((r * 0x11) << 16 | (g * 0x11) << 8 | (b * 0x11));
	}
	bands_run();
	if (s_vs.flip) {   // (flip_screen_set: the frame turned round)
		const int pitch = rbx_video.pitch;
		for (int y = 0; y < VIS_H / 2; y++) {
			uint16_t *a = rbx_video.bitmap + y * pitch, *b = rbx_video.bitmap + (VIS_H - 1 - y) * pitch;
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t t = a[x];
				a[x] = b[VIS_W - 1 - x];
				b[VIS_W - 1 - x] = t;
			}
		}
	}
}

// ---- the board ----
static void bank_set(void)
{
	const uint32_t base = (uint32_t)(h.rombank & 0x0f) * 0x2000;
	for (int p = 0; p < 0x20; p++)
		s_zmap[0x80 + p] = base + (uint32_t)p * 256 + 256 <= s_rom_size ? s_rom + base + p * 256 : NULL;
}

static void bankswitch_w(uint8_t v)
{
	h.rombank = v & 0x0f;
	bank_set();
	if (v & 0x40) {   // (the 052591's program: its fills)
		const uint8_t command = h.pmcram[0];
		if (command <= 1)
			memset(h.vram[command], h.pmcram[1], 0x2000);
		else {
			const int bank = h.pmcram[4] & 1;
			const unsigned offset = (unsigned)(h.pmcram[2] | h.pmcram[3] << 8);
			for (int i = 0; i < 16; i++)
				h.vram[bank][(offset + (unsigned)i) & 0x1fff] = 0;
		}
	}
	h.pmcbank = (v >> 7) & 1;
}

static uint8_t bankedram_r(unsigned o)
{
	if (h.gfxrom_select && o < 0x1000)
		return s_tiles_rom[(((unsigned)(h.gfxrom_select & 0x7f) << 12) + o) % s_tiles_size];
	if (h.bankctrl == 0)
		return h.vram[h.rambank][o];
	if (h.bankctrl == 2 && o < 0x800)
		return h.pmcram[o];
	return 0;
}

static void bankedram_w(unsigned o, uint8_t v)
{
	if (h.bankctrl == 3 && o == 0 && (v & 0xfe) == 0)
		h.rambank = v & 1;
	else if (h.bankctrl == 0) {
		if (h.pmcbank)
			h.vram[h.rambank][o] = v;
	} else if (h.bankctrl == 2 && o < 0x800) {
		if (h.pmcbank)
			h.pmcram[o] = v;
	}
}

// the K053252: its registers, the VCT read-back, the interrupt acks and the timing (res_change)
static uint8_t k53252_r(int o)
{
	const int v = h.vpos - h.ccu_vc;
	if (o == 0x0e)
		return (uint8_t)((v >> 8) & 1);
	if (o == 0x0f)
		return (uint8_t)v;
	return h.k53252[o];
}

static void k53252_w(int o, uint8_t v)
{
	h.k53252[o] = v;
	if (o == 0x08 || o == 0x09)
		h.ccu_vc = ((h.k53252[8] << 8 | h.k53252[9]) & 0x1ff) + 1;
	else if (o <= 0x01)
		h.ccu_set |= 1;
	else if (o == 0x0b)
		h.ccu_set |= 2;
	else if (o == 0x0c)
		h.ccu_set |= 4;
	else if (o == 0x0d)
		h.ccu_int_time = v;
	else if (o == 0x0e)
		h.irq = 0;
	else if (o == 0x0f)
		h.nmi = 0;
}

// the screen's timing as the K053252 sets it (res_change: once HC, VC, VBP and the sync widths are written and HFP,
// HBP, VFP are not 0), else the machine's 60 Hz of 288 lines: a line's time as num / den seconds, the lines a frame
static void ccu_timing(uint32_t *num, uint32_t *den, int *lines)
{
	const uint8_t *r = h.k53252;
	const int hfp = (r[2] << 8 | r[3]) & 0x1ff, hbp = (r[4] << 8 | r[5]) & 0x1ff, vfp = r[10];
	if (h.ccu_set == 7 && h.ccu_vc > 0 && hfp && hbp && vfp) {
		*num = (uint32_t)(((r[0] << 8 | r[1]) & 0x3ff) + 1);
		*den = CCU_CLOCK;
		*lines = h.ccu_vc;
	} else {
		*num = 1;
		*den = 60u * LINES;
		*lines = LINES;
	}
}

static uint8_t port(int p) { return (uint8_t)rbx_port_read(p); }

static uint8_t hx_rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0xa000) {
		const uint32_t o = (uint32_t)(h.rombank & 0x0f) * 0x2000 + (a - 0x8000);
		return o < s_rom_size ? s_rom[o] : 0;
	}
	if (a < 0xc000)
		return h.ram[a - 0xa000];
	if (a < 0xdfff)
		return bankedram_r(a - 0xc000u);
	if (a >= 0xe800 && a < 0xe900)
		return s_boot ? 0 : k051649_scc_r(&s_scc, a & 0xff, 0);
	if (a >= 0xf000 && a < 0xf010)
		return k53252_r(a & 15);
	switch (a) {
	case 0xf400: return port(s_port_dsw[0]);
	case 0xf401: return port(s_port_dsw[1]);
	case 0xf402: return port(s_port_p[0]);
	case 0xf403: return port(s_port_p[1]);
	case 0xf440: return port(s_port_dsw[2]);
	case 0xf441: return port(s_port_sys);
	}
	return 0;
}

static void hx_wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xa000)
		return;
	if (a < 0xc000)
		h.ram[a - 0xa000] = v;
	else if (a < 0xdfff)
		bankedram_w(a - 0xc000u, v);
	else if (a == 0xdfff)
		h.bankctrl = v;
	else if (a >= 0xe800 && a < 0xe900) {
		if (!s_boot)
			k051649_scc_w(&s_scc, a & 0xff, v);
	} else if (a >= 0xf000 && a < 0xf010)
		k53252_w(a & 15, v);
	else if (a == 0xf200)
		oki_write(&s_oki, v);
	else if (a == 0xf480)
		bankswitch_w(v);
	else if (a == 0xf4c0)
		h.coincntr = v;
	else if (a == 0xf500)
		h.gfxrom_select = v;
	else if (a == 0xf5c0 && s_boot)
		oki_write(&s_oki2, v);
}

static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sound: a line's samples (the OKIMs and the K051649 at 0.5 each) ----
static void sound_line(int n)
{
	if (n <= 0)
		return;
	if (n > 16)
		n = 16;
	int32_t sc[16];
	if (!s_boot)
		k051649_render(&s_scc, sc, n);
	for (int i = 0; i < n; i++) {
		h.oki_frac += s_oki.rate;
		while (h.oki_frac >= SND_RATE) {
			h.oki_frac -= SND_RATE;
			h.oki_hold = oki_sample(&s_oki);
		}
		int32_t m = h.oki_hold / 2;
		if (s_boot) {
			h.oki2_frac += s_oki2.rate;
			while (h.oki2_frac >= SND_RATE) {
				h.oki2_frac -= SND_RATE;
				h.oki2_hold = oki_sample(&s_oki2);
			}
			m += h.oki2_hold / 2;
		} else
			m += sc[i] / 2;
		rbx_audio_put(m);
	}
}

// ---- init / frame ----
static void hx_exit(void);
static void hx_reset(void);

static int hx_init(const rbx_game *g)
{
	uint32_t ps, os, os2 = 0;
	s_boot = !strcmp(g->machine, "hexionb");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_tiles_rom = rbx_region("tiles", &s_tiles_size);
	s_prom = rbx_region("proms", &ps);
	const uint8_t *oki = rbx_region("oki", &os);
	const uint8_t *oki2 = s_boot ? rbx_region("oki2", &os2) : NULL;
	if (!s_rom || s_rom_size < 0x8000 || !s_tiles_rom || s_tiles_size < 0x20 || !s_prom || ps < 0x300 || !oki ||
	    (s_boot && !oki2)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_gfx = (uint8_t *)calloc((size_t)(s_tiles_size / 32), 64);
	if (!s_gfx) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	decode_tiles();
	k051649_init(&s_scc, SCC_CLOCK);
	k051649_set_rate(&s_scc, SND_RATE);
	oki_init(&s_oki, OKI_CLOCK, 1, oki, os, 256);
	if (s_boot)
		oki_init(&s_oki2, OKI_CLOCK, 0, oki2, os2, 256);
	s_port_dsw[0] = rbx_port_find("DSW1");
	s_port_dsw[1] = rbx_port_find("DSW2");
	s_port_dsw[2] = rbx_port_find("DSW3");
	s_port_p[0] = rbx_port_find("P1");
	s_port_p[1] = rbx_port_find("P2");
	s_port_sys = rbx_port_find("SYSTEM");
	if (rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, NPENS)) {
		rbx_fail("%s: out of memory", g->set);
		hx_exit();
		return -1;
	}
	hx_reset();
	return 0;
}

static void hx_exit(void)
{
	free(s_gfx);
	s_gfx = NULL;
}

static void hx_reset(void)
{
	memset(&h, 0, offsetof(__typeof__(h), state_end));
	h.k53252[8] = 1;   // (device_reset: Xexex's VC)
	rbx_port_custom(s_port_sys, 0x08, 0);   // (the 052591's busy line: the game waits for 0)
	k051649_reset(&s_scc);
	oki_reset(&s_oki);
	if (s_boot)
		oki_reset(&s_oki2);
	z80_init(&s_z);
	s_z.read_byte = hx_rd;
	s_z.write_byte = hx_wr;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.int_data = 0xff;
	memset(s_zmap, 0, sizeof(s_zmap));
	for (int p = 0; p < 0x80; p++)
		s_zmap[p] = (uint32_t)p * 256 + 256 <= s_rom_size ? s_rom + p * 256 : NULL;
	for (int p = 0; p < 0x20; p++)
		s_zmap[0xa0 + p] = h.ram + p * 256;
	bank_set();
	s_z.read_map = s_zmap;
}

static void hx_frame(void)
{
	uint32_t num, den;
	int lines;
	ccu_timing(&num, &den, &lines);
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)den * 1000 / ((uint64_t)num * (uint64_t)lines));
	for (int line = 0; line < lines; line++) {
		const int vpos = (VIS_H + line) % lines;   // (the frame from the vblank start)
		h.vpos = vpos;
		if (vpos == VIS_H) {   // (the screen's update; the CCU's IRQ1 at line 256)
			rbx_video_wait_idle();
			capture();
			rbx_video_frame_done();
			h.irq = 1;
		}
		if (--h.ccu_int_time_count <= 0) {   // (the CCU's INT_TIME: NMI, an edge once until acked)
			if (!h.nmi) {
				h.nmi = 1;
				z80_gen_nmi(&s_z);
			}
			h.ccu_int_time_count = h.ccu_int_time;
		}
		h.cyc_frac += (uint64_t)Z80_CLOCK * num;
		const unsigned long cyc = (unsigned long)(h.cyc_frac / den);
		h.cyc_frac -= (uint64_t)cyc * den;
		h.z_end += cyc;
		z80_run(&s_z, (unsigned long)h.z_end, (int *)&h.irq, 0);   // (a level: dropped by the CCU's ack)
		h.snd_frac += (uint64_t)SND_RATE * num;
		const int ns = (int)(h.snd_frac / den);
		h.snd_frac -= (uint64_t)ns * den;
		sound_line(ns);
	}
	h.frame++;
}

static int hx_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "hx", &h, (uint32_t)offsetof(__typeof__(h), state_end));
	rc |= k051649_state(&s_scc, ctx, load, "hx_scc");
	rc |= rbx_state_io(ctx, "hx_oki", &s_oki, (uint32_t)offsetof(okim6295_t, rom));
	if (s_boot)
		rc |= rbx_state_io(ctx, "hx_oki2", &s_oki2, (uint32_t)offsetof(okim6295_t, rom));
	z80 z = s_z;
	rc |= rbx_state_io(ctx, "hx_z80", &z, sizeof(z));
	if (!rc && load) {
		z.read_byte = hx_rd;
		z.write_byte = hx_wr;
		z.port_in = z_in;
		z.port_out = z_out;
		z.userdata = NULL;
		z.read_map = s_zmap;
		z.op_rom = NULL;
		s_z = z;
		bank_set();
	}
	return rc ? -1 : 0;
}

static int hx_save(void *ctx) { return hx_state(ctx, 0); }
static int hx_load(void *ctx) { return hx_state(ctx, 1); }
static int hx_supported(const char *machine) { return !strcmp(machine, "hexion") || !strcmp(machine, "hexionb"); }

const rbx_driver rbx_drv_hexion = { "Konami Hexion", hx_init, hx_exit, hx_reset, hx_frame, hx_save, hx_load,
                                    hx_supported, hx_render, hx_render_help };
