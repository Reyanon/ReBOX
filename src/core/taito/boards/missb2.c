/*  Miss Bubble II / Bubble Pong Pong (bootlegs of Bubble Bobble), ported from MAME src/mame/taito/missb2.cpp
    (BSD-3-Clause, copyright-holders: David Haywood) and the bublbobl_state parts it uses (bublbobl.cpp,
    bublbobl_m.cpp: Chris Moore, Nicola Salmoria). Three Z80s (no MCU), 8bpp sprite-only foreground as Bubble Bobble,
    a 256x16 strip background drawn by the sub CPU's palette, YM3526 (rbx_ym) + OKI M6295 with swapped data bits.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/okim6295.h"

#include <stdlib.h>
#include <string.h>

// MAME: 60 Hz, 32*8 x 32*8, visible y 16..239, vblank_time 0 (vblank at line 240); main and sub 6 MHz, sound 3 MHz
#define LINES 256
#define VIS_Y0 16
#define VIS_Y1 239
#define SCREEN_W 256
#define MAIN_FRAME 100000
#define AUDIO_FRAME 50000
#define YM_FRAME 50000      // YM3526 at 3 MHz
#define N_TILES 16384
#define N_BGTILES 512

typedef struct {
	z80 z;
	int irq;              // IRQ line held until acknowledged (HOLD_LINE)
	int reset;
} zcpu;

static int s_bublpong;
static uint8_t *s_main_rom, *s_sub_rom, *s_audio_rom, *s_bg;
static uint32_t s_main_size, s_sub_size, s_audio_size, s_bg_size;
static uint8_t s_vram[0x1d00], s_objram[0x300], s_share[0x1800], s_pal[0x200], s_fcram[0x200], s_feram[8];
static uint8_t s_sub_ram[0x800], s_bgpal[0x200], s_bgvram, s_audio_ram[0x1000];
static zcpu s_main, s_sub, s_audio;
static int s_bank, s_bgbank, s_video_enable, s_flip;
static uint8_t s_main_to_sound, s_sound_to_main;
static int s_m2s_pending, s_s2m_pending, s_nmi_enable, s_nmi_out, s_sreset_old;
static okim6295_t s_oki;
static uint32_t s_oki_acc;
static int32_t s_oki_hold;
// video
static uint8_t *s_tiles, *s_opaque;   // 16384 8x8 tiles, one byte per pixel; opaque = has a pen other than 0xff
static uint16_t s_bg_xo[256];         // the background layout's x offsets (bytes)
static uint8_t s_snap_vram[0x1d00], s_snap_obj[0x300], s_snap_pal[0x200], s_snap_bgpal[0x200], s_snap_bgvram;
static int s_snap_enable, s_snap_flip;
static const uint8_t *s_prom;
// ports
static int s_port_p1, s_port_p2, s_port_dsw1, s_port_dsw2;
// sound
static int32_t *s_mix;
static int s_mix_cap, s_mix_n;
static uint32_t s_ym_done, s_ym_line_start, s_ym_line_len;
static unsigned long s_audio_line_start;
static int s_audio_line_len;

static uint8_t port8(int p) { return (uint8_t)rbx_port_read(p); }

// ---- sound ----
static void ym_run_to(uint32_t pos)
{
	if (pos <= s_ym_done)
		return;
	const int n = rbx_ym_advance(0, pos - s_ym_done, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	// the OKI on the YM's sample clock (sample and hold)
	const uint32_t yr = rbx_ym_rate(0);
	for (int i = 0; i < n; i++) {
		s_oki_acc += s_oki.rate;
		while (s_oki_acc >= yr) {
			s_oki_acc -= yr;
			s_oki_hold = oki_sample(&s_oki);
		}
		s_mix[s_mix_n + i] += s_oki_hold;
	}
	s_mix_n += n;
	s_ym_done = pos;
}

static void ym_sync(void)
{
	zcpu *c = &s_audio;
	uint32_t done = (uint32_t)(c->z.cyc - s_audio_line_start);
	if ((int)done > s_audio_line_len)
		done = (uint32_t)s_audio_line_len;
	ym_run_to(s_ym_line_start + (s_audio_line_len ? rbx_muldiv(s_ym_line_len, done, (uint32_t)s_audio_line_len) : 0));
}

// sound NMI: INPUT_MERGER_ALL_HIGH of (NMI enable, main-to-sound latch pending)
static void update_sound_nmi(void)
{
	int out = s_nmi_enable && s_m2s_pending;
	if (out && !s_nmi_out)
		s_audio.z.nmi_pending = 1;
	s_nmi_out = out;
}

static void audio_reset_cpu(void);

// bublbobl_m.cpp common_sreset
static void common_sreset(int state)
{
	if (state && !s_sreset_old) {
		ym_sync();
		rbx_ym_reset(0);
		s_audio.irq = 0;
		s_s2m_pending = 0;
		s_nmi_enable = 0;
		update_sound_nmi();
		audio_reset_cpu();
	}
	s_audio.reset = state;
	s_sreset_old = state;
}

static uint8_t sound_semaphores_r(void) { return (uint8_t)(0xfc | (s_m2s_pending ? 2 : 0) | (s_s2m_pending ? 1 : 0)); }

static uint8_t bitswap8(uint8_t v, int b7, int b6, int b5, int b4, int b3, int b2, int b1, int b0)
{
	return (uint8_t)(((v >> b7) & 1) << 7 | ((v >> b6) & 1) << 6 | ((v >> b5) & 1) << 5 | ((v >> b4) & 1) << 4 |
	                 ((v >> b3) & 1) << 3 | ((v >> b2) & 1) << 2 | ((v >> b1) & 1) << 1 | ((v >> b0) & 1));
}

// ---- Z80 read maps ----
static const uint8_t *s_main_map[256], *s_sub_map[256], *s_audio_map[256];

static void map_range(const uint8_t **map, uint32_t start, uint32_t end, const uint8_t *mem)
{
	for (uint32_t a = start; a < end; a += 0x100)
		map[a >> 8] = mem ? mem + (a - start) : NULL;
}

static void map_banks(void)
{
	map_range(s_main_map, 0x8000, 0xc000, s_main_rom + 0x10000u + 0x4000u * (uint32_t)s_bank);
	map_range(s_sub_map, 0x9000, 0xa000, s_sub_rom + 0x8000u + 0x1000u * (uint32_t)s_bgbank);
	map_range(s_sub_map, 0xa000, 0xb000, s_sub_rom + 0x9000u + 0x1000u * (uint32_t)s_bgbank);
}

static void update_maps(void)
{
	memset(s_main_map, 0, sizeof(s_main_map));
	memset(s_sub_map, 0, sizeof(s_sub_map));
	memset(s_audio_map, 0, sizeof(s_audio_map));
	map_range(s_main_map, 0x0000, 0x8000, s_main_rom);
	map_range(s_main_map, 0xc000, 0xdd00, s_vram);
	map_range(s_main_map, 0xdd00, 0xe000, s_objram);
	map_range(s_main_map, 0xe000, 0xf800, s_share);
	map_range(s_main_map, 0xf800, 0xfa00, s_pal);
	map_range(s_main_map, 0xfc00, 0xfe00, s_fcram);
	map_range(s_sub_map, 0x0000, 0x8000, s_sub_rom);
	map_range(s_sub_map, 0xb000, 0xb200, s_sub_rom + 0xb000);
	map_range(s_sub_map, 0xc000, 0xc200, s_bgpal);
	map_range(s_sub_map, 0xc800, 0xd000, s_sub_ram);
	map_range(s_sub_map, 0xe000, 0xf800, s_share);
	map_range(s_audio_map, 0x0000, 0x8000, s_audio_rom);
	map_range(s_audio_map, 0x8000, 0x9000, s_audio_ram);
	map_range(s_audio_map, 0xe000, 0xf000, s_audio_rom + 0xe000);
	map_banks();
	s_main.z.read_map = s_main_map;
	s_sub.z.read_map = s_sub_map;
	s_audio.z.read_map = s_audio_map;
}

// ---- main CPU ----
static void sub_reset_cpu(void);

static void bublbobl_bankswitch_w(uint8_t data)
{
	s_bank = (data ^ 4) & 7;
	map_banks();
	int sub_reset = !(data & 0x10);
	if (sub_reset && !s_sub.reset)
		sub_reset_cpu();
	s_sub.reset = sub_reset;
	s_video_enable = data & 0x40;
	s_flip = (data >> 7) & 1;
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_main_rom[a];
	if (a < 0xc000) return s_main_rom[0x10000u + 0x4000u * (uint32_t)s_bank + (a - 0x8000u)];
	if (a < 0xdd00) return s_vram[a - 0xc000];
	if (a < 0xe000) return s_objram[a - 0xdd00];
	if (a < 0xf800) return s_share[a - 0xe000];
	if (a < 0xfa00) return s_pal[a - 0xf800];
	if (a < 0xfa80) {
		switch (a & 3) {
		case 0: s_s2m_pending = 0; return s_sound_to_main;
		case 1: return sound_semaphores_r();
		}
		return 0;
	}
	if (a < 0xfc00) return 0;
	if (a < 0xfe00) return s_fcram[a - 0xfc00];
	if (a <= 0xfe03) return s_feram[a & 3];
	if (a >= 0xfe80 && a <= 0xfe83) return s_feram[4 + (a & 3)];
	switch (a) {
	case 0xff00: return port8(s_port_dsw1);
	case 0xff01: return port8(s_port_dsw2);
	case 0xff02: return port8(s_port_p1);
	case 0xff03: return port8(s_port_p2);
	}
	return 0;
}

static void main_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xc000) return;
	if (a < 0xdd00) { s_vram[a - 0xc000] = v; return; }
	if (a < 0xe000) { s_objram[a - 0xdd00] = v; return; }
	if (a < 0xf800) { s_share[a - 0xe000] = v; return; }
	if (a < 0xfa00) { s_pal[a - 0xf800] = v; return; }
	if (a < 0xfa80) {
		if ((a & 3) == 0) { s_main_to_sound = v; s_m2s_pending = 1; update_sound_nmi(); }
		else if ((a & 3) == 3) common_sreset(v ? 1 : 0);
		return;
	}
	if (a < 0xfb00) return;   // watchdog
	if (a == 0xfb40) { bublbobl_bankswitch_w(v); return; }
	if (a < 0xfc00) return;
	if (a < 0xfe00) { s_fcram[a - 0xfc00] = v; return; }
	if (a <= 0xfe03) { s_feram[a & 3] = v; return; }
	if (a >= 0xfe80 && a <= 0xfe83) s_feram[4 + (a & 3)] = v;
}

// ---- sub CPU ----
static uint8_t sub_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_sub_rom[a];
	if (a >= 0x9000 && a < 0xa000) return s_sub_rom[0x8000u + 0x1000u * (uint32_t)s_bgbank + (a - 0x9000u)];
	if (a >= 0xa000 && a < 0xb000) return s_sub_rom[0x9000u + 0x1000u * (uint32_t)s_bgbank + (a - 0xa000u)];
	if (a >= 0xb000 && a < 0xb200) return s_sub_rom[a];
	if (a >= 0xc000 && a < 0xc200) return s_bgpal[a - 0xc000];
	if (a >= 0xc800 && a < 0xd000) return s_sub_ram[a - 0xc800];
	if (a == 0xd003) return s_bgvram;
	if (a >= 0xe000 && a < 0xf800) return s_share[a - 0xe000];
	return 0;
}
static void sub_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xc000 && a < 0xc200) s_bgpal[a - 0xc000] = v;
	else if (a >= 0xc800 && a < 0xd000) s_sub_ram[a - 0xc800] = v;
	else if (a == 0xd000) {
		// missb2_bg_bank_w: "bit 1 is always high afaik"
		s_bgbank = ((v & 2) ? 1 : 0) | ((v & 1) ? 4 : 0);
		map_banks();
	} else if (a == 0xd003) s_bgvram = v;
	else if (a >= 0xe000 && a < 0xf800) s_share[a - 0xe000] = v;
}

// ---- sound CPU ----
static uint8_t audio_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000) return s_audio_rom[a];
	if (a < 0x9000) return s_audio_ram[a - 0x8000];
	if (a == 0x9000) { ym_sync(); return bitswap8(oki_read(&s_oki), 7, 5, 6, 4, 3, 1, 2, 0); }
	if (a >= 0xa000 && a < 0xb000) { ym_sync(); return rbx_ym_read(0, a & 1); }
	if (a >= 0xb000 && a < 0xc000) {
		switch (a & 3) {
		case 0: s_m2s_pending = 0; update_sound_nmi(); return s_main_to_sound;
		case 1: return sound_semaphores_r();
		}
		return 0;
	}
	if (a >= 0xe000 && a < 0xf000) return s_audio_rom[a];
	return 0;
}

static void audio_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x8000) return;
	if (a < 0x9000) { s_audio_ram[a - 0x8000] = v; return; }
	if (a == 0x9000) { ym_sync(); oki_write(&s_oki, bitswap8(v, 7, 5, 6, 4, 3, 1, 2, 0)); return; }
	if (a >= 0xa000 && a < 0xb000) { ym_sync(); rbx_ym_write(0, a & 1, v); return; }
	if (a >= 0xb000 && a < 0xc000) {
		switch (a & 3) {
		case 0: s_sound_to_main = v; s_s2m_pending = 1; break;
		case 1: s_nmi_enable = 1; update_sound_nmi(); break;
		case 2: s_nmi_enable = 0; update_sound_nmi(); break;
		}
	}
}

static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static void zcpu_init(zcpu *c, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t))
{
	unsigned long cyc = c->z.cyc;
	z80_init(&c->z);
	c->z.read_byte = rd;
	c->z.write_byte = wr;
	c->z.port_in = no_in;
	c->z.port_out = no_out;
	c->z.int_data = 0xff;
	c->z.cyc = cyc;
	c->irq = 0;
	update_maps();
}
static void sub_reset_cpu(void) { zcpu_init(&s_sub, sub_read, sub_write); }
static void audio_reset_cpu(void) { zcpu_init(&s_audio, audio_read, audio_write); }

static void zcpu_run_to(zcpu *c, unsigned long end)
{
	if ((long)(c->z.cyc - end) >= 0)
		return;
	if (c->reset) {
		c->z.cyc = end;
		return;
	}
	z80_run(&c->z, end, &c->irq, 1);   // (irq cleared when acknowledged)
}

// ---- video ----
static void pal444(uint32_t *pal, const uint8_t *ram)
{
	for (int i = 0; i < 256; i++) {   // RGBx_444, big endian
		int c = ram[i * 2] << 8 | ram[i * 2 + 1];
		int r = (c >> 12) & 15, g = (c >> 8) & 15, b = (c >> 4) & 15;
		pal[i] = (uint32_t)((r * 17) << 16 | (g * 17) << 8 | (b * 17));
	}
}

static void mb_render(void)
{
	pal444(rbx_video.palette, s_snap_pal);
	pal444(rbx_video.palette + 256, s_snap_bgpal);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, h = rbx_video.height;
	for (int y = 0; y < h; y++)
		for (int x = 0; x < SCREEN_W; x++)
			bm[y * pitch + x] = 255;
	if (!s_snap_enable)
		return;
	// background: 15 strips of 256x16 (MAME draws bg_offs from bgvram << 4 to (bgvram << 4) | 0xf, exclusive)
	const int base = s_snap_bgvram << 4;
	for (int t = base; t < (base | 0xf); t++) {
		const uint8_t *src = s_bg + (uint32_t)(t % N_BGTILES) * 4096u;
		const int y0 = (t & 0xf) * 0x10;
		for (int ty = 0; ty < 16; ty++) {
			int dy = y0 + ty - VIS_Y0;
			if (dy < 0 || dy >= h)
				continue;
			uint16_t *d = bm + dy * pitch;
			const uint8_t *row = src + ty * 16;
			for (int x = 0; x < SCREEN_W; x++)
				d[x] = (uint16_t)(256 + row[s_bg_xo[x]]);
		}
	}
	const uint8_t *vram = s_snap_vram, *obj = s_snap_obj;
	int sx = 0;
	for (int offs = 0; offs < 0x300; offs += 4) {
		if (!(obj[offs] | obj[offs + 1] | obj[offs + 2] | obj[offs + 3]))
			continue;
		int gfx_num = obj[offs + 1], gfx_attr = obj[offs + 3];
		const uint8_t *prom_line = s_prom + 0x80 + ((gfx_num & 0xe0) >> 1);
		int gfx_offs = (gfx_num & 0x1f) * 0x80;
		if ((gfx_num & 0xa0) == 0xa0)
			gfx_offs |= 0x1000;
		int sy = -obj[offs];
		for (int yc = 0; yc < 32; yc++) {
			int pl = prom_line[yc / 2];
			if (pl & 0x08)
				continue;
			if (!(pl & 0x04)) {
				sx = obj[offs + 2];
				if (gfx_attr & 0x40)
					sx -= 256;
			}
			for (int xc = 0; xc < 2; xc++) {
				int goffs = gfx_offs + xc * 0x40 + (yc & 7) * 0x02 + (pl & 0x03) * 0x10;
				if (goffs + 1 >= (int)sizeof(s_snap_vram))
					continue;
				int code = vram[goffs] + 256 * (vram[goffs + 1] & 0x03) + 1024 * (gfx_attr & 0x0f);
				if (!s_opaque[code])
					continue;
				int flipx = vram[goffs + 1] & 0x40, flipy = vram[goffs + 1] & 0x80;
				int x = sx + xc * 8, y = (sy + yc * 8) & 0xff;
				if (s_snap_flip) {
					x = 248 - x;
					y = 248 - y;
					flipx = !flipx;
					flipy = !flipy;
				}
				const uint8_t *src = s_tiles + code * 64;
				for (int ty = 0; ty < 8; ty++) {
					int dy = y + ty - VIS_Y0;
					if (dy < 0 || dy >= h)
						continue;
					const uint8_t *row = src + (flipy ? 7 - ty : ty) * 8;
					uint16_t *d = bm + dy * pitch;
					for (int tx = 0; tx < 8; tx++) {
						int dx = x + tx;
						if (dx < 0 || dx >= SCREEN_W)
							continue;
						uint8_t c = row[flipx ? 7 - tx : tx];
						if (c != 0xff)
							d[dx] = c;
					}
				}
			}
		}
		sx += 16;
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap_vram, s_vram, sizeof(s_vram));
	memcpy(s_snap_obj, s_objram, sizeof(s_objram));
	memcpy(s_snap_pal, s_pal, sizeof(s_pal));
	memcpy(s_snap_bgpal, s_bgpal, sizeof(s_bgpal));
	s_snap_bgvram = s_bgvram;
	s_snap_enable = s_video_enable;
	s_snap_flip = s_flip;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void mb_reset(void)
{
	s_ym_line_start = s_ym_line_len = s_ym_done = 0;
	s_audio_line_start = 0;
	s_audio_line_len = 0;
	memset(s_vram, 0, sizeof(s_vram));
	memset(s_objram, 0, sizeof(s_objram));
	memset(s_share, 0, sizeof(s_share));
	memset(s_pal, 0, sizeof(s_pal));
	memset(s_fcram, 0, sizeof(s_fcram));
	memset(s_feram, 0, sizeof(s_feram));
	memset(s_sub_ram, 0, sizeof(s_sub_ram));
	memset(s_bgpal, 0, sizeof(s_bgpal));
	memset(s_audio_ram, 0, sizeof(s_audio_ram));
	s_bgvram = 0;
	s_bank = s_bgbank = 0;
	memset(&s_main, 0, sizeof(s_main));
	memset(&s_sub, 0, sizeof(s_sub));
	memset(&s_audio, 0, sizeof(s_audio));
	zcpu_init(&s_main, main_read, main_write);
	zcpu_init(&s_sub, sub_read, sub_write);
	zcpu_init(&s_audio, audio_read, audio_write);
	s_main_to_sound = s_sound_to_main = 0;
	s_m2s_pending = s_s2m_pending = 0;
	s_nmi_enable = s_nmi_out = 0;
	rbx_ym_reset(0);
	oki_reset(&s_oki);
	s_oki_acc = 0;
	s_oki_hold = 0;
	s_video_enable = s_flip = 0;
	// MACHINE_RESET common: /SRESET pulsed; then the bank latch is cleared
	s_sreset_old = 0;
	common_sreset(1);
	common_sreset(0);
	bublbobl_bankswitch_w(0);
	s_ym_done = 0;
	s_mix_n = 0;
}

static void mb_exit(void)
{
	free(s_tiles);
	free(s_opaque);
	s_tiles = s_opaque = NULL;
	free(s_mix);
	s_mix = NULL;
	rbx_ym_exit(0);
}

static int decode_gfx(uint8_t *gfx, uint32_t size)
{
	// ROMREGION_INVERT (not applied by the loader)
	for (uint32_t i = 0; i < size; i++)
		gfx[i] ^= 0xff;
	s_tiles = (uint8_t *)malloc((size_t)N_TILES * 64);
	s_opaque = (uint8_t *)calloc(N_TILES, 1);
	if (!s_tiles || !s_opaque)
		return -1;
	// charlayout: 8x8x8, planes { Q0+0, Q0+4, Q1+0, Q1+4, Q2+0, Q2+4, Q3+0, Q3+4 } (Q = RGN_FRAC(1,4)),
	// x { 3,2,1,0, 11,10,9,8 }, 16 bits a row
	static const int xo[8] = { 3, 2, 1, 0, 11, 10, 9, 8 };
	const uint32_t q = size / 4 * 8;
	const uint32_t planes[8] = { 0, 4, q, q + 4, 2 * q, 2 * q + 4, 3 * q, 3 * q + 4 };
	for (uint32_t t = 0; t < N_TILES; t++) {
		int trans = 0;
		for (int y = 0; y < 8; y++)
			for (int x = 0; x < 8; x++) {
				int v = 0;
				for (int p = 0; p < 8; p++) {
					uint32_t b = t * 128 + planes[p] + (uint32_t)xo[x] + (uint32_t)y * 16;
					v = v << 1 | ((b >> 3) < size && (gfx[b >> 3] & (0x80 >> (b & 7))) ? 1 : 0);
				}
				s_tiles[t * 64 + y * 8 + x] = (uint8_t)v;
				trans += v == 0xff;
			}
		s_opaque[t] = trans < 64;
	}
	// background layouts (bglayout / bglayout_alt): 8bpp bytes, 16 bytes a row, 4096 bytes a strip
	for (int x = 0; x < 256; x++) {
		if (s_bublpong)
			s_bg_xo[x] = (uint16_t)(256 * (x >> 4) + (x & 15));
		else {
			// bglayout_xoffset: column pairs of 2 bytes, interleaved through the strip
			static const uint16_t g8[8] = { 0, 1, 2048, 2049, 8, 9, 2056, 2057 };
			int i = x & 127;
			int v = g8[i & 7] + ((i >> 3) & 1) * 4 + ((i >> 4) & 1) * 256 + ((i >> 5) & 1) * 1024 + ((i >> 6) & 1) * 512;
			v += (x >> 7) * 2;
			// (rows step 16 bytes: the layout's y offsets are y * 128 bits)
			s_bg_xo[x] = (uint16_t)v;
		}
	}
	return 0;
}

static int mb_init(const rbx_game *g)
{
	s_bublpong = !strcmp(g->machine, "bublpong");
	uint32_t gsize = 0, psize = 0, osize = 0;
	s_main_rom = rbx_region("maincpu", &s_main_size);
	s_sub_rom = rbx_region("subcpu", &s_sub_size);
	s_audio_rom = rbx_region("audiocpu", &s_audio_size);
	uint8_t *gfx = rbx_region("gfx1", &gsize);
	s_bg = rbx_region("gfx2", &s_bg_size);
	uint8_t *oki = rbx_region("oki", &osize);
	s_prom = rbx_region("proms", &psize);
	if (!s_main_rom || s_main_size < 0x30000 || !s_sub_rom || s_sub_size < 0x10000 || !s_audio_rom ||
	    s_audio_size < 0x10000 || !gfx || gsize < 0x100000 || !s_bg || s_bg_size < 0x200000 || !oki || !s_prom ||
	    psize < 0x100) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (decode_gfx(gfx, gsize)) {
		rbx_fail("%s: out of memory (graphics)", g->set);
		mb_exit();
		return -1;
	}
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");

	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3526;
	yc.clock = 3000000;
	yc.gain[0] = 102;   // 0.40 (the YM's IRQ is not connected)
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: sound init failed", g->set);
		mb_exit();
		return -1;
	}
	oki_init(&s_oki, 1056000, 1, oki, osize, 102);   // 0.4
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 64;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rbx_ym_rate(0)) || rbx_video_setup(SCREEN_W, VIS_Y1 - VIS_Y0 + 1, 512)) {
		mb_exit();
		return -1;
	}
	mb_reset();
	return 0;
}

static void mb_frame(void)
{
	const unsigned long m0 = s_main.z.cyc, s0 = s_sub.z.cyc, a0 = s_audio.z.cyc;
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_Y1 + 1) {
			vblank_capture();
			s_main.irq = s_sub.irq = 1;
			if (!s_audio.reset)
				s_audio.irq = 1;
		}
		const unsigned long me = (unsigned long)((uint64_t)MAIN_FRAME * (uint64_t)(line + 1) / LINES);
		const unsigned long ae = (unsigned long)((uint64_t)AUDIO_FRAME * (uint64_t)(line + 1) / LINES);
		const unsigned long ap = (unsigned long)((uint64_t)AUDIO_FRAME * (uint64_t)line / LINES);
		s_ym_line_start = s_ym_done;
		s_ym_line_len = (uint32_t)(ae - ap);
		s_audio_line_start = s_audio.z.cyc;
		s_audio_line_len = (int)((a0 + ae) - s_audio.z.cyc);
		if (s_audio_line_len < 0)
			s_audio_line_len = 0;
		zcpu_run_to(&s_main, m0 + me);
		zcpu_run_to(&s_sub, s0 + me);
		zcpu_run_to(&s_audio, a0 + ae);
		ym_run_to(s_ym_line_start + s_ym_line_len);
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	s_ym_done = 0;
}

static int zcpu_state(void *ctx, const char *tag, zcpu *c, int load)
{
	zcpu t = *c;
	if (rbx_state_io(ctx, tag, &t, sizeof(t)))
		return -1;
	if (load) {
		t.z.read_byte = c->z.read_byte;
		t.z.write_byte = c->z.write_byte;
		t.z.port_in = c->z.port_in;
		t.z.port_out = c->z.port_out;
		t.z.userdata = c->z.userdata;
		t.z.read_map = c->z.read_map;
		*c = t;
	}
	return 0;
}

static int mb_state(void *ctx, int load)
{
	int rc = 0;
	rc |= zcpu_state(ctx, "main", &s_main, load);
	rc |= zcpu_state(ctx, "sub", &s_sub, load);
	rc |= zcpu_state(ctx, "audio", &s_audio, load);
	rc |= rbx_state_io(ctx, "vram", s_vram, sizeof(s_vram));
	rc |= rbx_state_io(ctx, "objram", s_objram, sizeof(s_objram));
	rc |= rbx_state_io(ctx, "share", s_share, sizeof(s_share));
	rc |= rbx_state_io(ctx, "pal", s_pal, sizeof(s_pal));
	rc |= rbx_state_io(ctx, "fcram", s_fcram, sizeof(s_fcram));
	rc |= rbx_state_io(ctx, "feram", s_feram, sizeof(s_feram));
	rc |= rbx_state_io(ctx, "subram", s_sub_ram, sizeof(s_sub_ram));
	rc |= rbx_state_io(ctx, "bgpal", s_bgpal, sizeof(s_bgpal));
	rc |= rbx_state_io(ctx, "audram", s_audio_ram, sizeof(s_audio_ram));
	rc |= rbx_state_io(ctx, "oki", s_oki.v, sizeof(s_oki.v) + sizeof(int));
	int32_t misc[14] = { s_bank, s_bgbank, s_video_enable, s_flip, s_main_to_sound, s_sound_to_main, s_m2s_pending,
		s_s2m_pending, s_nmi_enable, s_nmi_out, s_sreset_old, s_bgvram, (int32_t)s_oki_acc, s_oki_hold };
	rc |= rbx_state_io(ctx, "misc", misc, sizeof(misc));
	rc |= rbx_ym_state(0, ctx, load);
	if (rc)
		return -1;
	if (load) {
		s_bank = misc[0]; s_bgbank = misc[1]; s_video_enable = misc[2]; s_flip = misc[3];
		s_main_to_sound = (uint8_t)misc[4]; s_sound_to_main = (uint8_t)misc[5];
		s_m2s_pending = misc[6]; s_s2m_pending = misc[7]; s_nmi_enable = misc[8]; s_nmi_out = misc[9];
		s_sreset_old = misc[10]; s_bgvram = (uint8_t)misc[11]; s_oki_acc = (uint32_t)misc[12]; s_oki_hold = misc[13];
		update_maps();
	}
	return 0;
}

static int mb_save(void *ctx) { return mb_state(ctx, 0); }
static int mb_load(void *ctx) { return mb_state(ctx, 1); }
static int mb_supported(const char *machine) { return !strcmp(machine, "missb2") || !strcmp(machine, "bublpong"); }

const rbx_driver rbx_drv_missb2 = { "Miss Bubble II", mb_init, mb_exit, mb_reset, mb_frame, mb_save, mb_load, mb_supported, mb_render };
