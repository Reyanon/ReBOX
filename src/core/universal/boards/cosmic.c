/*  Universal 'Cosmic' boards: Cosmic Alien, Space Panic, Magical Spot / II, Devil Zone, No Man's Land.
    Ported from MAME src/mame/universal/cosmic.cpp, cosmic_v.cpp, cosmic.h (BSD-3-Clause, copyright-holders: Nicola
    Salmoria, Lee Taylor).
    A Z80 at 1.8026 MHz (Magical Spot, Devil Zone, No Man's Land: 2.704 MHz); a 256 x 256 1bpp bitmap coloured by a
    PROM map, eight 16 x 16 / 32 x 32 2bpp sprites; Cosmic Alien's starfield, Devil Zone's grid, No Man's Land's trees and
    water. Space Panic takes RST 10h at line 224 and RST 08h at line 0; the others poll (Cosmic Alien the beam line,
    the rest the vblank) and take their coins as NMI / IRQ. Sound: MAME's sample sets (samples/<set>.zip, silent
    without, as MAME) and the 1-bit DAC.
    256 x 192 of 352 x 262 at 5.408 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/samples.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define LINES 262
#define VIS_Y0 32
#define VIS_W 256
#define VIS_H 192
#define VBSTART 224
#define PIXCLOCK 5408000
#define HTOTAL 352
#define SND_RATE 48000
#define NCH 13
#define NSMP 13

enum { M_PANIC, M_COSMICA, M_MAGSPOT, M_DEVZONE, M_NOMNLND };

typedef struct {
	uint8_t vram[0x2000], spr[0x20];
	uint8_t color_reg[3], bg_enable, flip, sound_enabled, dive_select, dac;
	uint8_t coin_prev, irq_line, sys_prev;
	int32_t line;                  // (the beam's line, 0 at the reset as MAME's screen)
	uint32_t frame;                // (frames drawn: the starfield / water scroll)
	uint64_t lines;                // (lines run since the reset)
	uint64_t smp_done;
	uint64_t cyc0;                 // (the CPU's clock at the reset)
	int32_t ch_smp[NCH];
	uint32_t ch_pos[NCH];
	uint8_t ch_on[NCH], ch_loop[NCH];
	uint8_t state_end;
} cz_state;

static cz_state *S;
static z80 s_z80;
static int s_m, s_div;             // (the CPU's divider of 10.816 MHz: 6 or 4)
static const uint8_t *s_rom, *s_prom, *s_user1, *s_user2, *s_user3;
static uint32_t s_rom_size, s_user1_size, s_user2_size, s_user3_size;
static rbx_gfx s_g16, s_g32;
static uint8_t *s_bm;              // (256 x 256 pens)
static uint32_t s_pal[0x48];
static int s_npens;
static const uint8_t *s_map[256];
static int s_port[4], s_port_dsw, s_port_coin;
static int16_t *s_smp[NSMP];
static uint32_t s_smp_len[NSMP];
static int32_t s_mix[2048];
static int s_mix_n;
static unsigned long s_line_cyc;   // (the CPU's clock at the line's start)
static uint64_t s_line_smp;        // (the samples made by the line's start)

static uint8_t portv(int p, uint8_t dflt) { return p >= 0 ? (uint8_t)rbx_port_read(p) : dflt; }

// ---- sound ----
static uint64_t smp_at_line(uint64_t lines) { return lines * HTOTAL * SND_RATE / PIXCLOCK; }
static void snd_run(uint64_t want)
{
	while (S->smp_done < want) {
		int32_t v = S->dac ? 16384 : 0;   // (DAC_1BIT 0.5)
		for (int c = 0; c < NCH; c++) {
			if (!S->ch_on[c])
				continue;
			const int16_t *d = s_smp[S->ch_smp[c]];
			const uint32_t len = s_smp_len[S->ch_smp[c]];
			if (!d || !len) {
				S->ch_on[c] = 0;
				continue;
			}
			if (S->ch_pos[c] >= len) {
				if (!S->ch_loop[c]) {
					S->ch_on[c] = 0;
					continue;
				}
				S->ch_pos[c] = 0;
			}
			v += d[S->ch_pos[c]++] / 4;   // (samples 0.25)
		}
		if (s_mix_n < (int)(sizeof(s_mix) / sizeof(s_mix[0])))
			s_mix[s_mix_n++] = v;
		S->smp_done++;
	}
}
static void snd_sync(void)
{
	const uint64_t end = smp_at_line(S->lines + 1);
	uint64_t want = s_line_smp + (uint64_t)(s_z80.cyc - s_line_cyc) * SND_RATE * (uint64_t)s_div / 10816000u;
	if (want > end)
		want = end;
	snd_run(want);
}
static void smp_start(int ch, int smp, int loop)
{
	S->ch_on[ch] = 1;
	S->ch_smp[ch] = smp;
	S->ch_pos[ch] = 0;
	S->ch_loop[ch] = (uint8_t)loop;
}
static void smp_stop(int ch) { S->ch_on[ch] = 0; }
static int smp_playing(int ch) { return S->ch_on[ch] && s_smp[S->ch_smp[ch]] != NULL; }

static void panic_sound_w(int offset, uint8_t data)
{
	snd_sync();
	if (offset == 11) {
		if (data == 0)
			for (int c = 0; c < 9; c++)
				smp_stop(c);
		S->sound_enabled = data;
	}
	if (!S->sound_enabled)
		return;
	switch (offset) {
	case 0: if (data) smp_start(0, 0, 0); break;   // walk
	case 1: if (data) smp_start(0, 5, 0); break;   // enemy die 1
	case 2:   // drop 1
		if (data) {
			if (!smp_playing(1)) {
				smp_stop(2);
				smp_start(1, 3, 0);
			}
		} else
			smp_stop(1);
		break;
	case 3: if (data && !smp_playing(6)) smp_start(6, 9, 1); break;   // oxygen
	case 5: if (data) smp_start(0, 5, 0); break;   // enemy die 2
	case 6: if (data && !smp_playing(1) && !smp_playing(3)) smp_start(2, 2, 0); break;   // hang
	case 7:   // escape
		if (data) {
			smp_stop(2);
			smp_start(3, 4, 0);
		} else
			smp_stop(3);
		break;
	case 8: if (data) smp_start(0, 1, 0); break;   // stairs
	case 9: if (data) smp_start(4, 8, 0); else smp_stop(4); break;   // extend
	case 10: S->dac = data >> 7; break;   // bonus
	}
}
static void panic_sound2_w(int offset, uint8_t data)
{
	snd_sync();
	if (!S->sound_enabled)
		return;
	if (offset == 0 && data) smp_start(0, 6, 0);   // player die
	if (offset == 1 && data) smp_start(5, 7, 0);   // enemy laugh
}
static void cosmica_sound_w(int offset, uint8_t data)
{
	snd_sync();
	if (offset == 11) {
		if (data == 0)
			for (int c = 0; c < 12; c++)
				smp_stop(c);
		else
			smp_start(0, 0, 1);   // background noise
		S->sound_enabled = data;
	}
	if (!S->sound_enabled)
		return;
	switch (offset) {
	case 0: if (data) smp_start(1, 2, 0); break;   // dive bombing type A
	case 2:   // dive bombing type B
		if (data && S->dive_select >= 2 && S->dive_select <= 7)
			smp_start(S->dive_select, S->dive_select + 1, 0);
		break;
	case 3: S->dive_select = data ? S->dive_select | 0x04 : S->dive_select & 0xfb; break;
	case 4: S->dive_select = data ? S->dive_select | 0x02 : S->dive_select & 0xfd; break;
	case 5: S->dive_select = data ? S->dive_select | 0x01 : S->dive_select & 0xfe; break;
	case 6: if (data) smp_start(8, 9, 0); break;     // fire
	case 7: if (data) smp_start(9, 10, 0); break;    // small explosion
	case 8: if (data) smp_start(10, 11, 0); break;   // loud explosion
	case 9: if (data) smp_start(11, 1, 1); else smp_stop(11); break;   // extend
	case 12: if (data) smp_start(11, 12, 0); break;   // insert coin
	}
}

// ---- the CPU ----
static int vblank(void) { return S->line >= VBSTART || S->line < VIS_Y0; }
static uint8_t nomnlnd_port_r(int offset)
{
	const uint8_t control = portv(s_port[offset], 0xff), fire = portv(s_port[3], 0xff);
	if ((fire & 0xc0) == 0) return 0xff;              // firing: the tank stops
	if ((control & 0x82) == 0) return 0xfe;           // up and left
	if ((control & 0x0a) == 0) return 0xfb;           // down and left
	if ((control & 0x28) == 0) return 0xef;           // down and right
	if ((control & 0xa0) == 0) return 0xbf;           // up and right
	return control;
}
static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_PANIC || s_m == M_COSMICA) {
		if (a < 0x4000) return a < s_rom_size ? s_rom[a] : 0;
		if (a < 0x6000) return S->vram[a - 0x4000];
		if (a >= 0x6800 && a <= 0x6802) return portv(s_port[a - 0x6800], 0xff);
		if (a == 0x6803) {
			if (s_m == M_COSMICA)
				return (uint8_t)((S->line >> 2) & 0x3f);   // (cosmica_pixel_clock_r)
			return portv(s_port[3], 0xff);
		}
		return 0;
	}
	if (a < 0x3000) return a < s_rom_size ? s_rom[a] : 0;
	if (a >= 0x3800 && a < 0x3808)   // magspot_coinage_dip_r
		return (portv(s_port_dsw, 0) & (1 << (7 - (a - 0x3800)))) ? 0 : 1;
	if (a >= 0x5000 && a < 0x5004) {
		if (s_m == M_NOMNLND && a < 0x5002)
			return nomnlnd_port_r(a - 0x5000);
		if (a == 0x5003)
			rbx_port_custom(s_port[3], 0x01, vblank() ? 1 : 0);
		return portv(s_port[a - 0x5000], 0xff);
	}
	if (a >= 0x6000) return S->vram[a - 0x6000];
	return 0;
}
static void mem_w(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	if (s_m == M_PANIC || s_m == M_COSMICA) {
		if (a < 0x4000) return;
		if (a < 0x6000) S->vram[a - 0x4000] = d;
		else if (a < 0x6020) S->spr[a - 0x6000] = d;
		else if (a >= 0x7000 && a <= 0x700b) {
			if (s_m == M_PANIC) panic_sound_w(a - 0x7000, d);
			else cosmica_sound_w(a - 0x7000, d);
		} else if (a >= 0x700c && a <= (s_m == M_PANIC ? 0x700e : 0x700d))
			S->color_reg[a - 0x700c] = d ? 1 : 0;
		else if (a == 0x700f)
			S->flip = d >> 7;
		else if (s_m == M_PANIC && (a == 0x7800 || a == 0x7801))
			panic_sound2_w(a - 0x7800, d);
		return;
	}
	if (a >= 0x6000) S->vram[a - 0x6000] = d;
	else if (a >= 0x4000 && a < 0x4020) S->spr[a - 0x4000] = d;
	else if ((a == 0x4800 && s_m != M_NOMNLND) || (a == 0x480a && s_m == M_NOMNLND)) {
		snd_sync();
	} else if (a == 0x4807 && (s_m == M_DEVZONE || s_m == M_NOMNLND))
		S->bg_enable = d;
	else if (a == 0x480c || a == 0x480d)
		S->color_reg[a - 0x480c] = d ? 1 : 0;
	else if (a == 0x480f)
		S->flip = d >> 7;
}
static uint8_t port_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }   // (no I/O map: unmapped reads 0)
static void port_out(z80 *z, uint8_t p, uint8_t d) { (void)z; (void)p; (void)d; }
static void build_map(void)
{
	const int panic_map = s_m == M_PANIC || s_m == M_COSMICA;
	const uint32_t rom_end = panic_map ? 0x4000 : 0x3000;
	for (int p = 0; p < 256; p++) {
		const uint32_t a = (uint32_t)p << 8;
		s_map[p] = NULL;
		if (a < rom_end && a + 0x100 <= s_rom_size)
			s_map[p] = s_rom + a;
		else if (panic_map && a >= 0x4000 && a < 0x6000)
			s_map[p] = S->vram + (a - 0x4000);
		else if (!panic_map && a >= 0x6000 && a < 0x8000)
			s_map[p] = S->vram + (a - 0x6000);
	}
	s_z80.read_map = s_map;
}

// ---- video ----
static void put(int y, int x, uint8_t pen)
{
	if (S->flip)
		s_bm[(255 - y) * 256 + (255 - x)] = pen;
	else
		s_bm[y * 256 + x] = pen;
}
static uint8_t map_color(uint8_t x, uint8_t y)
{
	uint32_t offs;
	uint8_t pen;
	if (s_m == M_PANIC)
		offs = (uint32_t)(S->color_reg[0] << 9 | S->color_reg[2] << 10 | (x >> 4) << 5 | (y >> 3));
	else if (s_m == M_COSMICA)
		offs = (uint32_t)(S->color_reg[0] << 9 | (x >> 4) << 5 | (y >> 3));
	else
		offs = (uint32_t)(S->color_reg[0] << 9 | (x >> 3) << 4 | (y >> 4));
	pen = offs < s_user1_size ? s_user1[offs] : 0;
	if (S->color_reg[1])
		pen >>= 4;
	return (uint8_t)(pen & (s_m == M_COSMICA || s_m == M_NOMNLND ? 0x07 : 0x0f));
}
static void draw_bitmap(void)
{
	for (uint32_t offs = 0; offs < 0x2000; offs++) {
		uint8_t data = S->vram[offs];
		if (!data)
			continue;
		uint8_t x = (uint8_t)(offs << 3);
		const uint8_t y = (uint8_t)(offs >> 5);
		const uint8_t pen = map_color(x, y);
		for (int i = 0; i < 8; i++) {
			if (data & 0x80)
				put(y, x, pen);
			x++;
			data <<= 1;
		}
	}
}
static void blit(const rbx_gfx *g, uint32_t code, int base, int flipy, int sx, int sy)
{
	if (!g->count)
		return;
	code = rbx_wrap(code, g->count);
	const uint8_t *src = g->pix + (size_t)code * g->width * g->height;
	for (int yy = 0; yy < g->height; yy++) {
		const int y = sy + yy;
		if (y < VIS_Y0 || y >= VBSTART)
			continue;
		const uint8_t *r = src + (flipy ? g->height - 1 - yy : yy) * g->width;
		for (int xx = 0; xx < g->width; xx++) {
			const int x = sx + xx;
			if (x < 0 || x > 255 || !r[xx])
				continue;
			s_bm[y * 256 + x] = (uint8_t)(base + r[xx]);
		}
	}
}
static void draw_sprites(int color_mask, int extra, int base)
{
	for (int offs = 0x20 - 4; offs >= 0; offs -= 4) {
		const uint8_t *s = S->spr + offs;
		if (!s[0])
			continue;
		uint32_t code = ~s[0] & 0x3f;
		const int color = ~s[3] & color_mask;
		if (extra)
			code |= (uint32_t)(s[3] & 0x08) << 3;
		const int flipy = (~s[0] & 0x40) != 0;
		if (s[0] & 0x80)
			blit(&s_g16, code, base + color * 4, flipy, 256 - s[2], s[1]);
		else
			blit(&s_g32, code >> 2, base + color * 4, flipy, 256 - s[2], s[1]);
	}
}
static void draw_starfield(void)
{
	uint8_t y = 0, map = 0;
	do {
		const int va = y & 1, vb = (y >> 1) & 1;
		uint8_t x = 0;
		do {
			const uint8_t x1 = S->flip ? (uint8_t)(x - S->frame) : (uint8_t)(x + S->frame);
			const int hc = (x1 >> 2) & 1, hb_ = (x >> 5) & 1;
			if ((x1 & 0x1f) == 0)
				map = s_user2[((x1 >> 5) | (y >> 1 << 3)) & (s_user2_size - 1)];
			if (((!(hc & va)) & (vb ^ hb_)) && (((x1 ^ map) & (hc | 0x1e)) == 0x1e))
				s_bm[y * 256 + x] = (uint8_t)((map >> 7) | ((map >> 5) & 2) | ((map >> 3) & 4));
			x++;
		} while (x != 0);
		y++;
	} while (y != 0);
}
static void draw_grid(void)
{
	uint32_t horz_addr = 0;
	uint8_t count = 0, horz_data = 0;
	for (int y = 32; y < 224; y++) {
		uint8_t x = 0;
		do {
			uint8_t vert_data = s_user3[(x >> 3) % s_user3_size];
			if (count == 0)
				count = s_user2[horz_addr++ % s_user2_size];
			count++;
			if (count == 0)
				horz_data = s_user2[horz_addr++ % s_user2_size];
			for (int x1 = 0; x1 < 8; x1++) {
				if (!(vert_data & horz_data & 0x80))
					put(y, x, 4);
				horz_data = (uint8_t)(horz_data << 1 | 1);
				vert_data = (uint8_t)(vert_data << 1 | 1);
				x++;
			}
		} while (x != 0);
	}
}
static void draw_nomnlnd_bg(void)
{
	uint8_t y = 0, water = (uint8_t)S->frame;
	do {
		const int vb_ = (y >> 5) & 1, vc_ = (y >> 6) & 1, vd_ = y >> 7;
		uint8_t x = 0;
		do {
			int color = 0;
			const int hd = (x >> 3) & 1, ha_ = (x >> 4) & 1, hb_ = (x >> 5) & 1, hc_ = (x >> 6) & 1, hd_ = x >> 7;
			if (((!vb_) & vc_ & (!vd_)) ^ (vb_ & (!vc_) & vd_)) {
				if (!hd_ && hc_ && !hb_) {   // tree
					const uint32_t offs = (uint32_t)(((x >> 3) & 3) | ((y & 0x1f) << 2) | (S->flip ? 0x80 : 0));
					uint8_t p1 = (uint8_t)(s_user2[offs % s_user2_size] << (x & 7));
					uint8_t p2 = (uint8_t)(s_user2[(offs | 0x400) % s_user2_size] << (x & 7));
					p1 >>= 7;
					p2 >>= 7;
					color = (p1 & p2) | p2 << 1 | (p1 & ~p2) << 2;
				}
			} else if (hd_ && !hc_ && hb_ && !ha_) {   // water
				const uint32_t offs = (uint32_t)(hd | water << 1 | 0x200);
				uint8_t p1 = (uint8_t)(s_user2[offs % s_user2_size] << (x & 7));
				uint8_t p2 = (uint8_t)(s_user2[(offs | 0x400) % s_user2_size] << (x & 7));
				p1 >>= 7;
				p2 >>= 7;
				color = (p1 & p2) | (p1 | p2) << 1 | ((!p1) & hd) << 2;
			}
			if (color)
				put(y, x, (uint8_t)color);
			x++;
		} while (x != 0);
		water++;
		y++;
	} while (y != 0);
}
static void render(void)
{
	memset(s_bm, 0, 256 * 256);
	switch (s_m) {
	case M_PANIC:
		draw_bitmap();
		draw_sprites(0x07, 1, 16);
		break;
	case M_COSMICA:
		draw_starfield();
		draw_bitmap();
		draw_sprites(0x0f, 0, 8);
		break;
	case M_MAGSPOT:
		draw_bitmap();
		draw_sprites(0x07, 0, 16);
		break;
	case M_DEVZONE:
		if (S->bg_enable)
			draw_grid();
		draw_bitmap();
		draw_sprites(0x07, 0, 16);
		break;
	case M_NOMNLND:
		draw_bitmap();
		draw_sprites(0x07, 0, 16);
		if (S->bg_enable)
			draw_nomnlnd_bg();
		break;
	}
	rbx_video_wait_idle();
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			rbx_video.bitmap[y * rbx_video.pitch + x] = s_bm[(y + VIS_Y0) * 256 + x];
	for (int i = 0; i < s_npens; i++)
		rbx_video.palette[i] = s_pal[i];
	rbx_video_frame_done();
}
static uint32_t rgb1(int r, int g, int b) { return (uint32_t)((r ? 0xff : 0) << 16 | (g ? 0xff : 0) << 8 | (b ? 0xff : 0)); }
static void build_palette(void)
{
	uint32_t ind[16];
	memset(s_pal, 0, sizeof(s_pal));
	if (s_m == M_COSMICA) {
		for (int i = 0; i < 8; i++)
			ind[i] = rgb1(i & 1, i & 2, i & 4);
		for (int i = 0; i < 8; i++)
			s_pal[i] = ind[i];
		for (int i = 0; i < 0x20; i++) {
			s_pal[i + 0x08] = ind[s_prom[i] & 7];
			s_pal[i + 0x28] = ind[(s_prom[i] >> 4) & 7];
		}
		s_npens = 0x48;
		return;
	}
	for (int i = 0; i < 16; i++) {
		int r = (i & 1) ? 0xff : 0, g = (i & 2) ? 0xff : 0, b = (i & 4) ? 0xff : 0;
		if (s_m == M_PANIC && (i & 0x0c) == 0x08)
			b = 0xaa;
		if ((s_m == M_MAGSPOT || s_m == M_DEVZONE) && (i & 0x09) == 0x08)
			r = 0xaa;
		ind[i] = (uint32_t)(r << 16 | g << 8 | b);
	}
	// (the background pens: MAME's loops leave the last ones on their default, pen % 16, which is the same)
	for (int i = 0; i < 16; i++)
		s_pal[i] = ind[i];
	const int mask = (s_m == M_MAGSPOT || s_m == M_DEVZONE) ? 0x0f : 0x07;
	for (int i = 0; i < 0x20; i++)
		s_pal[i + 0x10] = ind[s_prom[i] & mask];
	s_npens = 0x30;
}

// ---- machine ----
static void cz_exit(void);
static void cz_reset(void);

static int cz_init(const rbx_game *g)
{
	static const uint32_t xo16[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 128, 129, 130, 131, 132, 133, 134, 135 };
	static uint32_t yo32[32], xo32[32], yo16[16];
	static const char *const panic_names[NSMP] = { "walk", "upordown", "trapped", "falling", "escaping", "ekilled",
		"death", "elaugh", "extral", "oxygen", "coin", NULL, NULL };
	static const char *const cosmica_names[NSMP] = { "backgr", "extend", "divea", "diveb1", "diveb2", "diveb3",
		"diveb4", "diveb5", "diveb6", "fire", "loudexp", "smallexp", "coin" };
	for (int i = 0; i < 16; i++)
		yo16[i] = (uint32_t)i * 8;
	for (int i = 0; i < 32; i++) {
		yo32[i] = (uint32_t)i * 8;
		xo32[i] = (uint32_t)((i >> 3) * 32 * 8 + (i & 7));
	}
	const char *m = g->machine;
	s_m = !strcmp(m, "panic") ? M_PANIC : !strcmp(m, "cosmica") ? M_COSMICA : !strcmp(m, "devzone") ? M_DEVZONE :
	      !strcmp(m, "nomnlnd") ? M_NOMNLND : M_MAGSPOT;
	s_div = (s_m == M_PANIC || s_m == M_COSMICA) ? 6 : 4;
	uint32_t gs, ps;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *gfx = rbx_region("gfx1", &gs);
	s_prom = rbx_region("proms", &ps);
	s_user1 = rbx_region("user1", &s_user1_size);
	s_user2 = rbx_region_opt("user2", &s_user2_size);
	s_user3 = rbx_region_opt("user3", &s_user3_size);
	if (!s_rom || !gfx || gs < 0x100 || !s_prom || ps < 0x20 || !s_user1 || !s_user1_size ||
	    ((s_m == M_COSMICA || s_m == M_DEVZONE || s_m == M_NOMNLND) && (!s_user2 || !s_user2_size)) ||
	    (s_m == M_DEVZONE && (!s_user3 || !s_user3_size))) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	S = (cz_state *)calloc(1, sizeof(cz_state));
	s_bm = (uint8_t *)calloc(256 * 256, 1);
	const uint32_t half = gs / 2;
	const uint32_t planes[2] = { 0, half * 8 };
	const rbx_gfx_layout l16 = { 16, 16, 2, planes, xo16, yo16, 32 * 8 };
	const rbx_gfx_layout l32 = { 32, 32, 2, planes, xo32, yo32, 128 * 8 };
	if (!S || !s_bm || rbx_gfx_decode(&s_g16, &l16, gfx, half) || rbx_gfx_decode(&s_g32, &l32, gfx, half) ||
	    rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 0x48)) {
		rbx_fail("%s: out of memory", g->set);
		cz_exit();
		return -1;
	}
	build_palette();
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)PIXCLOCK * 1000u / (HTOTAL * LINES));
	if (s_m == M_PANIC || s_m == M_COSMICA) {
		s_port[0] = rbx_port_find("P1");
		s_port[1] = rbx_port_find("P2");
		s_port[2] = rbx_port_find("DSW");
		s_port[3] = rbx_port_find("SYSTEM");
		s_port_coin = rbx_port_find("FAKE");
		s_port_dsw = -1;
		const char *const *names = s_m == M_PANIC ? panic_names : cosmica_names;
		rbx_zip *z = rbx_samples_open(s_m == M_PANIC ? "panic" : "cosmica");
		for (int i = 0; z && i < NSMP; i++)
			if (names[i])
				s_smp[i] = rbx_sample_load(z, names[i], SND_RATE, &s_smp_len[i]);
		if (z)
			rbx_zip_close(z);
	} else {
		s_port[0] = rbx_port_find("IN0");
		s_port[1] = rbx_port_find("IN1");
		s_port[2] = rbx_port_find("IN2");
		s_port[3] = rbx_port_find("IN3");
		s_port_coin = rbx_port_find(s_m == M_NOMNLND ? "COIN" : "COINS");
		s_port_dsw = rbx_port_find("DSW");
	}
	memset(&s_z80, 0, sizeof(s_z80));
	cz_reset();
	return 0;
}

static void cz_exit(void)
{
	for (int i = 0; i < NSMP; i++) {
		free(s_smp[i]);
		s_smp[i] = NULL;
		s_smp_len[i] = 0;
	}
	rbx_gfx_free(&s_g16);
	rbx_gfx_free(&s_g32);
	free(s_bm);
	s_bm = NULL;
	free(S);
	S = NULL;
}

static void cz_reset(void)
{
	memset(S, 0, offsetof(cz_state, state_end));
	S->sound_enabled = (s_m == M_PANIC || s_m == M_COSMICA) ? 1 : 0;   // (init_panic, init_cosmica)
	S->coin_prev = (uint8_t)portv(s_port_coin, 0);
	S->sys_prev = (uint8_t)portv(s_port[3], 0xff);
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = port_in;
	s_z80.port_out = port_out;
	build_map();
	S->cyc0 = s_z80.cyc;
	s_mix_n = 0;
}

static void coins(void)
{
	const uint8_t c = portv(s_port_coin, 0), old = S->coin_prev;
	S->coin_prev = c;
	if (s_m == M_PANIC) {   // (panic_coin_inserted: the coin sample when a coin bit goes low; not the program's)
		const uint8_t sys = portv(s_port[3], 0xff), fell = (uint8_t)(S->sys_prev & ~sys & 0xc0);
		S->sys_prev = sys;
		if (fell && S->sound_enabled)
			smp_start(0, 10, 0);
		return;
	}
	if (s_m == M_COSMICA || s_m == M_NOMNLND) {   // (coin_inserted_nmi / cosmica_coin_inserted)
		if ((c & 1) && !(old & 1))
			z80_gen_nmi(&s_z80);
		return;
	}
	if ((c & 1) != (old & 1)) {   // coin_inserted_irq0: HOLD_LINE while in (PORT_IMPULSE(1)), CLEAR_LINE after
		S->irq_line = c & 1;
		s_z80.int_data = 0xff;
	}
	if ((c & 2) && !(old & 2))    // coin_inserted_nmi
		z80_gen_nmi(&s_z80);
}

static void cz_frame(void)
{
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)PIXCLOCK * 1000u / (HTOTAL * LINES));
	coins();
	int irq = S->irq_line;
	do {
		if (s_m == M_PANIC) {   // (panic_scanline)
			if (S->line == 224) {
				s_z80.int_data = 0xd7;
				irq = 1;
			} else if (S->line == 0) {
				s_z80.int_data = 0xcf;
				irq = 1;
			}
		}
		s_line_cyc = s_z80.cyc;
		s_line_smp = smp_at_line(S->lines);
		// (to the line's end from the reset's clock: an instruction's overrun is not added to the next line)
		const uint64_t c1 = (S->lines + 1) * 704 / (uint64_t)s_div;
		z80_run(&s_z80, (unsigned long)S->cyc0 + (unsigned long)c1, &irq, 1);
		snd_run(smp_at_line(S->lines + 1));
		S->lines++;
		if (++S->line == LINES)
			S->line = 0;
	} while (S->line != VBSTART);
	S->irq_line = (uint8_t)irq;
	render();
	S->frame++;
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static int cz_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 z = s_z80;
	if (rbx_state_io(ctx, "czS", S, (uint32_t)offsetof(cz_state, state_end)) || rbx_state_io(ctx, "czz80", &z, sizeof(z)))
		return -1;
	if (load) {   // (the callbacks and the read map stay this run's)
		const z80 keep = s_z80;
		z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
		z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
		s_z80 = z;
		build_map();
	}
	return 0;
}
static int cz_save(void *ctx) { return cz_state_io(ctx, 0); }
static int cz_load(void *ctx) { return cz_state_io(ctx, 1); }
static int cz_supported(const char *machine)
{
	return !strcmp(machine, "panic") || !strcmp(machine, "cosmica") || !strcmp(machine, "magspot") ||
	       !strcmp(machine, "devzone") || !strcmp(machine, "nomnlnd");
}

const rbx_driver rbx_drv_cosmic = { "Universal Cosmic Alien", cz_init, cz_exit, cz_reset, cz_frame, cz_save, cz_load,
                                    cz_supported, NULL, NULL };
