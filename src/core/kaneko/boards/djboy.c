/*  Kaneko DJ Boy and Heavy Unit hardware. Ported from MAME 0.289 src/mame/kaneko/djboy.cpp (BSD-3-Clause,
    copyright-holders: Phil Stroffolino, David Haywood) and hvyunit.cpp (BSD-3-Clause, copyright-holders: Phil Bennett,
    David Haywood); the PANDORA sprites: kan_pand.c (kan_pand.cpp, BSD-3-Clause, copyright-holders: David Haywood).
    Three Z80s at 6 MHz: the main one (IM2, vectors 0xfd at line 240 and 0xff at line 64; the PANDORA's sprite RAM),
    the sub one (tilemap, palette, latches; IRQ at vblank) and the sound one (YM2203 at 3 MHz; DJ Boy's two OKI M6295
    at 1.5 MHz, left and right; NMI from the sound latch). An 80C51 at 6 MHz (DJ Boy's BEAST, Heavy Unit's MERMAID)
    reads the inputs and DIP switches, talks to the sub CPU through two latches and holds the sub CPU in reset while its
    P3 bit 1 is low. One 16x16 tilemap (DJ Boy 64x32, Heavy Unit 32x32 tiles) under the PANDORA's frame buffer.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"
#include "../../video/gfxlayout.h"
#include "../video/kan_pand.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 6000000
#define MCU_HZ (6000000 / 12)
#define YM_HZ 3000000
#define OKI_HZ 1500000
#define LINES 256
#define VIS_Y0 16
#define VIS_H 224

enum { CPU_MAIN, CPU_SUB, CPU_SND };

static int s_hvy;                  // Heavy Unit (else DJ Boy)
static int s_frame_mhz;
static uint8_t s_bankxor;          // (DJ Boy Japan: 0x1f)
static uint8_t *s_rom[3];
static uint32_t s_rom_size[3];
static rbx_gfx s_tiles, s_spr;
static z80 s_z[3];
static mcs51_t s_mcu;
static okim6295_t s_oki[2];
static kan_pand s_pand;
static int s_port[5];              // IN0 IN1 IN2 DSW1 DSW2
static const uint8_t *s_map[3][256];
static int32_t *s_mix, *s_okl, *s_okr;
static int s_mix_n, s_mix_cap;

static struct dj_state {
	uint8_t main_ram[0x1000];      // (Heavy Unit: 0xd000-0xdfff)
	uint8_t share[0x2000];         // 0xe000-0xffff on the main and sub CPUs
	uint8_t vram[0x1000];          // DJ Boy: 0x000 codes, 0x800 attributes; Heavy Unit: 0x000 codes, 0x400 colours
	uint8_t sub_ram[0x1000];       // 0xd000-0xdfff (the palette at its start; Heavy Unit: + 0x800 the low bytes)
	uint8_t snd_ram[0x2000];
	uint8_t bank[3];
	uint8_t videoreg, scrollx, scrolly;
	uint8_t latch[3], pending[3];  // the sound latch, the sub latch (MCU to sub), the MCU latch (sub to MCU)
	uint8_t mcu_p[4];
	uint8_t sub_reset;             // (the MCU's P3 bit 1 low: the sub CPU held in reset)
	int irq[3];                    // (INT lines; the sound one: the YM's)
	uint64_t frac[3], ym_frac, mcu_frac;
	int32_t mcu_debt;
	uint32_t oki_acc;
	int32_t oki_hold[2];
	uint8_t state_end;
} *T;

static struct {
	uint8_t vram[0x1000];
	uint32_t pens[0x200];
	uint16_t scrollx, scrolly;
	uint8_t buffer;
} *s_snap;

enum { L_SND, L_SUB, L_MCU };

static void set_banks(void)
{
	if (s_hvy) {
		for (int p = 0; p < 0x40; p++) {
			s_map[CPU_MAIN][0x80 + p] = s_rom[CPU_MAIN] + ((T->bank[CPU_MAIN] & 7u) * 0x4000 + p * 256u) % s_rom_size[CPU_MAIN];
			s_map[CPU_SUB][0x80 + p] = s_rom[CPU_SUB] + ((T->bank[CPU_SUB] & 3u) * 0x4000 + p * 256u) % s_rom_size[CPU_SUB];
			s_map[CPU_SND][0x80 + p] = s_rom[CPU_SND] + ((T->bank[CPU_SND] & 3u) * 0x4000 + p * 256u) % s_rom_size[CPU_SND];
		}
		return;
	}
	for (int p = 0; p < 0x30; p++)   // 0x8000-0xafff: the main ROM's 0x8000 (not banked)
		s_map[CPU_MAIN][0x80 + p] = s_rom[CPU_MAIN] + 0x8000 + p * 256u;
	for (int p = 0; p < 0x20; p++)   // 0xc000-0xdfff: 32 banks of 8 KB
		s_map[CPU_MAIN][0xc0 + p] = s_rom[CPU_MAIN] + ((T->bank[CPU_MAIN] & 0x1fu) * 0x2000 + p * 256u) % s_rom_size[CPU_MAIN];
	// sub: banks 0-3 the ROM's first 64 KB, 8-15 from 0x10000
	const unsigned sb = T->bank[CPU_SUB] & 0xf;
	const uint32_t so = sb < 8 ? sb * 0x4000u : 0x10000u + (sb - 8) * 0x4000u;
	for (int p = 0; p < 0x40; p++) {
		s_map[CPU_SUB][0x80 + p] = s_rom[CPU_SUB] + (so + p * 256u) % s_rom_size[CPU_SUB];
		s_map[CPU_SND][0x80 + p] = s_rom[CPU_SND] + ((T->bank[CPU_SND] & 7u) * 0x4000 + p * 256u) % s_rom_size[CPU_SND];
	}
}

static void map_setup(void)
{
	memset(s_map, 0, sizeof(s_map));
	for (int c = 0; c < 3; c++)
		for (int p = 0; p < 0x80; p++)
			s_map[c][p] = s_rom[c] + p * 256;
	for (int p = 0; p < 0x20; p++) {
		s_map[CPU_MAIN][0xe0 + p] = T->share + p * 256;
		s_map[CPU_SUB][0xe0 + p] = T->share + p * 256;
		s_map[CPU_SND][0xc0 + p] = T->snd_ram + p * 256;   // (Heavy Unit: 0xc000-0xc7ff, mirrored here)
	}
	for (int p = 0; p < 0x10; p++) {
		if (s_hvy)
			s_map[CPU_MAIN][0xd0 + p] = T->main_ram + p * 256;
		s_map[CPU_SUB][0xc0 + p] = T->vram + p * 256;
		s_map[CPU_SUB][0xd0 + p] = T->sub_ram + p * 256;
	}
	if (s_hvy)   // (0xc800-0xcfff unmapped)
		for (int p = 0x8; p < 0x10; p++)
			s_map[CPU_SUB][0xc0 + p] = NULL;
	set_banks();
	for (int c = 0; c < 3; c++)
		s_z[c].read_map = s_map[c];
}

// ---- the PANDORA's sprite RAM: the address lines swapped (bitswap 15-11, 7-0, 10-8) ----
static inline uint32_t pand_addr(uint16_t off) { return (off & 0xf800u) | ((off & 0xffu) << 3) | ((off >> 8) & 7u); }

// ---- latches ----
static void mcu_irq_update(void) { mcs51_set_input(&s_mcu, MCS51_INT0_LINE, T->pending[L_MCU]); }

static void latch_w(int n, uint8_t v)
{
	T->latch[n] = v;
	if (n == L_SND && !T->pending[L_SND])
		z80_gen_nmi(&s_z[CPU_SND]);   // (data pending: the sound CPU's NMI, taken at its rising edge)
	T->pending[n] = 1;
	if (n == L_MCU)
		mcu_irq_update();
}

static uint8_t latch_r(int n)
{
	T->pending[n] = 0;
	if (n == L_MCU)
		mcu_irq_update();
	return T->latch[n];
}

// ---- memory ----
static uint8_t rd(void *u, uint16_t a)
{
	const z80 *z = (const z80 *)u;
	if (z == &s_z[CPU_MAIN]) {
		const uint16_t base = s_hvy ? 0xc000 : 0xb000;
		if (a >= base && a < base + 0x1000) {
			const uint32_t o = pand_addr(a & 0xfff);
			return o < 0x1000 ? s_pand.st.spriteram[o] : 0;
		}
	}
	return 0;
}

static void wr(void *u, uint16_t a, uint8_t v)
{
	const z80 *z = (const z80 *)u;
	if (a >= 0xe000 && z != &s_z[CPU_SND]) {
		T->share[a & 0x1fff] = v;
		return;
	}
	if (z == &s_z[CPU_MAIN]) {
		const uint16_t base = s_hvy ? 0xc000 : 0xb000;
		if (a >= base && a < base + 0x1000) {
			const uint32_t o = pand_addr(a & 0xfff);
			if (o < 0x1000)
				s_pand.st.spriteram[o] = v;
		} else if (s_hvy && a >= 0xd000 && a < 0xe000)
			T->main_ram[a & 0xfff] = v;
	} else if (z == &s_z[CPU_SUB]) {
		if (a >= 0xc000 && a < 0xd000) {
			if (!s_hvy || a < 0xc800)
				T->vram[a & 0xfff] = v;
		} else if (a >= 0xd000 && a < (s_hvy ? 0xe000 : 0xd900))
			T->sub_ram[a & 0xfff] = v;
	} else if (a >= 0xc000 && a < (s_hvy ? 0xc800 : 0xe000))
		T->snd_ram[a & 0x1fff] = v;
}

static uint8_t mcu_status(void)
{
	return (uint8_t)((T->pending[L_SUB] ? 0 : 4) | (T->pending[L_MCU] ? 8 : 0));
}

static uint8_t io_in(z80 *z, uint8_t p)
{
	if (z == &s_z[CPU_SUB]) {
		switch (p) {
		case 0x04: return latch_r(L_SUB);
		case 0x0c: return mcu_status();
		default: return 0xff;
		}
	}
	if (z == &s_z[CPU_SND]) {
		switch (p) {
		case 0x02: case 0x03: return rbx_ym_read(0, p & 1);
		case 0x04: return latch_r(L_SND);
		case 0x06: return s_hvy ? 0xff : oki_read(&s_oki[0]);
		case 0x07: return s_hvy ? 0xff : oki_read(&s_oki[1]);
		default: return 0xff;
		}
	}
	return 0xff;
}

static void io_out(z80 *z, uint8_t p, uint8_t v)
{
	if (z == &s_z[CPU_MAIN]) {
		if (p == 0x00 || (s_hvy && p == 0x01)) {
			T->bank[CPU_MAIN] = s_hvy ? (uint8_t)(v & 7) : (uint8_t)((v ^ s_bankxor) & 0x1f);
			set_banks();
		} else if (s_hvy && p == 0x02)
			z80_gen_nmi(&s_z[CPU_SUB]);
	} else if (z == &s_z[CPU_SUB]) {
		switch (p) {
		case 0x00:
			T->videoreg = v;
			if (s_hvy)
				T->bank[CPU_SUB] = v & 3;
			else if ((v & 0xc) != 4)
				T->bank[CPU_SUB] = v & 0xf;
			set_banks();
			break;
		case 0x02: latch_w(L_SND, v); break;
		case 0x04: latch_w(L_MCU, v); break;
		case 0x06: T->scrolly = v; break;
		case 0x08: T->scrollx = v; break;
		case 0x0a: if (!s_hvy) z80_gen_nmi(&s_z[CPU_MAIN]); break;
		case 0x0e: if (s_hvy) T->irq[CPU_SUB] = 0; break;   // (sub_ack_w; DJ Boy: the coin counters)
		}
	} else {
		if (p == 0x00) {
			T->bank[CPU_SND] = v;
			set_banks();
		} else if (p == 0x02 || p == 0x03)
			rbx_ym_write(0, p & 1, v);
		else if (!s_hvy && p == 0x06)
			oki_write(&s_oki[0], v);
		else if (!s_hvy && p == 0x07)
			oki_write(&s_oki[1], v);
	}
}

static void ym_irq(int state) { T->irq[CPU_SND] = state; }

// ---- the MCU (BEAST / MERMAID) ----
static uint8_t port(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0xff; }

static uint8_t mcu_in(void *user, int p)
{
	(void)user;
	switch (p) {
	case 0: return s_hvy ? 0xff : 0;
	case 1:
		if (s_hvy)
			return T->mcu_p[1];
		return (T->mcu_p[0] & 1) ? 0 : T->latch[L_MCU];   // (beast_p1_r: the latch while P0 bit 0 is low)
	case 2:
		switch ((T->mcu_p[0] >> 2) & 3) {
		case 0: return port(1);
		case 1: return port(2);
		case 2: return port(0);
		default: return 0xff;
		}
	default: {
		uint8_t d1 = port(3), d2 = port(4);
		if (!s_hvy) {
			d1 = (uint8_t)~d1;
			d2 = (uint8_t)~d2;
		}
		const int sh = (T->mcu_p[0] >> 5) & 3;
		const uint8_t dsw = (uint8_t)(((d2 >> (4 + sh)) & 1) << 3 | ((d2 >> sh) & 1) << 2 | ((d1 >> (4 + sh)) & 1) << 1 | ((d1 >> sh) & 1));
		return (uint8_t)(dsw << 4 | (T->pending[L_SUB] ? 8 : 0) | (T->pending[L_MCU] ? 0 : 4));
	}
	}
}

static void sub_cpu_setup(void);

static void mcu_out(void *user, int p, uint8_t v)
{
	(void)user;
	switch (p) {
	case 0: {
		const uint8_t old = T->mcu_p[0];
		if (!(old & 2) && (v & 2))
			latch_w(L_SUB, T->mcu_p[1]);
		if (!(v & 1)) {
			if (s_hvy)
				T->mcu_p[1] = latch_r(L_MCU);
			else {   // (beast latch: separate acknowledge)
				T->pending[L_MCU] = 0;
				mcu_irq_update();
			}
		}
		T->mcu_p[0] = v;
		break;
	}
	case 3: {
		T->mcu_p[3] = v;
		const uint8_t hold = (uint8_t)!(v & 2);
		if (hold && !T->sub_reset)
			sub_cpu_setup();   // (INPUT_LINE_RESET asserted: reset, held until released)
		T->sub_reset = hold;
		break;
	}
	default: T->mcu_p[p] = v; break;
	}
}

// ---- video ----
static inline uint32_t pal4(unsigned v) { return (uint32_t)(v * 17u); }

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, T->vram, sizeof(s_snap->vram));
	for (int i = 0; i < 0x200; i++) {   // xRGB_444
		const unsigned v = s_hvy ? (unsigned)(T->sub_ram[i] << 8 | T->sub_ram[0x800 + i])
		                         : (unsigned)(T->sub_ram[i * 2] << 8 | T->sub_ram[i * 2 + 1]);
		s_snap->pens[i] = pal4((v >> 8) & 15) << 16 | pal4((v >> 4) & 15) << 8 | pal4(v & 15);
	}
	if (s_hvy) {
		s_snap->scrollx = (uint16_t)(((T->videoreg & 0x40) << 2) + T->scrollx + 96);
		s_snap->scrolly = (uint16_t)(((T->videoreg & 0x80) << 1) + T->scrolly);
	} else {
		s_snap->scrollx = (uint16_t)((T->scrollx | ((T->videoreg & 0xc0) << 2)) - 0x391);
		s_snap->scrolly = (uint16_t)(T->scrolly | ((T->videoreg & 0x20) << 3));
	}
	s_snap->buffer = s_pand.st.buffer;
	rbx_video_frame_done();
}

static void dj_render(void)
{
	memcpy(rbx_video.palette, s_snap->pens, sizeof(uint32_t) * 0x200);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int cols = s_hvy ? 32 : 64, wmask = cols * 16 - 1, hmask = s_hvy ? 511 : 511;
	const uint8_t *code = s_snap->vram, *attr = s_snap->vram + (s_hvy ? 0x400 : 0x800);
	const uint32_t count = s_tiles.count;
	for (int y = 0; y < VIS_H; y++) {
		const int my = (VIS_Y0 + y + s_snap->scrolly) & hmask;
		const int row = (my >> 4) * cols;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256;) {
			const int mx = (x + s_snap->scrollx) & wmask;
			const int ti = row + (mx >> 4);
			const uint8_t at = attr[ti];
			uint32_t c = code[ti] + ((at & 0x0fu) << 8);
			if (!s_hvy && (at & 0x80))
				c |= 0x1000;
			const uint8_t *src = s_tiles.pix + (size_t)(count ? c % count : 0) * 256 + (my & 15) * 16;
			const uint16_t base = (uint16_t)((at >> 4) * 16);
			for (int tx = mx & 15; tx < 16 && x < 256; tx++, x++)
				d[x] = (uint16_t)(base + src[tx]);
		}
	}
	const uint16_t *spr = s_pand.bm + (size_t)s_snap->buffer * 256 * 256;
	for (int y = 0; y < VIS_H; y++) {
		const uint16_t *s = spr + (VIS_Y0 + y) * 256;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++)
			if (s[x])
				d[x] = s[x];
	}
}

// ---- frame ----
static void sound_line(void)
{
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&T->ym_frac, YM_HZ, (uint32_t)s_frame_mhz, LINES);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	if (!s_hvy) {
		const uint32_t yr = rbx_ym_rate(0);
		for (int i = 0; i < n; i++) {
			T->oki_acc += s_oki[0].rate;
			while (T->oki_acc >= yr) {
				T->oki_acc -= yr;
				T->oki_hold[0] = oki_sample(&s_oki[0]);
				T->oki_hold[1] = oki_sample(&s_oki[1]);
			}
			s_okl[s_mix_n + i] = T->oki_hold[0];
			s_okr[s_mix_n + i] = T->oki_hold[1];
		}
	}
	s_mix_n += n;
}

static void cpu_setup(z80 *z);

static void sub_cpu_setup(void)
{
	cpu_setup(&s_z[CPU_SUB]);
	s_z[CPU_SUB].read_map = s_map[CPU_SUB];
	T->irq[CPU_SUB] = 0;
}

static void dj_frame(void)
{
	rbx_audio.frame_mhz = (uint32_t)s_frame_mhz;
	for (int line = 0; line < LINES; line++) {
		if (line == 64) {
			s_z[CPU_MAIN].int_data = 0xff;
			T->irq[CPU_MAIN] = 1;
		} else if (line == 240) {
			s_z[CPU_MAIN].int_data = 0xfd;
			T->irq[CPU_MAIN] = 1;
			vblank_capture();
			kan_pand_eof(&s_pand);
			s_z[CPU_SUB].int_data = 0xff;
			T->irq[CPU_SUB] = 1;
		}
		for (int c = 0; c < 3; c++) {
			const int cyc = rbx_line_cycles(&T->frac[c], CPU_HZ, (uint32_t)s_frame_mhz, LINES);
			if (c == CPU_SUB && T->sub_reset) {
				s_z[c].cyc += (unsigned long)cyc;
				continue;
			}
			// (main: held until taken; sub: DJ Boy held until taken, Heavy Unit asserted until acknowledged;
			// sound: the YM's line, level)
			z80_run(&s_z[c], s_z[c].cyc + (unsigned long)cyc, &T->irq[c], c == CPU_MAIN || (c == CPU_SUB && !s_hvy));
			if (c == CPU_SND)
				sound_line();
		}
		T->mcu_debt += rbx_line_cycles(&T->mcu_frac, MCU_HZ, (uint32_t)s_frame_mhz, LINES);
		if (T->mcu_debt > 0)
			T->mcu_debt -= mcs51_execute(&s_mcu, T->mcu_debt);
	}
	rbx_ym_async_take(0, s_mix, s_mix_n);
	if (s_hvy)
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put(s_mix[i]);
	else
		for (int i = 0; i < s_mix_n; i++)
			rbx_audio_put_stereo(s_mix[i] + s_okl[i], s_mix[i] + s_okr[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void cpu_setup(z80 *z)
{
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = io_in;
	z->port_out = io_out;
	z->userdata = z;
	z->int_data = 0xff;
}

static void dj_reset(void)
{
	rbx_video_wait_idle();
	memset(T, 0, offsetof(struct dj_state, state_end));
	if (s_hvy)
		memset(T->mcu_p, 0xff, sizeof(T->mcu_p));
	for (int c = 0; c < 3; c++)
		cpu_setup(&s_z[c]);
	map_setup();
	kan_pand_reset(&s_pand);
	rbx_ym_reset(0);
	oki_reset(&s_oki[0]);
	oki_reset(&s_oki[1]);
	mcs51_reset(&s_mcu);
	mcu_irq_update();
	s_mix_n = 0;
}

static int dj_supported(const char *m)
{
	return !strcmp(m, "djboy:djboy") || !strcmp(m, "djboy:djboyj") || !strcmp(m, "hvyunit");
}

static void dj_exit(void)
{
	rbx_video_wait_idle();
	rbx_ym_exit(0);
	kan_pand_exit(&s_pand);
	rbx_gfx_free(&s_tiles);
	rbx_gfx_free(&s_spr);
	free(s_snap); s_snap = NULL;
	free(T); T = NULL;
	free(s_mix); s_mix = NULL;
	free(s_okl); s_okl = NULL;
	free(s_okr); s_okr = NULL;
}

static int dj_init(const rbx_game *g)
{
	s_hvy = !strcmp(g->machine, "hvyunit");
	s_bankxor = !strcmp(g->machine, "djboy:djboyj") ? 0x1f : 0;
	s_frame_mhz = s_hvy ? 58000 : 57500;
	static const char *const cpus[3] = { "maincpu", "subcpu", "soundcpu" };
	for (int c = 0; c < 3; c++)
		s_rom[c] = rbx_region(cpus[c], &s_rom_size[c]);
	uint32_t ts = 0, ss = 0, os = 0, ms = 0;
	const uint8_t *tiles = rbx_region(s_hvy ? "tiles" : "bgtiles", &ts), *spr = rbx_region("sprites", &ss);
	const uint8_t *oki = s_hvy ? NULL : rbx_region("oki", &os);
	const uint8_t *mcu = rbx_region(s_hvy ? "mermaid" : "beast", &ms);
	if (!s_rom[0] || !s_rom[1] || !s_rom[2] || s_rom_size[0] < 0x10000 || s_rom_size[1] < 0x10000 || s_rom_size[2] < 0x10000
	    || !tiles || !spr || !mcu || (!s_hvy && !oki)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	static const uint32_t planes[4] = { 0, 1, 2, 3 };
	uint32_t xm[16], yo[16];
	for (int i = 0; i < 8; i++) {   // (gfx_8x8x4_row_2x2_group_packed_msb)
		xm[i] = (uint32_t)i * 4; xm[i + 8] = 256 + (uint32_t)i * 4;
		yo[i] = (uint32_t)i * 32; yo[i + 8] = 512 + (uint32_t)i * 32;
	}
	const rbx_gfx_layout l = { 16, 16, 4, planes, xm, yo, 1024 };
	T = calloc(1, sizeof(*T));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!T || !s_snap || rbx_gfx_decode(&s_tiles, &l, tiles, ts) || rbx_gfx_decode(&s_spr, &l, spr, ss) ||
	    kan_pand_init(&s_pand, &s_spr, 0x100, 0, 0)) {
		rbx_fail("%s: out of memory", g->set);
		dj_exit();
		return -1;
	}
	static const char *const tags[5] = { "IN0", "IN1", "IN2", "DSW1", "DSW2" };
	for (int i = 0; i < 5; i++)
		s_port[i] = rbx_port_find(tags[i]);
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM2203;
	yc.clock = YM_HZ;
	for (int i = 0; i < 4; i++)
		yc.gain[i] = s_hvy ? 205 : 102;   // (all outputs: Heavy Unit 0.80, DJ Boy 0.40 each side)
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		dj_exit();
		return -1;
	}
	s_mix_cap = (int)(rbx_ym_rate(0) / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okl = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_okr = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || !s_okl || !s_okr || (s_hvy ? rbx_audio_setup(rbx_ym_rate(0)) : rbx_audio_setup_stereo(rbx_ym_rate(0))) ||
	    rbx_video_setup(256, VIS_H, 0x200)) {
		rbx_fail("%s: out of memory", g->set);
		dj_exit();
		return -1;
	}
	if (!s_hvy) {
		oki_init(&s_oki[0], OKI_HZ, 0, oki, os, 128);   // (pin 7 low, 0.50: left)
		oki_init(&s_oki[1], OKI_HZ, 0, oki, os, 128);   // (right)
	} else {
		memset(s_oki, 0, sizeof(s_oki));
	}
	mcs51_init(&s_mcu, mcu, ms);
	s_mcu.port_in = mcu_in;
	s_mcu.port_out = mcu_out;
	dj_reset();
	return 0;
}

static int dj_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "dj", T, (uint32_t)offsetof(struct dj_state, state_end));
	rc |= kan_pand_state_io(&s_pand, ctx);
	static const char *const tag[3] = { "main", "sub", "snd" };
	for (int i = 0; i < 3; i++) {
		z80 z = s_z[i];
		rc |= rbx_state_io(ctx, tag[i], &z, sizeof(z));
		if (!rc && load) {
			z.read_byte = rd; z.write_byte = wr; z.port_in = io_in; z.port_out = io_out;
			z.userdata = &s_z[i]; z.op_rom = NULL;
			s_z[i] = z;
		}
	}
	rc |= rbx_state_io(ctx, "mcu", &s_mcu.st, sizeof(s_mcu.st));
	if (!s_hvy)
		for (int i = 0; i < 2; i++) {
			rc |= rbx_state_io(ctx, i ? "okir" : "okil", s_oki[i].v, sizeof(s_oki[i].v));
			rc |= rbx_state_io(ctx, i ? "okircmd" : "okilcmd", &s_oki[i].command, sizeof(s_oki[i].command));
		}
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load)
		map_setup();
	return rc ? -1 : 0;
}
static int dj_save(void *ctx) { return dj_state(ctx, 0); }
static int dj_load(void *ctx) { return dj_state(ctx, 1); }

const rbx_driver rbx_drv_djboy = { "Kaneko DJ Boy", dj_init, dj_exit, dj_reset, dj_frame, dj_save, dj_load,
                                   dj_supported, dj_render, NULL };
