/*  Atari Tetris (and its SN76489 bootleg). Ported from MAME src/mame/atari/atetris.cpp (BSD-3-Clause,
    copyright-holders: Zsolt Vasvari, Aaron Giles).
    A 6502 at 1.79 MHz, a 64 x 32 tilemap of 8x8x4 tiles, an RGB 3-3-2 palette of 256, the 2804 EEPROM (one write per
    unlock), the slapstic 137412-101 banking 0x4000-0x7fff (its range 0x6000-0x7fff), two POKEYs reading the inputs
    as their ALLPOT (atetrisb2: three SN76489 and the inputs as ports instead). IRQ: the line follows bit 5 of the
    scanline every 32 lines from line 48, cleared by a write too. 336 x 240 of 456 x 262 at 7.16 MHz.
    (The MCU bootlegs atetrisb3 / link / atetb5205, the bartop prototype and atetrisb5 are not done.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/pokey.h"
#include "../../sound/sn76496.h"
#include "../machine/slapstic.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 336
#define VIS_H 240
#define LINES 262
#define CLK_LINE 114               // (the 6502's clocks a line: 456 pixels at 4 a clock)
#define CPU_CLOCK 1789772          // 14.318181 MHz / 8
#define FRAME_MHZ 59923            // 7.159 MHz / (456 x 262)

enum { M_POKEY, M_SN };
static int s_m;
static uint8_t *s_rom, *s_tiles;
static uint32_t s_rom_size, s_tiles_size, s_ntiles;
static int s_port_in0, s_port_in1;

static struct ate_state {
	uint8_t ram[0x1000];
	uint8_t vram[0x1000];
	uint8_t pal[0x100];
	uint8_t eeprom_unlocked;
	uint8_t irq_line;
	uint8_t bank;
	int64_t snd_done;          // (the CPU clock the sound chips were run to)
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static uint8_t s_eeprom[0x200];
static char s_nv_path[512];
static m6502_t s_cpu;
static slapstic_t s_slap;
static pokey_t s_pokey[2];
static sn76496_t s_sn[3];
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int16_t *s_tmp;

static struct {
	uint8_t vram[0x1000];
	uint8_t pal[0x100];
} *s_snap;

// ---- the sound chips run to the CPU's clock (their reads and writes in their order with its accesses) ----
static void snd_sync(void)
{
	const int64_t now = s_cpu.cycles;
	if (now <= b.snd_done)
		return;
	uint32_t clocks = (uint32_t)(now - b.snd_done);
	b.snd_done = now;
	if (s_m == M_POKEY) {
		const int cap = s_mix_cap - s_mix_n;
		const int n = pokey_advance(&s_pokey[0], clocks, s_tmp, cap);
		for (int i = 0; i < n; i++)
			s_mix[s_mix_n + i] = s_tmp[i] / 2;   // (0.50 each)
		const int n2 = pokey_advance(&s_pokey[1], clocks, s_tmp, cap);
		for (int i = 0; i < n2 && i < n; i++)
			s_mix[s_mix_n + i] += s_tmp[i] / 2;
		s_mix_n += n;
	} else {
		const int cap = s_mix_cap - s_mix_n;
		int n = 0;
		for (int c = 0; c < 3; c++)   // (their own clock: 14.7456 MHz / 8 against the CPU's 14.318 / 8)
			n = sn76496_render(&s_sn[c], (uint32_t)((uint64_t)clocks * (14745600 / 8) / CPU_CLOCK), s_mix + s_mix_n, cap);
		s_mix_n += n;
	}
}

// ---- the 6502 ----
static uint8_t port8(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static int s_line;
static uint8_t in0(void)   // (bit 6: the screen's vblank, IPT_CUSTOM active low)
{
	if (s_port_in0 >= 0)
		rbx_port_custom(s_port_in0, 0x40, s_line >= VIS_H ? 0x40 : 0);
	return port8(s_port_in0);
}
static uint8_t allpot0(void *ctx) { (void)ctx; return in0(); }
static uint8_t allpot1(void *ctx) { (void)ctx; return port8(s_port_in1); }

static void set_bank(int bank)
{
	b.bank = (uint8_t)bank;
	const uint8_t *base = s_rom + (uint32_t)(bank & 1) * 0x4000;
	for (int p = 0x40; p < 0x60; p++)   // (0x6000-0x7fff: through the read handler, the slapstic sees them)
		s_cpu.rpage[p] = base + (p - 0x40) * 256;
}

static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x6000 && a < 0x8000) {   // the slapstic's range: the bank's byte, then the access counts
		const uint8_t v = s_rom[(uint32_t)(b.bank & 1) * 0x4000 + (a - 0x4000)];
		const int nb = slapstic_access(&s_slap, a);
		if (nb != b.bank)
			set_bank(nb);
		return v;
	}
	if (a >= 0x2400 && a < 0x2600)
		return s_eeprom[a & 0x1ff];
	if (s_m == M_POKEY) {
		if ((a & 0xfc00) == 0x2800) {
			snd_sync();
			return pokey_read(&s_pokey[(a >> 4) & 1], a & 0x0f);
		}
	} else {
		if (a == 0x2808) return in0();
		if (a == 0x2818) return port8(s_port_in1);
	}
	return 0xff;
}

static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x6000 && a < 0x8000) {   // (a write in the range is an access too)
		const int nb = slapstic_access(&s_slap, a);
		if (nb != b.bank)
			set_bank(nb);
		return;
	}
	if (a < 0x1000) { b.ram[a] = v; return; }
	if (a < 0x2000) { b.vram[a - 0x1000] = v; return; }
	if (a < 0x2400) {
		if (s_m == M_POKEY || a < 0x2100)
			b.pal[a & 0xff] = v;
		return;
	}
	if (a < 0x2600) {   // EEPROM 2804, locked after each write
		if (b.eeprom_unlocked) {
			s_eeprom[a & 0x1ff] = v;
			b.eeprom_unlocked = 0;
		}
		return;
	}
	if (s_m == M_POKEY && (a & 0xfc00) == 0x2800) {
		snd_sync();
		pokey_write(&s_pokey[(a >> 4) & 1], a & 0x0f, v);
		return;
	}
	if (s_m == M_SN && (a == 0x2802 || a == 0x2804 || a == 0x2806)) {
		snd_sync();
		sn76496_write(&s_sn[(a - 0x2802) >> 1], v);
		return;
	}
	switch (a & 0xfc00) {
	case 0x3400: b.eeprom_unlocked = 1; break;   // unlock_write8
	case 0x3800:   // irq_ack_w
		b.irq_line = 0;
		m6502_set_irq(&s_cpu, 0);
		break;
	}
}

// ---- drawing ----
static void at_render(void)
{
	for (int i = 0; i < 256; i++) {   // RGB_332
		const uint8_t c = s_snap->pal[i];
		const int r3 = c >> 5, g3 = (c >> 2) & 7, b2 = c & 3;
		const int r = r3 << 5 | r3 << 2 | r3 >> 1, g = g3 << 5 | g3 << 2 | g3 >> 1, bb = b2 * 0x55;
		rbx_video.palette[i] = (uint32_t)(r << 16 | g << 8 | bb);
	}
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t *vr = s_snap->vram;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * pitch;
		const int ty = y >> 3, py = y & 7;
		for (int tx = 0; tx < VIS_W / 8; tx++) {
			const int idx = ty * 64 + tx;
			const uint32_t code = rbx_wrap((uint32_t)vr[idx * 2] | (uint32_t)(vr[idx * 2 + 1] & 7) << 8, s_ntiles);
			const uint16_t color = (uint16_t)(vr[idx * 2 + 1] & 0xf0);
			const uint8_t *row = s_tiles + code * 32 + (uint32_t)py * 4;
			for (int k = 0; k < 4; k++) {
				d[tx * 8 + k * 2] = (uint16_t)(color | row[k] >> 4);
				d[tx * 8 + k * 2 + 1] = (uint16_t)(color | (row[k] & 15));
			}
		}
	}
}

// ---- the frame ----
static void at_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if (line == VIS_H) {   // (the screen drawn at the vblank)
			rbx_video_wait_idle();
			memcpy(s_snap->vram, b.vram, sizeof(b.vram));
			memcpy(s_snap->pal, b.pal, sizeof(b.pal));
			rbx_video_frame_done();
		}
		if ((line & 31) == 16) {   // interrupt_gen: at lines 16, 48, ... the line follows bit 5
			b.irq_line = (line & 32) ? 1 : 0;
			m6502_set_irq(&s_cpu, b.irq_line);
		}
		m6502_run_until(&s_cpu, (int64_t)(b.frame * LINES + (uint32_t)line + 1) * CLK_LINE);
	}
	snd_sync();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void at_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	for (int p = 0; p < 0x10; p++) {
		s_cpu.rpage[p] = b.ram + p * 256;
		s_cpu.wpage[p] = b.ram + p * 256;
	}
	for (int p = 0x10; p < 0x20; p++)
		s_cpu.rpage[p] = b.vram + (p - 0x10) * 256;
	for (int p = 0x20; p < 0x24; p++)   // (the palette RAM, mirrored)
		s_cpu.rpage[p] = (s_m == M_POKEY || p == 0x20) ? b.pal : NULL;
	for (int p = 0x80; p < 0x100; p++)
		s_cpu.rpage[p] = s_rom + p * 256;
	slapstic_reset(&s_slap);
	set_bank(s_slap.current_bank);
	m6502_reset(&s_cpu);
	if (s_m == M_POKEY)
		for (int i = 0; i < 2; i++) {
			pokey_reset(&s_pokey[i]);
		}
	else
		for (int i = 0; i < 3; i++)
			sn76496_reset(&s_sn[i]);
	s_mix_n = 0;
}

static void at_exit(void)
{
	if (s_nv_path[0]) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(s_eeprom, 1, sizeof(s_eeprom), f);
			fclose(f);
		}
		s_nv_path[0] = 0;
	}
	free(s_mix);
	s_mix = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int at_init(const rbx_game *g)
{
	s_m = !strcmp(g->machine, "atetrisb2") ? M_SN : M_POKEY;
	if (!s_bp && !(s_bp = (struct ate_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_tiles = rbx_region("tiles", &s_tiles_size);
	if (!s_rom || !s_tiles || s_rom_size < 0x10000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_ntiles = s_tiles_size / 32;
	if (slapstic_init(&s_slap, 101, 0x6000, 0x7fff, 0, 8)) {
		rbx_fail("%s: slapstic", g->set);
		return -1;
	}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	uint32_t rate;
	if (s_m == M_POKEY) {
		for (int i = 0; i < 2; i++) {
			pokey_init(&s_pokey[i], CPU_CLOCK);
			s_pokey[i].allpot_r = i ? allpot1 : allpot0;
		}
		rate = pokey_rate(&s_pokey[0]);
	} else {
		sn76496_init(&s_sn[0], 14745600 / 8, SN76489A_CONFIG, 128, 4, 0);   // (0.50 each)
		sn76496_init(&s_sn[1], 14745600 / 8, SN76489A_CONFIG, 128, 4, 0);
		sn76496_init(&s_sn[2], 14745600 / 8, SN76489_CONFIG, 128, 4, 0);
		rate = sn76496_rate(&s_sn[0]);
	}
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int16_t *)calloc((size_t)s_mix_cap, sizeof(int16_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_tmp || !s_snap || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 256)) {
		rbx_fail("%s: out of memory", g->set);
		at_exit();
		return -1;
	}
	memset(s_eeprom, 0xff, sizeof(s_eeprom));
	s_nv_path[0] = 0;
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(s_eeprom, 1, sizeof(s_eeprom), f) != sizeof(s_eeprom))
					memset(s_eeprom, 0xff, sizeof(s_eeprom));
				fclose(f);
			}
		}
	}
	at_reset();
	return 0;
}

static int at_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	slapstic_t sl = s_slap;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, (uint32_t)offsetof(m6502_t, cycles) + sizeof(c.cycles));
	rc |= rbx_state_io(ctx, "atetris", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "eeprom", s_eeprom, sizeof(s_eeprom));
	rc |= rbx_state_io(ctx, "slapstic", &sl, 3);
	if (s_m == M_POKEY) {
		rc |= pokey_state(&s_pokey[0], ctx, load, "pokey1");
		rc |= pokey_state(&s_pokey[1], ctx, load, "pokey2");
	} else
		for (int i = 0; i < 3; i++) {
			char tag[8] = "sn0";
			tag[2] = (char)('0' + i);
			rc |= rbx_state_io(ctx, tag, &s_sn[i], (uint32_t)SN76496_STATE_END);
		}
	if (!rc && load) {
		memcpy(&s_cpu, &c, offsetof(m6502_t, cycles) + sizeof(c.cycles));
		s_slap.state = sl.state;
		s_slap.current_bank = sl.current_bank;
		s_slap.loaded_bank = sl.loaded_bank;
		set_bank(b.bank);
	}
	return rc ? -1 : 0;
}

static int at_save(void *ctx) { return at_state(ctx, 0); }
static int at_load(void *ctx) { return at_state(ctx, 1); }
static int at_supported(const char *machine) { return !strcmp(machine, "atetris") || !strcmp(machine, "atetrisb2"); }

const rbx_driver rbx_drv_atetris = { "Atari Tetris", at_init, at_exit, at_reset, at_frame, at_save, at_load,
                                     at_supported, at_render, NULL };
