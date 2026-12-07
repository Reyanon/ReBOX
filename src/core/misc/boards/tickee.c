/*  Raster Elite Tickee Tickats hardware (Tickee Tickats, Ghost Hunter, Tut's Tomb, Mouse Attack, Rapid Fire, Mallet
    Madness), ported to C from MAME src/mame/misc/tickee.cpp (BSD-3-Clause, copyright-holders: Aaron Giles), with
    src/devices/video/tlc34076.cpp (BSD-3-Clause, copyright-holders: Philip Bennett, Aaron Giles) and
    src/devices/machine/ticket.cpp (BSD-3-Clause, copyright-holders: Aaron Giles).
    TMS34010 (src/core/cpu/tms34010), its memory maps, the scanline update, the light gun interrupts (timers at the
    crosshair's beam position while the palette is flashed), the 6-bit RAMDAC, the ticket dispensers, YM2149 x2
    (tickee / ghoshunt), YM2149 + OKI (mouseatk), YM2151 + banked OKI (rapidfir / maletmad), as MAME.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../cheat_cpu.h"
#include "../../rbx.h"
#include "../../cpu/tms34010/tms34010.h"
#include "../../sound/ay8910.h"
#include "../../sound/okim6295.h"
#include "../../sound/rbx_ym.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { M_TICKEE, M_GHOSHUNT, M_MOUSEATK, M_RAPIDFIR, M_MALETMAD };

// the machine configuration
static int s_m;
static uint32_t s_clock, s_dot;    // TMS34010 input clock, pixel clock
static int s_beamxadd, s_beamyadd;
static uint32_t s_vram_words;      // 0x40000 or 0x80000
static uint32_t s_nv_bytes;        // NVRAM (DS1220: 0x800 bytes; rapidfir's map 0x1000)
static int s_nticket;
static uint32_t s_ticket_period;   // in pixel ticks
static int s_port[8];
enum { P_DSW, P_IN0, P_IN1, P_IN2, P_DSW0, P_DSW1, P_GUN0 };
static int s_gunx_port[2], s_guny_port[2];

// memory (heap, ADR-040)
static uint16_t *s_vram;
static uint16_t *s_nvram;
static uint16_t *s_fb;            // the screen's visible lines (512 x 320)
static uint16_t *s_rom;
static uint32_t s_rom_size;
static uint8_t *s_oki_rom;
static uint32_t s_oki_size;
static int32_t *s_mix;
static int s_mix_cap;
static char s_nv_path[512];

static ay8910_t s_ay[2];
static okim6295_t s_oki;

#define AY_GAIN 128   // (0.50)

// state (saved)
static struct {
	uint8_t palette_blank, gunx[2], pad0;
	// TLC34076
	uint8_t tlc_regs[16], tlc_pal[3][256], tlc_data[3], tlc_readindex, tlc_writeindex, pad1;
	// ticket dispensers: power, status, the next toggle (pixel tick)
	uint8_t tk_power[2], tk_status[2];
	uint64_t tk_at[2];
	uint32_t oki_bank;
	// the gun timers of this frame: set / clear, per player (dot in the frame, -1 = none)
	int32_t gun_set[2], gun_clr[2];
	uint64_t ticks;           // pixel ticks since the start
	uint64_t cyc_frac, cyc_target;
	uint64_t frame_tick0;     // the frame's line 0 start
	uint64_t snd_frac, snd_frac2;
	int32_t oki_cur;
} S;

static inline uint8_t pal6(uint8_t v) { v &= 0x3f; return (uint8_t)((v << 2) | (v >> 4)); }

// ---- TLC34076 (6-bit) ----
static void tlc_reset(void)
{
	static const uint8_t init[16] = { 0, 0, 0xff, 0, 0, 0, 0, 0, 0x03, 0x00, 0x3f, 0x2d, 0x00, 0, 0x00, 0x00 };
	memcpy(S.tlc_regs, init, sizeof(init));
}
static uint32_t tlc_pen(int i)
{
	if ((i & S.tlc_regs[2]) != i)
		return 0;
	return (uint32_t)pal6(S.tlc_pal[0][i]) << 16 | (uint32_t)pal6(S.tlc_pal[1][i]) << 8 | pal6(S.tlc_pal[2][i]);
}
static uint8_t tlc_read(int offset)
{
	offset &= 0x0f;
	uint8_t result = S.tlc_regs[offset];
	if (offset == 1) {
		if (S.tlc_readindex == 0)
			for (int i = 0; i < 3; i++)
				S.tlc_data[i] = S.tlc_pal[i][S.tlc_regs[3]];
		result = S.tlc_data[S.tlc_readindex++];
		if (S.tlc_readindex == 3) {
			S.tlc_readindex = 0;
			S.tlc_regs[3]++;
		}
	}
	return result;
}
static void tlc_write(int offset, uint8_t data)
{
	offset &= 0x0f;
	S.tlc_regs[offset] = data;
	switch (offset) {
	case 0: S.tlc_writeindex = 0; break;
	case 1:
		S.tlc_data[S.tlc_writeindex++] = data;
		if (S.tlc_writeindex == 3) {
			for (int i = 0; i < 3; i++)
				S.tlc_pal[i][S.tlc_regs[0]] = S.tlc_data[i];
			S.tlc_writeindex = 0;
			S.tlc_regs[0]++;
		}
		break;
	case 3: S.tlc_readindex = 0; break;
	case 15: tlc_reset(); break;
	}
}

// ---- the time: pixel ticks of the screen, the TMS34010 at clock / 8 ----
static uint64_t now_tick(void)
{
	// (the TMS34010's cycles in pixel ticks: its time inside the current line)
	return tms34010_total_cycles() * s_dot / (s_clock / 8);
}

// ---- ticket dispensers (ticket.cpp: the status toggles every period while the motor runs) ----
static void ticket_update(int i, uint64_t t)
{
	while (S.tk_power[i] && S.tk_at[i] <= t) {
		S.tk_status[i] ^= 1;
		S.tk_at[i] += s_ticket_period;
	}
}
static void ticket_motor(int i, int state)
{
	if (i >= s_nticket)
		return;
	uint64_t t = now_tick();
	ticket_update(i, t);
	if (state && !S.tk_power[i]) {
		S.tk_at[i] = t + s_ticket_period;
		S.tk_power[i] = 1;
		S.tk_status[i] = 0;
	} else if (!state && S.tk_power[i])
		S.tk_power[i] = 0;
}
static int ticket_line(int i)
{
	if (i >= s_nticket)
		return 0;
	ticket_update(i, now_tick());
	return S.tk_status[i];
}

static uint16_t port_rd(int p)
{
	if (s_port[p] < 0)
		return 0xffff;
	// (the ticket status bits, IPT_CUSTOM)
	if (p == P_IN0 && s_m <= M_MOUSEATK)
		rbx_port_custom(s_port[p], 0x06, (ticket_line(1) ? 0x02 : 0) | (ticket_line(0) ? 0x04 : 0));
	else if (p == P_IN2 && s_m == M_GHOSHUNT)
		rbx_port_custom(s_port[p], 0x06, (ticket_line(1) ? 0x02 : 0) | (ticket_line(0) ? 0x04 : 0));
	else if (p == P_IN1 && s_m == M_MALETMAD)
		rbx_port_custom(s_port[p], 0x40, ticket_line(0) ? 0x40 : 0);
	return (uint16_t)rbx_port_read(s_port[p]);
}

// the YM2149s' ports (MAME: ym1 A DSW, B IN1; ym2 A IN0, B IN2)
static uint8_t ay0_a(void *u) { (void)u; return (uint8_t)port_rd(P_DSW); }
static uint8_t ay0_b(void *u) { (void)u; return (uint8_t)port_rd(P_IN1); }
static uint8_t ay1_a(void *u) { (void)u; return (uint8_t)port_rd(P_IN0); }
static uint8_t ay1_b(void *u) { (void)u; return (uint8_t)port_rd(P_IN2); }

// ---- sound (brought up to the TMS34010's time before a write) ----
static void sound_run(uint64_t t)
{
	if (s_m == M_TICKEE || s_m == M_GHOSHUNT || s_m == M_MOUSEATK) {
		const uint32_t ayclk = s_m == M_MOUSEATK ? 1000000 : 14318181 / 8;
		// AY clocks up to t
		uint64_t target = t * ayclk / s_dot;
		if (target <= S.snd_frac)
			return;
		uint32_t clocks = (uint32_t)(target - S.snd_frac);
		S.snd_frac = target;
		if (s_mix_cap <= 0)
			return;
		int room = s_mix_cap;
		int n0 = ay8910_render(&s_ay[0], clocks, s_mix, room);
		if (s_m != M_MOUSEATK)
			ay8910_render(&s_ay[1], clocks, s_mix, room);
		if (s_m == M_MOUSEATK) {   // the OKI at its rate, held between its samples
			const uint32_t rate = ay8910_rate(&s_ay[0]);
			for (int i = 0; i < n0; i++) {
				S.snd_frac2 += s_oki.rate;
				while (S.snd_frac2 >= rate) {
					S.snd_frac2 -= rate;
					S.oki_cur = oki_sample(&s_oki);
				}
				s_mix[i] += S.oki_cur;
			}
		}
		for (int i = 0; i < n0; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)(n0 > 0 ? n0 : 0));
	} else {
		const uint32_t ymclk = 3579545;
		uint64_t target = t * ymclk / s_dot;
		if (target <= S.snd_frac)
			return;
		uint32_t clocks = (uint32_t)(target - S.snd_frac);
		S.snd_frac = target;
		int n = rbx_ym_advance(0, clocks, s_mix, s_mix_cap);
		const uint32_t rate = rbx_ym_rate(0);
		for (int i = 0; i < n; i++) {
			S.snd_frac2 += s_oki.rate;
			while (S.snd_frac2 >= rate) {
				S.snd_frac2 -= rate;
				S.oki_cur = oki_sample(&s_oki);
			}
			rbx_audio_put(s_mix[i] + S.oki_cur);
		}
		memset(s_mix, 0, sizeof(int32_t) * (size_t)(n > 0 ? n : 0));
	}
}
static void sound_sync(void) { sound_run(now_tick()); }

static void oki_set_bank(uint32_t b)
{
	S.oki_bank = b;
	s_oki.bank = b * 0x40000;   // (set_rom_bank: 0x40000 a bank; past the ROM's end reads 0)
}

// ---- the bus ----
static void control_w(int offset, uint8_t data)
{
	switch (offset) {
	case 2: S.palette_blank = data & 1; break;
	case 3:
		ticket_motor(0, (~data >> 3) & 1);
		ticket_motor(1, (~data >> 2) & 1);
		break;
	}
}

// the 0x04xxxxxx block of the older boards (bases differ: tickee / mouseatk, ghoshunt)
static uint16_t old_read(uint32_t a)
{
	const uint32_t nvb = s_m == M_GHOSHUNT ? 0x04100000 : 0x04000000;
	const uint32_t tlcb = s_m == M_GHOSHUNT ? 0x04200000 : 0x04100000;
	const uint32_t ymb = s_m == M_GHOSHUNT ? 0x04300000 : 0x04200000;
	if (a >= nvb && a < nvb + 0x4000)
		return s_nvram[(a - nvb) >> 4];
	if (a >= tlcb && a < tlcb + 0x100)
		return tlc_read((int)((a - tlcb) >> 4)) | 0xff00;
	if (a >= ymb && a < ymb + 0x10) {
		sound_sync();
		return ay8910_data_r(&s_ay[0]) | 0xff00;
	}
	if (a >= ymb + 0x100 && a < ymb + 0x110) {
		if (s_m == M_MOUSEATK) {
			sound_sync();
			return oki_read(&s_oki) | 0xff00;
		}
		sound_sync();
		return ay8910_data_r(&s_ay[1]) | 0xff00;
	}
	if (s_m != M_GHOSHUNT && a >= 0x04400040 && a < 0x04400050)
		return port_rd(P_IN2);
	return 0;
}
static void old_write(uint32_t a, uint16_t v)
{
	const uint32_t nvb = s_m == M_GHOSHUNT ? 0x04100000 : 0x04000000;
	const uint32_t tlcb = s_m == M_GHOSHUNT ? 0x04200000 : 0x04100000;
	const uint32_t ymb = s_m == M_GHOSHUNT ? 0x04300000 : 0x04200000;
	const uint32_t ctlb = s_m == M_GHOSHUNT ? 0x04500000 : 0x04400000;
	if (a >= nvb && a < nvb + 0x4000) { s_nvram[(a - nvb) >> 4] = v; return; }
	if (a >= tlcb && a < tlcb + 0x100) { tlc_write((int)((a - tlcb) >> 4), (uint8_t)v); return; }
	// address_data_w: offset 0 the address, 1 the data (mouseatk's map has offset 0 only)
	if (a >= ymb && a < ymb + (s_m == M_MOUSEATK ? 0x10u : 0x20u)) {
		sound_sync();
		ay8910_write(&s_ay[0], (int)((a - ymb) >> 4), (uint8_t)v);
		return;
	}
	if (a >= ymb + 0x100 && a < ymb + 0x110 && s_m == M_MOUSEATK) {
		sound_sync();
		oki_write(&s_oki, (uint8_t)v);
		return;
	}
	if (a >= ymb + 0x100 && a < ymb + 0x120 && s_m != M_MOUSEATK) {
		sound_sync();
		ay8910_write(&s_ay[1], (int)((a - ymb - 0x100) >> 4), (uint8_t)v);
		return;
	}
	if (a >= ctlb && a < ctlb + 0x80) { control_w((int)((a - ctlb) >> 4), (uint8_t)v); return; }
	tms34010_unmapped();
}

static uint16_t rf_read(uint32_t a)
{
	if (a >= 0xfc000000 && a < 0xfc000010) return S.gunx[0];
	if (a >= 0xfc000100 && a < 0xfc000110) return S.gunx[1];
	if (a >= 0xfc000400 && a < 0xfc000410) return 0;   // nopr
	if (a >= 0xfc000500 && a < 0xfc000510) return 0;
	if (a >= 0xfc000800 && a < 0xfc000810) return port_rd(P_IN0);
	if (a >= 0xfc000900 && a < 0xfc000910) return port_rd(P_IN1);
	if (a >= 0xfc000a00 && a < 0xfc000a10) return port_rd(P_IN2);
	if (a >= 0xfc000b00 && a < 0xfc000b10) return port_rd(P_DSW0);
	if (a >= 0xfc000c00 && a < 0xfc000c20) return port_rd(P_DSW1);
	if (a >= 0xfc000e00 && a < 0xfc000e20) return 0xffff;   // (watchdog reset16_r)
	if ((a & ~0x80000u) >= 0xfc100000 && (a & ~0x80000u) < 0xfc100100)
		return tlc_read((int)(((a & ~0x80000u) - 0xfc100000) >> 4)) | 0xff00;
	if (a >= 0xfc200000 && a < 0xfc208000) return s_nvram[(a - 0xfc200000) >> 4];
	if (a >= 0xfc300000 && a < 0xfc300010) { sound_sync(); return oki_read(&s_oki) | 0xff00; }
	if (a >= 0xfc400000 && a < 0xfc400020) { sound_sync(); return rbx_ym_read(0, (a - 0xfc400000) >> 4) | 0xff00; }
	return 0xffff;   // (unmap_value_high)
}
static void rf_write(uint32_t a, uint16_t v)
{
	if (a >= 0x02000000 && a < 0x02800000) {   // rapidfir_transparent_w: zero bytes not written
		uint16_t *p = &s_vram[(a - 0x02000000) >> 4];
		uint16_t m = 0;
		if (v & 0xff00) m |= 0xff00;
		if (v & 0x00ff) m |= 0x00ff;
		*p = (uint16_t)((*p & ~m) | (v & m));
		return;
	}
	if (a >= 0xfc000500 && a < 0xfc000510) {   // rapidfir_output_w
		if (s_nticket)
			ticket_motor(0, (v >> 4) & 1);
		return;
	}
	if (a >= 0xfc000600 && a < 0xfc000610) { S.palette_blank = v & 1; return; }
	if (a >= 0xfc000700 && a < 0xfc000710) {   // sound_bank_w
		sound_sync();
		switch (v & 0xff) {
		case 0x2c: oki_set_bank(0); break;
		case 0x2d: oki_set_bank(1); break;
		case 0x1c: oki_set_bank(2); break;
		case 0x1d: oki_set_bank(3); break;
		}
		return;
	}
	if ((a & ~0x80000u) >= 0xfc100000 && (a & ~0x80000u) < 0xfc100100) {
		tlc_write((int)(((a & ~0x80000u) - 0xfc100000) >> 4), (uint8_t)v);
		return;
	}
	if (a >= 0xfc200000 && a < 0xfc208000) { s_nvram[(a - 0xfc200000) >> 4] = v; return; }
	if (a >= 0xfc300000 && a < 0xfc300010) { sound_sync(); oki_write(&s_oki, (uint8_t)v); return; }
	if (a >= 0xfc400000 && a < 0xfc400020) { sound_sync(); rbx_ym_write(0, (a - 0xfc400000) >> 4, (uint8_t)v); return; }
	tms34010_unmapped();
}

static uint16_t bus_read(uint32_t a) { return s_m >= M_RAPIDFIR ? rf_read(a) : old_read(a); }
static void bus_write(uint32_t a, uint16_t v)
{
	if (s_m >= M_RAPIDFIR)
		rf_write(a, v);
	else
		old_write(a, v);
}
static int ti_pure_read(uint32_t a)
{
	// (the sound chips' reads advance the sound, the ticket lines depend on the time)
	if (s_m >= M_RAPIDFIR)
		return !(a >= 0xfc000800 && a < 0xfc000c20) && !(a >= 0xfc300000 && a < 0xfc400020);
	return 0;
}

static void rf_to_shiftreg(uint32_t address, uint16_t *shiftreg)
{
	if (address < 0x800000)
		memcpy(shiftreg, &s_vram[address >> 4], 0x400);
}
static void rf_from_shiftreg(uint32_t address, uint16_t *shiftreg)
{
	if (address < 0x800000)
		memcpy(&s_vram[address >> 4], shiftreg, 0x400);
}

static void scanline_update(int scanline, const tms34010_display_params *params, uint16_t *dest)
{
	(void)scanline;
	uint16_t const *const src = &s_vram[(params->rowaddr << 8) & 0x3ff00];
	int coladdr = params->coladdr << 1;
	int hs = params->hsblnk > 1024 ? 1024 : params->hsblnk;
	if (S.palette_blank) {
		for (int x = params->heblnk; x < hs; x += 2)
			dest[x] = dest[x + 1] = 0xff;
	} else {
		for (int x = params->heblnk; x < hs; x += 2) {
			uint16_t pixels = src[coladdr++ & 0xff];
			dest[x + 0] = pixels & 0xff;
			dest[x + 1] = pixels >> 8;
		}
	}
}

// ---- the light guns (tickee_gun_state: setup_gun_interrupts at line 0) ----
static void gun_setup(void)
{
	S.gun_set[0] = S.gun_set[1] = S.gun_clr[0] = S.gun_clr[1] = -1;
	if (!S.palette_blank || s_m == M_MOUSEATK)
		return;
	tms34010_screen_t *scr = &tms34010_screen;
	const int w = scr->max_x - scr->min_x + 1, h = scr->max_y - scr->min_y + 1;
	const int frame = scr->width * scr->height;
	for (int p = 0; p < 2; p++) {
		if (s_gunx_port[p] < 0)
			continue;
		int gx = (int)(rbx_port_read(s_gunx_port[p]) & 0xff), gy = (int)(rbx_port_read(s_guny_port[p]) & 0xff);
		int x = ((gx * w) >> 8) + scr->min_x + s_beamxadd;
		int y = ((gy * h) >> 8) + scr->min_y + s_beamyadd;
		// (time_until_pos: the line modulo the screen's, later in this frame)
		int ys = ((y % scr->height) + scr->height) % scr->height;
		int yc = (((y + 1) % scr->height) + scr->height) % scr->height;
		int ds = ys * scr->width + x, dc = yc * scr->width + x;
		S.gun_set[p] = ds < frame ? ds : -1;
		S.gun_clr[p] = dc < frame ? dc : -1;
	}
}

// ---- machine ----
static void ti_exit(void);
static void ti_reset(void);

static int ti_supported(const char *m)
{
	return !strcmp(m, "tickee") || !strcmp(m, "ghoshunt") || !strcmp(m, "mouseatk") || !strcmp(m, "rapidfir") ||
	       !strcmp(m, "maletmad");
}

static void nv_save(void)
{
	if (s_nv_path[0] && s_nvram)
		rbx_file_put_now(s_nv_path, s_nvram, s_nv_bytes * 2);
}

static int ti_init(const rbx_game *g)
{
	rbx_cheat_prefer("tms34010");
	const char *m = g->machine;
	memset(&S, 0, sizeof(S));
	s_m = !strcmp(m, "tickee") ? M_TICKEE : !strcmp(m, "ghoshunt") ? M_GHOSHUNT : !strcmp(m, "mouseatk") ? M_MOUSEATK :
	      !strcmp(m, "rapidfir") ? M_RAPIDFIR : M_MALETMAD;
	const int rf = s_m >= M_RAPIDFIR;
	s_clock = rf ? 50000000 : 40000000;
	s_dot = rf ? 18000000 / 2 : 14318181 / 2;
	s_beamxadd = s_m == M_TICKEE || s_m == M_GHOSHUNT ? 50 : 0;
	s_beamyadd = rf ? -5 : 0;
	s_vram_words = rf ? 0x80000 : 0x40000;
	s_nv_bytes = rf ? 0x800 : 0x400;   // (words: 0x4000 / 0x8000 bits)
	s_nticket = s_m == M_RAPIDFIR ? 0 : s_m == M_MALETMAD ? 1 : 2;
	s_ticket_period = (s_m <= M_MOUSEATK || s_m == M_MALETMAD) ? s_dot / 10 : 0;   // 100 ms
	s_nv_path[0] = 0;

	s_vram = (uint16_t *)calloc(s_vram_words, 2);
	s_nvram = (uint16_t *)malloc(s_nv_bytes * 2);
	s_fb = (uint16_t *)calloc(512 * 320, 2);
	if (!s_vram || !s_nvram || !s_fb) {
		rbx_fail("%s: out of memory", g->set);
		ti_exit();
		return -1;
	}
	memset(s_nvram, 0xff, s_nv_bytes * 2);   // (DEFAULT_ALL_1)
	s_rom = (uint16_t *)rbx_region("user1", &s_rom_size);
	if (!s_rom || s_rom_size < (rf ? 0x400000u : 0x200000u)) {
		ti_exit();
		return -1;
	}
	s_oki_rom = NULL;
	s_oki_size = 0;
	if (s_m >= M_MOUSEATK) {
		s_oki_rom = rbx_region("oki", &s_oki_size);
		if (!s_oki_rom) {
			ti_exit();
			return -1;
		}
	}

	static const char *const tags[6] = { "DSW", "IN0", "IN1", "IN2", "DSW0", "DSW1" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(tags[i]);
	for (int p = 0; p < 2; p++) {
		char t[8];
		snprintf(t, sizeof(t), "GUNX%d", p + 1);
		s_gunx_port[p] = rbx_port_find(t);
		snprintf(t, sizeof(t), "GUNY%d", p + 1);
		s_guny_port[p] = rbx_port_find(t);
		if (s_gunx_port[p] < 0 || s_guny_port[p] < 0 || (s_m == M_MALETMAD && p == 1))
			s_gunx_port[p] = s_guny_port[p] = -1;
	}

	// sound
	uint32_t rate;
	if (!rf) {
		const uint32_t ayclk = s_m == M_MOUSEATK ? 1000000 : 14318181 / 8;
		const int div = s_m == M_MOUSEATK ? 2 : 4;
		for (int i = 0; i < (s_m == M_MOUSEATK ? 1 : 2); i++)
			ay8910_init(&s_ay[i], AY8910_TYPE_YM2149, ayclk, AY8910_LEGACY_OUTPUT, AY_GAIN, div, 0);
		s_ay[0].port_a_read = ay0_a;
		s_ay[0].port_b_read = ay0_b;
		s_ay[1].port_a_read = ay1_a;
		s_ay[1].port_b_read = ay1_b;
		if (s_m == M_MOUSEATK)
			oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 256);
		rate = ay8910_rate(&s_ay[0]);
	} else {
		rbx_ym_config yc;   // YM2151 0.75 (both outputs, mono)
		memset(&yc, 0, sizeof(yc));
		yc.type = RBX_YM2151;
		yc.clock = 3579545;
		yc.gain[0] = yc.gain[1] = 192;
		if (rbx_ym_init(0, &yc)) {
			rbx_fail("%s: out of memory", g->set);
			ti_exit();
			return -1;
		}
		oki_init(&s_oki, 8000000 / 8, 1, s_oki_rom, s_oki_size, 128);
		rate = rbx_ym_rate(0);
	}
	s_mix_cap = (int)(rate / 40) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix) {
		rbx_fail("%s: out of memory", g->set);
		ti_exit();
		return -1;
	}

	tms34010_config tc;
	memset(&tc, 0, sizeof(tc));
	tc.clock = s_clock;
	tc.pixclock = s_dot;
	tc.pixperclock = 1;
	if (rf) { tc.htotal = 556; tc.hbend = 0; tc.hbstart = 384; tc.vtotal = 293; tc.vbend = 0; tc.vbstart = 240; }
	else { tc.htotal = 444; tc.hbend = 0; tc.hbstart = 320; tc.vtotal = 233; tc.vbend = 0; tc.vbstart = 200; }
	tc.read = bus_read;
	tc.write = bus_write;
	tc.pure_read = ti_pure_read;
	if (rf) {
		tc.to_shiftreg = rf_to_shiftreg;
		tc.from_shiftreg = rf_from_shiftreg;
	}
	tc.scanline = scanline_update;
	tc.black_pen = 256;
	tc.bitmap = s_fb;
	tc.pitch = 512;
	tms34010_init(&tc);
	tms34010_map(0x00000000, rf ? 0x007fffff : 0x003fffff, s_vram, s_vram);
	if (rf) {
		tms34010_map(0x02000000, 0x027fffff, s_vram, NULL);   // (rapidfir_transparent_r; the writes masked)
		tms34010_map(0xfe000000, 0xffffffff, s_rom, NULL);
		tms34010_code_rom(0xfe000000, 0xffffffff);
	} else {
		tms34010_map(0x02000000, 0x02ffffff, s_rom, NULL);
		tms34010_map(0xff000000, 0xffffffff, s_rom, NULL);
		tms34010_code_rom(0xff000000, 0xffffffff);
	}

	if (rbx_audio_setup(rate) || rbx_video_setup(512, 320, 257)) {
		ti_exit();
		return -1;
	}
	{
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(s_nvram, 2, s_nv_bytes, f) != s_nv_bytes)
					memset(s_nvram, 0xff, s_nv_bytes * 2);
				fclose(f);
			}
		}
	}
	ti_reset();
	return 0;
}

static void ti_exit(void)
{
	nv_save();
	if (s_m >= M_RAPIDFIR)
		rbx_ym_exit(0);
	free(s_vram); s_vram = NULL;
	free(s_nvram); s_nvram = NULL;
	free(s_fb); s_fb = NULL;
	free(s_mix); s_mix = NULL;
	s_mix_cap = 0;
	tms34010_release();
	s_nv_path[0] = 0;
}

static void ti_reset(void)
{
	S.palette_blank = 0;
	S.gunx[0] = S.gunx[1] = 0;
	tlc_reset();
	S.tlc_readindex = S.tlc_writeindex = 0;
	S.tk_power[0] = S.tk_power[1] = S.tk_status[0] = S.tk_status[1] = 0;
	S.gun_set[0] = S.gun_set[1] = S.gun_clr[0] = S.gun_clr[1] = -1;
	S.ticks = S.cyc_frac = S.cyc_target = S.frame_tick0 = 0;
	S.snd_frac = S.snd_frac2 = 0;
	S.oki_cur = 0;
	tms34010_reset();
	if (s_m != M_RAPIDFIR && s_m != M_MALETMAD) {
		ay8910_reset(&s_ay[0]);
		if (s_m != M_MOUSEATK)
			ay8910_reset(&s_ay[1]);
	} else
		rbx_ym_reset(0);
	if (s_m >= M_MOUSEATK) {
		oki_reset(&s_oki);
		oki_set_bank(0);
	}
	memset(s_fb, 0, 512 * 320 * 2);
}

// run the TMS34010 up to pixel tick t
static void run_to(uint64_t t)
{
	uint64_t const cpu = s_clock / 8;
	// (cycles = ticks * cpu / dot, kept exact with the remainder)
	uint64_t target = t * cpu / s_dot;
	while (tms34010_total_cycles() < target)
		tms34010_execute((int)(target - tms34010_total_cycles()));
}

static void ti_frame(void)
{
	tms34010_screen_t *scr = &tms34010_screen;
	do {
		const int vpos = scr->vpos;
		if (vpos == 0) {
			S.frame_tick0 = S.ticks;
			if (s_m != M_MOUSEATK)
				gun_setup();
		}
		int len = tms34010_line_start();
		const uint64_t l0 = S.ticks;
		const int d0 = vpos * scr->width;
		// the gun timers inside this line, in time order
		for (;;) {
			int best = -1, kind = 0, which = 0;
			for (int p = 0; p < 2; p++) {
				if (S.gun_set[p] >= d0 && S.gun_set[p] < d0 + len && (best < 0 || S.gun_set[p] < best)) {
					best = S.gun_set[p]; kind = 0; which = p;
				}
				if (S.gun_clr[p] >= d0 && S.gun_clr[p] < d0 + len && (best < 0 || S.gun_clr[p] < best)) {
					best = S.gun_clr[p]; kind = 1; which = p;
				}
			}
			if (best < 0)
				break;
			run_to(l0 + (uint64_t)(best - d0));
			if (kind == 0) {
				S.gun_set[which] = -1;
				S.gunx[which] = (uint8_t)((best - d0) / 2 - 58);   // (screen hpos / 2 - 58)
				tms34010_set_irq(which, 1);
			} else {
				S.gun_clr[which] = -1;
				tms34010_set_irq(which, 0);
			}
		}
		S.ticks += (uint64_t)len;
		run_to(S.ticks);
		sound_run(S.ticks);
	} while (!tms34010_line_end());
	(void)S.frame_tick0;
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)s_dot * 1000u / ((uint64_t)scr->width * (uint64_t)scr->height));

	rbx_video_wait_idle();
	int w = scr->max_x - scr->min_x + 1, h = scr->max_y - scr->min_y + 1;
	if (w > 512) w = 512;
	if (h > 320) h = 320;
	if (w < 1) w = 1;
	if (h < 1) h = 1;
	rbx_video.width = w;
	rbx_video.height = h;
	for (int y = 0; y < h; y++)
		memcpy(rbx_video.bitmap + (size_t)y * rbx_video.pitch, s_fb + (size_t)y * 512, (size_t)w * 2);
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = tlc_pen(i);
	rbx_video.palette[256] = 0;
	rbx_video.palette_used = 257;
	rbx_video_frame_done();
}

static int ti_state(void *ctx, int load)
{
	if (rbx_state_io(ctx, "tiS", &S, sizeof(S)) || rbx_state_io(ctx, "tivram", s_vram, s_vram_words * 2) ||
		rbx_state_io(ctx, "tinv", s_nvram, s_nv_bytes * 2) || tms34010_state(ctx, load))
		return -1;
	if (s_m >= M_RAPIDFIR) {
		if (rbx_ym_state(0, ctx, load))
			return -1;
	} else {
		for (int i = 0; i < (s_m == M_MOUSEATK ? 1 : 2); i++)
			if (rbx_state_io(ctx, i ? "tiay1" : "tiay0", &s_ay[i], ay8910_state_size()))
				return -1;
	}
	if (s_m >= M_MOUSEATK) {
		if (rbx_state_io(ctx, "tioki", s_oki.v, sizeof(s_oki.v) + sizeof(int)))
			return -1;
		if (load)
			oki_set_bank(S.oki_bank);
	}
	return 0;
}
static int ti_save(void *ctx) { return ti_state(ctx, 0); }
static int ti_load(void *ctx) { return ti_state(ctx, 1); }

const rbx_driver rbx_drv_tickee = { "Raster Elite Tickee Tickats", ti_init, ti_exit, ti_reset, ti_frame, ti_save, ti_load,
                                    ti_supported, NULL, NULL };
