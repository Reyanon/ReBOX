/*  Jaleco driving games: Big Run, Cisco Heat, F1 Grand Prix Star, F-1 Grand Prix Star II. Ported from MAME 0.289
    src/mame/jaleco/cischeat.cpp and jaleco_road.cpp (BSD-3-Clause, copyright-holders: Luca Elia); the tilemaps are the
    Mega System 1 chip (../video/ms1_tmap.c), the sprites the zoom sprite generator (../video/jaleco_zoomspr.c), the
    sound CPU's ROM behind a Mega System 1 gate array (../machine/ms1_gatearray.c) on Big Run and Cisco Heat.
    A main 68000, two road 68000s (each drawing a road layer of 256 lines from its RAM: one ROM line of 1024 pixels a
    screen line, scrolled; F1 GP Star's zoomed), a sound 68000 (YM2151, two OKIs with banked samples) and on F-1 GP Star II
    an I/O 68000. The screen is drawn after the vblank (MAME VIDEO_UPDATE_AFTER_VBLANK, 2500 us after it begins) from the
    RAM as it is then; the main CPU's interrupts alternate by frame (MAME bigrun_scanline).
    The sound 68000 with its chips is cischeat_snd.c (on a worker, the same results).
    Not emulated: wildplt (MAME: not working).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../cpu/m68k_multi.h"
#include "../../cpu/m68k_spin.h"
#include "../video/ms1_tmap.h"
#include "../video/jaleco_zoomspr.h"
#include "../machine/ms1_gatearray.h"
#include "cischeat.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_Y0 16

// (shared with the sound side, cischeat.h)
struct cischeat_state *cis_bp;
int cis_kind, cis_ga, cis_ncpu;
uint8_t *cis_srom;
uint32_t cis_srom_size;
#define s_bp cis_bp
#define s_kind cis_kind
#define s_ga cis_ga
#define s_ncpu cis_ncpu
#define s_srom cis_srom
#define s_srom_size cis_srom_size

static int s_vis_y1, s_vis_h, s_vbl_line, s_upd_line;
static uint32_t s_cpu_clock;
static uint8_t *s_rom, *s_user1, *s_road_rom[2], *s_iorom;
static uint32_t s_rom_size, s_user1_size, s_road_rom_size[2], s_iorom_size;
static ms1_tmap_t s_tm[3];
static jzspr_t s_spr;
static const uint8_t *s_road_gfx[2];
static uint32_t s_road_n[2];
static uint16_t s_road_cbase[2];
static uint32_t s_npal;   // palette entries (the shadows after them)
static int s_port_in[7], s_port_pedal;
static m68k_spin_t s_spin[5];   // (each CPU's polling loops skipped within its slices: m68k_spin, the same cycles and state)
static int s_snd_held;          // the sound CPU's reset line as the main CPU last set it
// the emulation thread's activities (rbx_prof: the Vita's sampler, the harness's RBX_PROF; "sndcpu": the sound
// side's kicks and the waits for it)
enum { CS_PA_MAIN = RBX_PA_DRV, CS_PA_ROAD1, CS_PA_ROAD2, CS_PA_SNDCPU, CS_PA_IOCPU, CS_PA_SNAP, CS_PA_END };
static const char *const s_pa_names[] = { "main", "road1", "road2", "sndcpu", "iocpu", "snap" };
static const uint8_t s_pa_cpu[5] = { CS_PA_MAIN, CS_PA_ROAD1, CS_PA_ROAD2, CS_PA_SNDCPU, CS_PA_IOCPU };
#define b (*s_bp)

// what the drawing reads (MAME draws the RAM as it is at the vblank's end)
static struct {
	uint16_t scrollram[3][0x4000 / 2];
	uint16_t pal[0x8000 / 2];
	uint16_t spr[0x1000 / 2];
	uint16_t road[2][0x800 / 2];
	uint16_t scrollx[3], scrolly[3], scroll_flag[3];
} *s_snap;
static uint16_t *s_pal_prev;   // (the palette converted last: entries that changed are converted again)
static int s_pal_full;

static inline uint16_t combine(uint16_t old, uint16_t d, uint16_t mask) { return (uint16_t)((old & ~mask) | (d & mask)); }
static uint16_t port16(int p) { return p >= 0 ? (uint16_t)rbx_port_read(p) : 0xffff; }

// ---- reset lines ----
static void cpu_reset_line(int c, int state)
{
	if (c >= s_ncpu)
		return;
	if (c == C_SOUND) {   // (on the sound side, in this slice's order; here what switching back to this CPU did)
		cis_snd_event(CIS_EV_RESET, (uint16_t)(state != 0));
		if (state)
			s_snd_held = 1;
		else if (s_snd_held) {
			m68k_bus_update_irq();
			s_snd_held = 0;
		}
		return;
	}
	if (state)
		b.held[c] = 1;
	else if (b.held[c]) {   // (released: the CPU is reset and runs; its pending interrupts kept, as MAME's input lines)
		const int prev = m68k_multi_current();
		m68k_multi_switch(c);
		const uint32_t pend = m68k_bus_irq_pending();
		m68k_bus_irq_reset();
		m68k_pulse_reset();
		m68k_bus_set_irq_pending(pend);
		m68k_multi_switch(prev);
		b.held[c] = 0;
	}
}

// (the sound CPU's answer, as the sound side left it at the slices before this one)
static uint16_t latch1_r(void)
{
	cis_snd_answer_read();
	return b.latch[1];
}
static void latch0_w(uint16_t d)
{
	b.latch[0] = d;   // (kept for the state; the sound side's copy changes in its part of this slice)
	cis_snd_event(CIS_EV_LATCH, d);
}

// ---- the main CPU ----
static uint16_t scroll_r(int t, int off)
{
	switch (off) {
	case 0: return b.scrollx[t];
	case 1: return b.scrolly[t];
	case 2: return b.scroll_flag[t];
	default: return 0xffff;
	}
}
static void scroll_w(int t, int off, uint16_t d, uint16_t mask)
{
	uint16_t *r = off == 0 ? &b.scrollx[t] : off == 1 ? &b.scrolly[t] : off == 2 ? &b.scroll_flag[t] : NULL;
	if (r)
		*r = combine(*r, d, mask);
}

static uint16_t ip_select_r(void)
{
	switch (b.ip_select & 3) {
	case 0: return port16(s_port_in[6]) & 0xff;   // the wheel (its 8 bits, MAME's read)
	case 3: return s_kind == K_BIGRUN ? port16(s_port_pedal) & 0xff : 0xffff;
	default: return 0xffff;
	}
}

static uint16_t main_r16(uint32_t a)
{
	a &= 0xfffffe;
	if (a >= 0x082000 && a < 0x082006) return scroll_r(0, (int)((a - 0x082000) >> 1));
	if (a >= 0x082008 && a < 0x08200e) return scroll_r(1, (int)((a - 0x082008) >> 1));
	if (a >= 0x082100 && a < 0x082106) return scroll_r(2, (int)((a - 0x082100) >> 1));
	switch (s_kind) {
	case K_BIGRUN: case K_CISCHEAT:
		switch (a) {
		case 0x080000: return port16(s_port_in[1]);
		case 0x080002: return port16(s_port_in[2]);
		case 0x080004: return port16(s_port_in[3]);
		case 0x080006: return port16(s_port_in[4]);
		case 0x080008: return s_kind == K_BIGRUN ? latch1_r() : 0;
		case 0x080010: return ip_select_r();
		case 0x082200: return port16(s_port_in[5]);
		case 0x082300: return s_kind == K_CISCHEAT ? latch1_r() : 0;
		}
		return 0;
	default:   // F1 GP Star (II)
		switch (a) {
		case 0x080000: return port16(s_port_in[1]);
		case 0x080004: return port16(s_port_in[2]);
		case 0x080006: return port16(s_port_in[3]);
		case 0x080008: return latch1_r();
		case 0x08000c: return port16(s_port_in[4]);
		case 0x080010: return (uint16_t)((port16(s_port_pedal) & 0xff) | ((port16(s_port_in[5]) & 0xff) << 8));
		case 0x080018: return s_kind == K_F1GPSTR2 ? (uint16_t)((b.ioready & 1) ? 0xff : 0xf0) : 0;
		}
		return 0;
	}
}

static void main_w16m(uint32_t a, uint16_t d, uint16_t mask)
{
	a &= 0xfffffe;
	if (a >= 0x082000 && a < 0x082006) { scroll_w(0, (int)((a - 0x082000) >> 1), d, mask); return; }
	if (a >= 0x082008 && a < 0x08200e) { scroll_w(1, (int)((a - 0x082008) >> 1), d, mask); return; }
	if (a >= 0x082100 && a < 0x082106) { scroll_w(2, (int)((a - 0x082100) >> 1), d, mask); return; }
	switch (s_kind) {
	case K_BIGRUN: case K_CISCHEAT:
		switch (a) {
		case 0x080004: if (mask & 0xff) b.motor = (uint8_t)d; break;
		case 0x08000a: latch0_w(d); break;
		case 0x080010: b.ip_select = d; break;
		case 0x080012: if (s_kind == K_BIGRUN) b.ip_select = (int32_t)d + 1; break;
		case 0x082300:   // cischeat_soundlatch_w
			if (s_kind == K_CISCHEAT) {
				latch0_w(d);
				cis_snd_event(CIS_EV_IRQ4, 0);
			}
			break;
		case 0x082308:   // cischeat_comms_w
			cpu_reset_line(C_ROAD1, (d >> 1) & 1);
			cpu_reset_line(C_ROAD2, (d >> 1) & 1);
			cpu_reset_line(C_SOUND, d & 1);
			break;
		}
		return;
	default:
		switch (a) {
		case 0x080000:   // f1gpstr2_io_w
			if (s_kind == K_F1GPSTR2 && (mask & 0xff)) {
				if ((b.io_value & 4) && !(d & 4))
					m68k_multi_hold_irq(C_IO, 4);
				if ((b.io_value & 2) && !(d & 2))
					m68k_multi_hold_irq(C_IO, 2);
				b.io_value = (uint8_t)d;
			}
			break;
		case 0x080008: latch0_w(d); break;
		case 0x080018: cis_snd_event(CIS_EV_IRQ4, 0); break;   // f1gpstar_soundint_w
		case 0x082308:   // f1gpstar_comms_w
			cpu_reset_line(C_ROAD1, d & 1);
			cpu_reset_line(C_ROAD2, (d >> 1) & 1);
			cpu_reset_line(C_SOUND, (d >> 2) & 1);
			break;
		}
		return;
	}
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a & ~1u);
	return (a & 1) ? (uint8_t)w : (uint8_t)(w >> 8);
}
static uint16_t main_r16h(uint32_t a) { return main_r16(a & ~1u); }
static void main_w8(uint32_t a, uint8_t v) { main_w16m(a & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00); }
static void main_w16(uint32_t a, uint16_t v) { main_w16m(a & ~1u, v, 0xffff); }

// ---- the I/O CPU (F-1 GP Star II) ----
static uint16_t io_r16(uint32_t a) { (void)a; return 0; }
static uint8_t io_r8(uint32_t a) { (void)a; return 0; }
static void io_w16(uint32_t a, uint16_t v)
{
	if ((a & 0xfffffe) == 0x100000)
		b.ioready = v;
}
static void io_w8(uint32_t a, uint8_t v)
{
	if ((a & 0xfffffe) == 0x100000)
		b.ioready = combine(b.ioready, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
}

static uint16_t null_r16(uint32_t a) { (void)a; return 0; }
static uint8_t null_r8(uint32_t a) { (void)a; return 0; }
static void null_w16(uint32_t a, uint16_t v) { (void)a; (void)v; }
static void null_w8(uint32_t a, uint8_t v) { (void)a; (void)v; }

static void map_rom(uint32_t start, uint32_t end, uint8_t *rom, uint32_t size)
{
	if (rom && size)
		m68k_bus_map(start, end, rom, size, 1, 0);
}

static void map_cpus(void)
{
	const int big = s_kind == K_BIGRUN, f1 = s_kind >= K_F1GPSTAR;
	// main
	m68k_bus_reset_map();
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16h;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	map_rom(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000);
	if (big) {
		m68k_bus_map(0x084000, 0x0847ff, b.link, 0x800, 1, 1);
		m68k_bus_map(0x088000, 0x08bfff, b.share[1], 0x4000, 1, 1);
		m68k_bus_map(0x08c000, 0x08ffff, b.share[0], 0x4000, 1, 1);
		m68k_bus_map(0x090000, 0x093fff, b.scrollram[0], 0x4000, 1, 1);
		m68k_bus_map(0x094000, 0x097fff, b.scrollram[1], 0x4000, 1, 1);
		m68k_bus_map(0x098000, 0x09bfff, b.scrollram[2], 0x4000, 1, 1);
		m68k_bus_map(0x09c000, 0x09ffff, b.pal, 0x4000, 1, 1);
		map_rom(0x100000, 0x13ffff, s_user1, s_user1_size);
	} else {
		if (s_kind == K_F1GPSTAR)
			m68k_bus_map(0x088000, 0x0883ff, b.link, 0x400, 1, 1);
		else
			m68k_bus_map(0x088000, 0x0887ff, b.link, 0x800, 1, 1);
		if (s_kind == K_F1GPSTR2)
			m68k_bus_map(0x081000, 0x081fff, b.ioshare, 0x1000, 1, 1);
		m68k_bus_map(0x090000, 0x097fff, b.share[1], 0x8000, 1, 1);
		m68k_bus_map(0x098000, 0x09ffff, b.share[0], 0x8000, 1, 1);
		m68k_bus_map(0x0a0000, 0x0a7fff, b.scrollram[0], 0x8000, 1, 1);
		m68k_bus_map(0x0a8000, 0x0affff, b.scrollram[1], 0x8000, 1, 1);
		m68k_bus_map(0x0b0000, 0x0b7fff, b.scrollram[2], 0x8000, 1, 1);
		m68k_bus_map(0x0b8000, 0x0bffff, b.pal, 0x8000, 1, 1);
		map_rom(0x100000, 0x17ffff, s_user1, s_user1_size);
	}
	m68k_bus_map(0x0f0000, 0x0fffff, b.ram, 0x10000, 1, 1);
	m68k_multi_capture(C_MAIN);
	// the road CPUs
	for (int r = 0; r < 2; r++) {
		m68k_bus_reset_map();
		m68k_bus.read8 = null_r8;
		m68k_bus.read16 = null_r16;
		m68k_bus.write8 = null_w8;
		m68k_bus.write16 = null_w16;
		map_rom(0x000000, 0x03ffff, s_road_rom[r], s_road_rom_size[r] < 0x40000 ? s_road_rom_size[r] : 0x40000);
		if (f1) {
			m68k_bus_map(0x080000, 0x087fff, b.share[r], 0x8000, 1, 1);
			m68k_bus_map(0x100000, 0x1007ff, b.roadram[r], 0x800, 1, 1);
			m68k_bus_map(0x180000, 0x183fff, b.rram[r], 0x4000, 1, 1);
		} else {
			m68k_bus_map(0x040000, big ? 0x043fff : 0x047fff, b.share[r], big ? 0x4000 : 0x8000, 1, 1);
			m68k_bus_map(0x080000, 0x0807ff, b.roadram[r], 0x800, 1, 1);
			m68k_bus_map(0x0c0000, 0x0c3fff, b.rram[r], 0x4000, 1, 1);
			if (!big && s_road_rom_size[r] > 0x40000)
				map_rom(0x200000, 0x23ffff, s_road_rom[r] + 0x40000, s_road_rom_size[r] - 0x40000);
		}
		m68k_multi_capture(C_ROAD1 + r);
	}
	// the sound CPU's slot: it runs on the sound side (cis_snd_map); here its ROM only, for m68k_multi_reset's reset of
	// the slot (its vectors), whose context the sound side then takes
	m68k_bus_reset_map();
	m68k_bus.read8 = null_r8;
	m68k_bus.read16 = null_r16;
	m68k_bus.write8 = null_w8;
	m68k_bus.write16 = null_w16;
	map_rom(0x000000, 0x03ffff, s_srom, s_srom_size);
	m68k_multi_capture(C_SOUND);
	if (s_ncpu > C_IO) {
		m68k_bus_reset_map();
		m68k_bus.read8 = io_r8;
		m68k_bus.read16 = io_r16;
		m68k_bus.write8 = io_w8;
		m68k_bus.write16 = io_w16;
		map_rom(0x000000, 0x07ffff, s_iorom, s_iorom_size);
		m68k_bus_map(0x080000, 0x080fff, b.ioshare, 0x1000, 1, 1);
		m68k_bus_map(0x180000, 0x183fff, b.ioram, 0x4000, 1, 1);
		m68k_multi_capture(C_IO);
	}
	m68k_multi_finish();
}

// ---- video ----
static inline int pal5(int v) { return (v << 3) | (v >> 2); }

static void palette_update(void)
{
	const uint16_t *pal = s_snap->pal;
	uint32_t *out = rbx_video.palette;
	for (uint32_t i = 0; i < s_npal; i++) {
		const uint16_t v = pal[i];
		if (!s_pal_full && s_pal_prev[i] == v)
			continue;
		s_pal_prev[i] = v;
		// RRRRGGGGBBBBRGBx
		const int r = pal5(((v >> 11) & 0x1e) | ((v >> 3) & 1));
		const int g = pal5(((v >> 7) & 0x1e) | ((v >> 2) & 1));
		const int bl = pal5(((v >> 3) & 0x1e) | ((v >> 1) & 1));
		out[i] = (uint32_t)(r << 16 | g << 8 | bl);
		// the shadow half (MAME PALETTE_DEFAULT_SHADOW_FACTOR 0.6, truncated)
		const int sr = (int)((float)r * 0.6f), sg = (int)((float)g * 0.6f), sb = (int)((float)bl * 0.6f);
		out[i + s_npal] = (uint32_t)(sr << 16 | sg << 8 | sb);
	}
	s_pal_full = 0;
}

static inline uint16_t *row_of(int y) { return rbx_video.bitmap + (y - VIS_Y0) * rbx_video.pitch; }

// the frame is drawn in bands of lines (each the whole layer order over its lines), by the render thread and the
// threads that help it (render_help)
#define BANDS 8
static jzspr_list s_sprl;   // the frame's sprites, decoded before the bands

static void tmap_draw(int t, int y0, int y1)
{
	for (int y = y0; y <= y1; y++)
		ms1_tmap_draw(&s_tm[t], s_snap->scrollram[t], s_snap->scrollx[t], s_snap->scrolly[t], s_snap->scroll_flag[t], 0, y,
		              row_of(y));
}

// one road element (64 x 1 pixels) at destx, line y, as MAME gfx zoom_transpen / zoom_opaque: its scaled width and
// source step (16.16) given
static void road_elem(int r, uint32_t code, uint32_t color, int destx, int y, uint32_t dstwidth, int32_t dx, int trans)
{
	int32_t destendx = destx + (int32_t)dstwidth - 1;
	if (destx > 255 || destendx < 0)
		return;
	int32_t srcx = 0;
	if (destx < 0) {
		srcx = (0 - destx) * dx;
		destx = 0;
	}
	if (destendx > 255)
		destendx = 255;
	const uint8_t *g = s_road_gfx[r] + rbx_wrap(code, s_road_n[r]) * 32;
	const uint16_t cb = (uint16_t)(s_road_cbase[r] + 16 * (color % 64));
	uint16_t *d = row_of(y);
	for (int32_t x = destx; x <= destendx; x++, srcx += dx) {
		const int px = srcx >> 16;
		const uint8_t v = g[px >> 1];
		const int pen = (px & 1) ? (v & 15) : (v >> 4);
		if (!trans || pen != 15)
			d[x] = (uint16_t)(cb + pen);
	}
}

// jaleco_road_device::draw (Big Run, Cisco Heat): a line is 16 elements of 64 pixels at scale 1 (1024 pixels, wrapping),
// scrolled, drawn as MAME's elements one after another
static void road_draw(int r, int priority1, int priority2, int trans, int y0, int y1)
{
	if (!s_road_n[r])
		return;
	int minp = priority1 < priority2 ? priority1 : priority2, maxp = priority1 < priority2 ? priority2 : priority1;
	minp &= 7;
	maxp &= 7;
	const uint16_t *ram = s_snap->road[r];
	const uint8_t *gfx = s_road_gfx[r];
	const uint32_t n = s_road_n[r];
	for (int sy = y0; sy <= y1; sy++) {
		const uint16_t attr = ram[sy * 4 + 2];
		const int prival = (attr & 0x700) >> 8;
		if (prival < minp || prival > maxp)
			continue;
		const uint32_t code = (uint32_t)ram[sy * 4 + 0] << 4;
		const uint16_t cb = (uint16_t)(s_road_cbase[r] + 16 * (attr % 64));
		uint16_t *d = row_of(sy);
		int sp = ram[sy * 4 + 1] & 1023;   // (the source pixel at screen x)
		for (int x = 0; x < 256;) {
			const int off = sp & 63;
			int cnt = 64 - off;
			if (cnt > 256 - x)
				cnt = 256 - x;
			const uint8_t *g = gfx + rbx_wrap(code + (uint32_t)(sp >> 6), n) * 32;
			uint16_t *o = d + x;
			x += cnt;
			sp = (sp + cnt) & 1023;
			int px = off, k = 0;
			if (px & 1) {   // (a low nibble first)
				const int pen = g[px >> 1] & 15;
				if (!trans || pen != 15)
					o[0] = (uint16_t)(cb + pen);
				px++;
				k++;
			}
			for (; k + 1 < cnt; k += 2, px += 2) {
				const uint8_t v = g[px >> 1];
				if (trans && v == 0xff)
					continue;
				const int p0 = v >> 4, p1 = v & 15;
				if (!trans || p0 != 15)
					o[k] = (uint16_t)(cb + p0);
				if (!trans || p1 != 15)
					o[k + 1] = (uint16_t)(cb + p1);
			}
			if (k < cnt) {
				const int pen = g[px >> 1] >> 4;
				if (!trans || pen != 15)
					o[k] = (uint16_t)(cb + pen);
			}
		}
	}
}

// jaleco_zoom_road_device::draw (F1 GP Star)
static void zroad_draw(int r, int priority1, int priority2, int trans, int y0, int y1)
{
	if (!s_road_n[r])
		return;
	int minp = priority1 < priority2 ? priority1 : priority2, maxp = priority1 < priority2 ? priority2 : priority1;
	minp &= 7;
	maxp &= 7;
	const uint16_t *ram = s_snap->road[r];
	const int max_x = 255 << 16;
	for (int sy = y0; sy <= y1; sy++) {
		int xscroll = ram[sy * 4 + 0];
		const int prival = (xscroll & 0x7000) >> 12;
		if (prival < minp || prival > maxp)
			continue;
		const int xzoom = ram[sy * 4 + 1];
		const uint16_t attr = ram[sy * 4 + 2];
		uint32_t code = (uint32_t)ram[sy * 4 + 3] << 4;
		int xscale = (((xzoom & 0x3ff) + 1) << 17) / 0x400;
		const int xdim = xscale << 6;
		xscroll %= 2048;
		int xstart = (1024 - xscroll) * 65536;
		xstart -= (1024 * xscale) >> 1;
		xscale += (1 << 16) >> 6;
		// (the elements' scaled width and step: the line's scale)
		const uint32_t dstwidth = ((uint32_t)xscale * 64 + 0x8000) >> 16;
		if (dstwidth < 1)
			continue;
		const int32_t dx = (int32_t)((64u << 16) / dstwidth);
		for (int sx = xstart; sx <= max_x; sx += xdim) {
			road_elem(r, code++, attr >> 8, sx >> 16, sy, dstwidth, dx, trans);
			if ((code & 15) == 0)
				break;
		}
	}
}

static void spr_draw(int p1, int p2, int y0, int y1)
{
	jzspr_dest d;
	d.bmp = row_of(y0);
	d.pitch = rbx_video.pitch;
	d.clip_y0 = y0;
	d.clip_y1 = y1;
	jzspr_draw_list(&s_spr, &d, &s_sprl, p1, p2);
}

static void draw_band(int band)
{
	const int y0 = VIS_Y0 + s_vis_h * band / BANDS, y1 = VIS_Y0 + s_vis_h * (band + 1) / BANDS - 1;
	const uint16_t fill = s_kind == K_BIGRUN ? 0x1000 : 0;
	for (int y = y0; y <= y1; y++) {
		uint16_t *d = row_of(y);
		for (int x = 0; x < 256; x++)
			d[x] = fill;
	}
	switch (s_kind) {
	case K_BIGRUN:   // screen_update_bigrun
		for (int i = 7; i >= 4; i--) {
			road_draw(0, i, i, i != 7, y0, y1);
			road_draw(1, i, i, 1, y0, y1);
			spr_draw(i + 1, i, y0, y1);
		}
		tmap_draw(0, y0, y1);
		tmap_draw(1, y0, y1);
		for (int i = 3; i >= 0; i--) {
			road_draw(0, i, i, 1, y0, y1);
			road_draw(1, i, i, 1, y0, y1);
			spr_draw(i + 1, i, y0, y1);
		}
		tmap_draw(2, y0, y1);
		break;
	case K_CISCHEAT:   // screen_update_cischeat
		road_draw(0, 7, 5, 0, y0, y1);
		road_draw(1, 7, 5, 1, y0, y1);
		tmap_draw(0, y0, y1);
		tmap_draw(1, y0, y1);
		spr_draw(15, 3, y0, y1);
		road_draw(0, 4, 1, 1, y0, y1);
		road_draw(1, 4, 1, 1, y0, y1);
		spr_draw(2, 2, y0, y1);
		road_draw(0, 0, 0, 1, y0, y1);
		road_draw(1, 0, 0, 1, y0, y1);
		spr_draw(1, 0, y0, y1);
		tmap_draw(2, y0, y1);
		spr_draw(16, 16, y0, y1);   // (the map screen's: none, the colour code has no bit 7)
		break;
	default:   // screen_update_f1gpstar
		zroad_draw(1, 6, 7, 0, y0, y1);
		zroad_draw(0, 6, 7, 1, y0, y1);
		tmap_draw(0, y0, y1);
		tmap_draw(1, y0, y1);
		zroad_draw(1, 1, 5, 1, y0, y1);
		zroad_draw(0, 1, 5, 1, y0, y1);
		spr_draw(15, 2, y0, y1);
		zroad_draw(1, 0, 0, 1, y0, y1);
		zroad_draw(0, 0, 0, 1, y0, y1);
		spr_draw(1, 1, y0, y1);
		tmap_draw(2, y0, y1);
		spr_draw(0, 0, y0, y1);
		break;
	}
}

static int s_band_next, s_band_left, s_band_active, s_band_helpers;

static void cis_render(void)
{
	palette_update();
	jzspr_parse(&s_spr, s_snap->spr, 0x1000 / 2, &s_sprl);
	__atomic_store_n(&s_band_next, 0, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_left, BANDS, __ATOMIC_SEQ_CST);
	__atomic_store_n(&s_band_active, 1, __ATOMIC_SEQ_CST);
	for (;;) {
		const int bnd = __atomic_fetch_add(&s_band_next, 1, __ATOMIC_ACQ_REL);
		if (bnd >= BANDS)
			break;
		draw_band(bnd);
		__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
	}
	while (__atomic_load_n(&s_band_left, __ATOMIC_ACQUIRE) > 0)
		;
	__atomic_store_n(&s_band_active, 0, __ATOMIC_SEQ_CST);
	while (__atomic_load_n(&s_band_helpers, __ATOMIC_ACQUIRE) > 0)
		;
}

// bands of the frame being drawn (helper 1: the emulation thread waiting for the drawing, 2: the frontend's helper;
// 0x100: one band)
static int cis_render_help(int helper)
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
			draw_band(bnd);
			__atomic_sub_fetch(&s_band_left, 1, __ATOMIC_ACQ_REL);
			did = 1;
			if (one)
				break;
		}
	__atomic_sub_fetch(&s_band_helpers, 1, __ATOMIC_SEQ_CST);
	return did;
}

static void capture(void)
{
	rbx_prof_set(CS_PA_SNAP);   // (the render with it when it is not threaded)
	for (int t = 0; t < 3; t++)
		memcpy(s_snap->scrollram[t], b.scrollram[t], sizeof(s_snap->scrollram[t]));
	memcpy(s_snap->pal, b.pal, sizeof(s_snap->pal));
	memcpy(s_snap->spr, &b.ram[0x8000 / 2], sizeof(s_snap->spr));
	memcpy(s_snap->road, b.roadram, sizeof(s_snap->road));
	memcpy(s_snap->scrollx, b.scrollx, sizeof(b.scrollx));
	memcpy(s_snap->scrolly, b.scrolly, sizeof(b.scrolly));
	memcpy(s_snap->scroll_flag, b.scroll_flag, sizeof(b.scroll_flag));
	rbx_video_frame_done();
}

// ---- frame ----
// (m68k_spin_t.quiet: the handlers' words a polling loop may read within a slice. Nothing they read changes while one
// CPU runs its slice: the ports, the other CPUs' latches and flags (the sound CPU's answer: its slices before this one,
// cis_snd_sync). The road CPUs' and the I/O CPU's unmapped words read 0, the road CPUs' writes go nowhere)
static int quiet_rd(uint32_t a, int wr)
{
	switch (m68k_multi_current()) {
	case C_MAIN: return !wr;
	case C_ROAD1: case C_ROAD2: return 1;
	case C_IO: return !wr || (a & ~1u) != 0x100000;   // (its only write that does something: ioready)
	default: return 0;
	}
}

static void run_cpus(void)
{
	for (int c = 0; c < s_ncpu; c++) {
		if (c == C_SOUND)   // (the sound side's)
			continue;
		const uint32_t clk = c == C_IO ? 10000000 : s_cpu_clock;
		const int cyc = rbx_line_cycles(&b.frac[c], clk, FPS_MHZ, LINES * SLICES);
		if (b.held[c])
			continue;
		rbx_prof_set(s_pa_cpu[c]);
		m68k_multi_switch(c);
		m68k_spin_execute(&s_spin[c], cyc, 0);
	}
}

static void cis_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	for (int line = 0; line < LINES; line++) {
		// bigrun_scanline: the frame number's parity picks the interrupts
		if (b.fnum & 1) {
			if (line == 240)
				m68k_multi_hold_irq(C_MAIN, 1);
		} else {
			if (line == 240)
				m68k_multi_hold_irq(C_MAIN, 4);
			if (line == 0)
				m68k_multi_hold_irq(C_MAIN, 2);
		}
		if (line == s_vbl_line) {   // (the road CPUs' vblank interrupt)
			m68k_multi_hold_irq(C_ROAD1, 4);
			m68k_multi_hold_irq(C_ROAD2, 4);
		}
		for (int sl = 0; sl < SLICES; sl++) {
			run_cpus();
			if (line == s_upd_line && sl == 0) {   // the vblank's end: the screen drawn, the frame counted
				rbx_video_wait_idle();
				capture();
				if (b.runs)
					b.fnum++;
			}
			rbx_prof_set(CS_PA_SNDCPU);
			cis_snd_slice_done(sl);   // (the sound CPU's part of the slice, and of the line its chips)
		}
	}
	b.runs++;
	m68k_multi_switch(C_MAIN);
	rbx_prof_set(CS_PA_SNDCPU);
	cis_snd_frame_end();
}

static void cis_reset(void)
{
	rbx_video_wait_idle();
	cis_snd_sync();
	memset(&b, 0, sizeof(b));
	for (int t = 0; t < 3; t++)   // (ms1_tmap device_reset)
		for (int i = 0; i < 0x4000; i++)
			b.scrollram[t][i] = 0xffff;
	m68k_multi_reset();
	for (int c = 0; c < 5; c++)
		m68k_spin_clear(&s_spin[c]);
	cis_snd_reset();
	s_snd_held = 0;
	s_pal_full = 1;
}

static int kind_of(const char *machine)
{
	static const struct { const char *name; int kind; } k[] = {
		{ "bigrun_d65006", K_BIGRUN }, { "bigrun", K_BIGRUN }, { "cischeat", K_CISCHEAT }, { "f1gpstar", K_F1GPSTAR },
		{ "f1gpstr2", K_F1GPSTR2 },
	};
	for (size_t i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
		const size_t l = strlen(k[i].name);
		if (!strncmp(machine, k[i].name, l) && (machine[l] == ':' || !machine[l]))
			return k[i].kind;
	}
	return -1;
}

static int cis_supported(const char *machine) { return kind_of(machine) >= 0; }

static void cis_exit(void)
{
	rbx_video_wait_idle();
	cis_snd_exit();
	m68k_multi_exit();
	for (int c = 0; c < 5; c++)
		m68k_spin_free(&s_spin[c]);
	free(s_snap);
	s_snap = NULL;
	free(s_pal_prev);
	s_pal_prev = NULL;
	free(s_bp);
	s_bp = NULL;
}

// cischeat_untangle_sprites: the left and right halves of each 16x16 sprite's lines interleaved
static void untangle(uint8_t *src, uint32_t size)
{
	uint8_t sprite[16 * 8];
	for (uint32_t o = 0; o + 128 <= size; o += 128) {
		for (int i = 0; i < 16; i++) {
			memcpy(&sprite[i * 8 + 0], &src[o + i * 4 + 0], 4);
			memcpy(&sprite[i * 8 + 4], &src[o + i * 4 + 16 * 4], 4);
		}
		memcpy(src + o, sprite, 128);
	}
}

static int cis_init(const rbx_game *g)
{
	s_kind = kind_of(g->machine);
	if (s_kind < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	if (!s_bp && !(s_bp = (struct cischeat_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_ga = !strncmp(g->machine, "bigrun_d65006", 13) ? MS1_GA_D65006 : s_kind == K_CISCHEAT ? MS1_GA_GS88000 : MS1_GA_NONE;
	s_ncpu = s_kind == K_F1GPSTR2 ? 5 : 4;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_user1 = rbx_region("user1", &s_user1_size);
	s_road_rom[0] = rbx_region("road1cpu", &s_road_rom_size[0]);
	s_road_rom[1] = rbx_region("road2cpu", &s_road_rom_size[1]);
	s_srom = rbx_region("soundcpu", &s_srom_size);
	s_iorom = s_ncpu > C_IO ? rbx_region("iocpu", &s_iorom_size) : NULL;
	uint32_t sz[3], ssz, rsz[2];
	uint8_t *sg[3];
	sg[0] = rbx_region("scroll0", &sz[0]);
	sg[1] = rbx_region("scroll1", &sz[1]);
	sg[2] = rbx_region("scroll2", &sz[2]);
	uint8_t *spr = rbx_region("sprites", &ssz);
	uint8_t *rg0 = rbx_region("road0", &rsz[0]), *rg1 = rbx_region("road1", &rsz[1]);
	uint8_t *oki_rom[2];
	uint32_t oki_size[2];
	oki_rom[0] = rbx_region("oki1", &oki_size[0]);
	oki_rom[1] = rbx_region("oki2", &oki_size[1]);
	if (!s_rom || !s_user1 || !s_road_rom[0] || !s_road_rom[1] || !s_srom || (s_ncpu > C_IO && !s_iorom) || !sg[0] ||
	    !sg[1] || !sg[2] || !spr || !rg0 || !rg1 || !oki_rom[0] || !oki_rom[1]) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_bus_swap16(s_user1, s_user1_size);
	m68k_bus_swap16(s_road_rom[0], s_road_rom_size[0]);
	m68k_bus_swap16(s_road_rom[1], s_road_rom_size[1]);
	m68k_bus_swap16(s_srom, s_srom_size);
	if (s_iorom)
		m68k_bus_swap16(s_iorom, s_iorom_size);
	ms1_ga_decode((uint16_t *)s_srom, s_srom_size, s_ga);
	untangle(spr, ssz);
	// the chips' colours (machine configurations)
	static const uint16_t tcb[3][3] = { { 0x0e00 / 2, 0x1600 / 2, 0x3600 / 2 }, { 0x1c00 / 2, 0x2c00 / 2, 0x6c00 / 2 },
	                                    { 0x1e00 / 2, 0x2e00 / 2, 0x6e00 / 2 } };
	const int ck = s_kind == K_BIGRUN ? 0 : s_kind == K_CISCHEAT ? 1 : 2;
	for (int t = 0; t < 3; t++) {
		s_tm[t].gfx = sg[t];
		s_tm[t].n = sz[t] / 32;
		s_tm[t].colorbase = tcb[ck][t];
		s_tm[t].color_bits = s_kind == K_CISCHEAT ? 5 : 4;
		s_tm[t].f8 = 1;
	}
	s_npal = s_kind == K_BIGRUN ? 0x2000 : 0x4000;
	s_spr.gfx = spr;
	s_spr.n = ssz / 128;
	s_spr.colorbase = s_kind == K_BIGRUN ? 0x2800 / 2 : 0x5000 / 2;
	s_spr.colors = s_kind == K_BIGRUN ? 64 : 128;
	s_spr.shadow_add = (uint16_t)s_npal;
	s_spr.bigrun = s_kind == K_BIGRUN;
	s_road_gfx[0] = rg0;
	s_road_gfx[1] = rg1;
	s_road_n[0] = rsz[0] / 32;
	s_road_n[1] = rsz[1] / 32;
	s_road_cbase[0] = s_kind == K_BIGRUN ? 0x2000 / 2 : 0x3800 / 2;
	s_road_cbase[1] = s_kind == K_BIGRUN ? 0x1800 / 2 : 0x4800 / 2;
	s_cpu_clock = s_kind >= K_F1GPSTAR ? 12000000 : 10000000;
	s_vis_y1 = s_kind == K_CISCHEAT ? 256 - 16 - 8 - 1 : 256 - 16 - 1;
	s_vis_h = s_vis_y1 - VIS_Y0 + 1;
	s_vbl_line = s_vis_y1 + 1;
	// the screen update at the vblank's end: 2500 us (38.4 lines of 65.1 us) after it begins
	s_upd_line = (s_vbl_line + 38) - LINES;
	static const char *const tags[7] = { "IN0", "IN1", "IN2", "IN3", "IN4", "IN5", "IN6" };
	for (int i = 0; i < 7; i++)
		s_port_in[i] = rbx_port_find(tags[i]);
	s_port_pedal = rbx_port_find("PEDAL");
	s_snap = calloc(1, sizeof(*s_snap));
	s_pal_prev = (uint16_t *)calloc(0x4000, sizeof(uint16_t));
	if (cis_snd_init(oki_rom, oki_size) || !s_snap || !s_pal_prev || rbx_video_setup(256, s_vis_h, (int)s_npal * 2) ||
	    m68k_multi_init(s_ncpu)) {
		rbx_fail("%s: out of memory", g->set);
		cis_exit();
		return -1;
	}
	rbx_prof_name(RBX_PA_DRV, s_pa_names, CS_PA_END - RBX_PA_DRV);
	for (int c = 0; c < 5; c++)
		s_spin[c].quiet = quiet_rd;
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	map_cpus();
	cis_snd_map();
	cis_reset();
	return 0;
}

static int cis_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	cis_snd_state_pre(load);   // (the sound side caught up; a save: its CPU's context in its slot)
	int rc = 0;
	rc |= m68k_multi_state(ctx, load);
	rc |= rbx_state_io(ctx, "cischeat", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= cis_snd_state_chips(ctx, load);
	if (!rc && load) {
		cis_snd_state_post();
		s_snd_held = b.held[C_SOUND];
		s_pal_full = 1;
	}
	return rc ? -1 : 0;
}

static int cis_save(void *ctx) { return cis_state(ctx, 0); }
static int cis_load(void *ctx) { return cis_state(ctx, 1); }

const rbx_driver rbx_drv_cischeat = { "Jaleco Driving Games", cis_init, cis_exit, cis_reset, cis_frame, cis_save, cis_load,
                                      cis_supported, cis_render, cis_render_help };
