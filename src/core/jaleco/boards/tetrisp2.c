/*  Jaleco Tetris Plus 2 hardware: Tetris Plus 2, the Rock'n Tread series. Ported from MAME 0.289
    src/mame/jaleco/tetrisp2.cpp, tetrisp2_v.cpp, tetrisp2.h (BSD-3-Clause, copyright-holders: Luca Elia),
    ms32_sprite.cpp (BSD-3-Clause, copyright-holders: Luca Elia, David Haywood, Paul Priest) and
    jaleco_ms32_sysctrl.cpp (BSD-3-Clause, copyright-holders: Angelo Salese).
    A 68000 at 12 MHz, the MS32 system controller (CRTC, vblank IRQ 2 at the last displayed line, field IRQ 1 every
    other frame, the programmable timer's IRQ 4 every 500 us x interval), a YMZ280B at 16.9344 MHz (Rock'n: its sample
    ROM banked in 4 MB windows), three tilemaps of 8bpp raw tiles (16x16 background, 16x16 rotation layer drawn as a
    plain scrolling one as MAME does, 8x8 foreground) in an order the priority RAM picks, and the MS32 sprite chip
    without zoom over them, kept off the layers the priority RAM names for its priority.
    Not ported: Rock'n MegaSession (two screens), Nandemo Seal (MAME: not working), Stepping Stage / VJ (several
    screens, not working).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/ymz280b.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 12000000u
#define YMZ_HZ 16934400u
#define VIS_W 320
#define VIS_H 224

enum { M_TETRISP2, M_ROCKN, M_ROCKN2 };

static int s_mach;
static uint8_t s_protect;          // (rockn_protectdata: init_rockn 1, init_rockn2 2, init_rockn3 4)
static uint8_t *s_rom;
static uint32_t s_rom_size;
static const uint8_t *s_spr, *s_tbg, *s_trot, *s_tfg;
static uint32_t s_spr_n, s_tbg_n, s_trot_n, s_tfg_n;   // (textures of 64 KB, tiles)
static uint8_t *s_ymz_rom;
static uint32_t s_ymz_size;
static const uint8_t *s_ymz_pages[4];
static uint8_t *s_ymz_zero;        // (a 4 MB page of 0xff for windows past the ROM)
static ymz280b_t s_ymz;
static int32_t *s_l, *s_r;
static int s_cap, s_n;
static int s_port_players, s_port_system, s_port_dsw;

static struct tp_state {
	uint16_t spr[0x2000], ram[0x6000], ram2[0x1000], line[0x8000];
	uint16_t pal[0x10000];
	uint16_t fg[0x2000], bg[0x2000], rot[0x8000], rot_mirror[0x1000];
	uint16_t nvram[0x2000];
	uint8_t priority[0x40000];
	uint16_t scroll_fg[6], scroll_bg[6], rotregs[0x18];
	// sysctrl
	uint16_t hblank, hdisp, vblank, vdisp, interval;
	uint8_t dotclock, flip, timer_en;
	uint8_t irq_vblank, irq_field, irq_timer;
	uint64_t now;                  // (CPU cycles since the start)
	uint64_t timer_at;             // (the programmable timer's next tick, 0 = off)
	uint64_t ymz_done;             // (YMZ280B samples made since the start)
	uint32_t frame, watchdog;
	uint32_t rng;
	uint16_t adpcmbank;
	uint8_t protectdata;
	uint8_t state_end;
} *T;

static struct {
	uint16_t fg[0x2000], bg[0x2000], rot[0x8000], spr[0x2000], pal[0x10000];
	uint16_t scroll_fg[6], scroll_bg[6], rotregs[0x18];
	uint8_t order[3];              // (layers drawn: 0 bg, 1 rot, 2 fg)
	uint8_t primask[16];
	uint8_t flip;
	uint16_t htotal, vtotal;
} *s_snap;
static uint8_t *s_pri;             // (the render's priority bitmap)
static uint16_t *s_pal_last;       // (the render's: the palette words converted last time; s_pal_ok 0 = none yet)
static int s_pal_ok;

static inline uint16_t neg12(uint16_t d) { return (uint16_t)(0x1000 - (d & 0xfff)); }

static uint32_t rand32(void)   // MAME running_machine::rand
{
	T->rng = 1664525u * T->rng + 1013904223u;
	return (T->rng >> 16) | (T->rng << 16);
}

// ---- time ----
static inline uint64_t cpu_now(void) { return T->now + (uint64_t)m68k_cycles_run(); }

static void ymz_sync(void)
{
	const uint64_t due = cpu_now() * ymz280b_rate(&s_ymz) / CPU_HZ;
	if (due > T->ymz_done) {
		int n = (int)(due - T->ymz_done);
		if (n > s_cap - s_n)
			n = s_cap - s_n;
		if (n > 0) {
			memset(s_l + s_n, 0, sizeof(int32_t) * (size_t)n);
			memset(s_r + s_n, 0, sizeof(int32_t) * (size_t)n);
			ymz280b_render(&s_ymz, s_l + s_n, s_r + s_n, n);
			s_n += n;
		}
		T->ymz_done = due;
	}
}

static void update_irq(void)
{
	m68k_bus_set_line(1, T->irq_field);
	m68k_bus_set_line(2, T->irq_vblank);
	m68k_bus_set_line(4, T->irq_timer);
}

static void timer_flush(void)
{
	if (T->timer_en)
		T->timer_at = cpu_now() + (uint64_t)T->interval * (CPU_HZ / 2000u);
	else {
		T->timer_at = 0;
		T->irq_timer = 0;
		update_irq();
	}
	m68k_end_timeslice();
}

static void sysctrl_w(uint32_t reg, uint16_t data)
{
	switch (reg) {
	case 0x00:
		T->dotclock = data & 1;
		T->flip = (data >> 1) & 1;
		T->timer_en = (data >> 3) & 1;
		timer_flush();
		break;
	case 0x02: T->hblank = neg12(data); break;
	case 0x04: T->hdisp = neg12(data); break;
	case 0x0a: T->vblank = neg12(data); break;
	case 0x0c: T->vdisp = neg12(data); break;
	case 0x18: T->interval = neg12(data); timer_flush(); break;
	case 0x1a: T->irq_timer = 0; update_irq(); break;
	case 0x1e: T->irq_vblank = T->irq_field = 0; update_irq(); break;
	case 0x2c: T->irq_field = 0; update_irq(); break;
	case 0x2e: T->irq_vblank = 0; update_irq(); break;
	}
}

// ---- the YMZ280B's sample ROM windows ----
static void ymz_pages(void)
{
	const uint8_t *base = s_ymz_rom;
	s_ymz_pages[0] = s_ymz_size >= 0x400000 ? base : NULL;
	for (int i = 1; i < 4; i++) {
		uint32_t off;
		if (s_mach == M_ROCKN)
			off = 0x400000u + ((T->adpcmbank >> 2) & 7u) * 0xc00000u + (uint32_t)(i - 1) * 0x400000u;
		else {
			static const uint8_t banktable[9][3] = {
				{ 0, 1, 2 }, { 3, 4, 5 }, { 6, 7, 8 }, { 9, 10, 11 }, { 12, 13, 14 },
				{ 15, 16, 17 }, { 18, 19, 20 }, { 0, 0, 0 }, { 0, 5, 14 },
			};
			int bank = (T->adpcmbank & 0x3f) >> 2;
			if (bank > 8) bank = 0;
			off = 0x400000u + banktable[bank][i - 1] * 0x400000u;
		}
		s_ymz_pages[i] = (uint64_t)off + 0x400000u <= s_ymz_size ? base + off : s_ymz_zero;
	}
	if (!s_ymz_pages[0])
		s_ymz_pages[0] = s_ymz_zero;
}

// ---- memory ----
static uint16_t main_read16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x200000 && a < 0x240000) return (uint16_t)(T->priority[(a - 0x200000) >> 1] | 0xff00);
	if (a >= 0x900000 && a < 0x908000) {
		const uint16_t v = T->nvram[((a - 0x900000) >> 1) & 0x1fff];
		return s_mach == M_TETRISP2 ? (uint16_t)(v >> 8 | v << 8) : v;
	}
	if (a >= 0x650000 && a < 0x652000) return T->rot_mirror[(a - 0x650000) >> 1];
	const uint32_t ymz = s_mach == M_TETRISP2 ? 0x800000 : 0xa40000;
	if (a >= ymz && a < ymz + 4) {
		ymz_sync();
		return (uint16_t)(0xff00 | ymz280b_read(&s_ymz, (a >> 1) & 1));
	}
	switch (a) {
	case 0xa30000: return s_mach != M_TETRISP2 ? 0xffff : 0;
	case 0xa44000: return s_mach != M_TETRISP2 ? (uint16_t)((T->adpcmbank & 0xf0ff) | (T->protectdata << 8)) : 0;
	case 0xbe0002: return (uint16_t)rbx_port_read(s_port_players);
	case 0xbe0004:
		if (s_mach == M_TETRISP2) {   // (tetrisp2_ip_1_word_r)
			const uint32_t r1 = rand32(), r2 = rand32();
			return (uint16_t)((rbx_port_read(s_port_system) & 0xfcff) | (r1 & 0x0300) | (1u << (8 + (r2 & 1))));
		}
		return (uint16_t)rbx_port_read(s_port_system);
	case 0xbe0008: return (uint16_t)rbx_port_read(s_port_dsw);
	case 0xbe000a: T->watchdog = 0; return 0;
	}
	return 0;
}

static uint8_t main_read8(uint32_t a)
{
	const uint16_t v = main_read16(a & ~1u);
	return (uint8_t)(a & 1 ? v : v >> 8);
}

static void main_write16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x200000 && a < 0x240000) {   // (priority_w)
		T->priority[(a - 0x200000) >> 1] = (uint8_t)((mask & 0x00ff) ? v : v >> 8);
		return;
	}
	if (a >= 0x900000 && a < 0x908000) {
		uint16_t *p = &T->nvram[((a - 0x900000) >> 1) & 0x1fff];
		if (s_mach == M_TETRISP2 || a < 0x904000)
			*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0x650000 && a < 0x652000 && s_mach == M_TETRISP2) {   // (the mirror: writes go to the rotation RAM)
		uint16_t *p = &T->rot[(a - 0x650000) >> 1];
		*p = (uint16_t)((*p & ~mask) | (v & mask));
		return;
	}
	if (a >= 0xb40000 && a < 0xb4000c) { uint16_t *p = &T->scroll_fg[(a - 0xb40000) >> 1]; *p = (uint16_t)((*p & ~mask) | (v & mask)); return; }
	if (a >= 0xb40010 && a < 0xb4001c) { uint16_t *p = &T->scroll_bg[(a - 0xb40010) >> 1]; *p = (uint16_t)((*p & ~mask) | (v & mask)); return; }
	if (a >= 0xb60000 && a < 0xb60030) { uint16_t *p = &T->rotregs[(a - 0xb60000) >> 1]; *p = (uint16_t)((*p & ~mask) | (v & mask)); return; }
	if (a >= 0xba0000 && a < 0xba0030) { sysctrl_w(a - 0xba0000, v); return; }
	const uint32_t ymz = s_mach == M_TETRISP2 ? 0x800000 : 0xa40000;
	if (a >= ymz && a < ymz + 4) {
		if (mask & 0x00ff) {
			ymz_sync();
			ymz280b_write(&s_ymz, (a >> 1) & 1, (uint8_t)v);
		}
		return;
	}
	if (a == 0xa44000 && s_mach != M_TETRISP2) {
		ymz_sync();
		T->adpcmbank = (uint16_t)((T->adpcmbank & ~mask) | (v & mask));
		ymz_pages();
	}
}

static void main_write16(uint32_t a, uint16_t v) { main_write16m(a, v, 0xffff); }
static void main_write8(uint32_t a, uint8_t v)
{
	if (a & 1)
		main_write16m(a & ~1u, v, 0x00ff);
	else
		main_write16m(a & ~1u, (uint16_t)(v << 8), 0xff00);
}

// ---- video ----
static void draw_tilemap(uint16_t *bm, int pitch, int layer, int pbit)
{
	const uint16_t *vr;
	const uint8_t *gfx;
	uint32_t n;
	int tsz, nx, ny, base, sx, sy;
	switch (layer) {
	case 0:
		vr = s_snap->bg; gfx = s_tbg; n = s_tbg_n; tsz = 16; base = 0x1000;
		nx = s_mach == M_TETRISP2 ? 64 : 256; ny = s_mach == M_TETRISP2 ? 64 : 16;
		sx = (s_snap->scroll_bg[0] + 0x14 + s_snap->scroll_bg[2]) & 0xffff;
		sy = (s_snap->scroll_bg[3] + s_snap->scroll_bg[5]) & 0xffff;
		break;
	case 1: {
		vr = s_snap->rot; gfx = s_trot; n = s_trot_n; tsz = 16; base = 0x2000; nx = ny = 128;
		const int ox = s_snap->flip ? 0x53f : 0x400, oy = s_snap->flip ? 0x4df : 0x400;
		sx = (uint16_t)(s_snap->rotregs[0] - ox);
		sy = (uint16_t)(s_snap->rotregs[2] - oy);
		break;
	}
	default:
		vr = s_snap->fg; gfx = s_tfg; n = s_tfg_n; tsz = 8; base = 0x6000; nx = ny = 64;
		sx = s_snap->scroll_fg[2];
		sy = s_snap->scroll_fg[5];
		break;
	}
	if (!n)
		return;
	const int wmask = nx * tsz - 1, hmask = ny * tsz - 1, sh = tsz == 16 ? 4 : 3;
	const int fl = s_snap->flip;
	for (int y = 0; y < VIS_H; y++) {
		const int my = (fl ? s_snap->vtotal - 1 - y + sy : y + sy) & hmask;
		uint16_t *d = bm + y * pitch;
		uint8_t *pr = s_pri + y * VIS_W;
		const uint16_t *row = vr + (my >> sh) * nx * 2;
		const int py = (my & (tsz - 1)) * tsz;
		// a tile's run of pixels at a time (its row and color looked up once: the modulo is a library call on the
		// Vita's CPU); flipped, the map's x goes down
		for (int x = 0; x < VIS_W;) {
			const int mx = (fl ? s_snap->htotal - 1 - x + sx : x + sx) & wmask;
			const uint16_t *e = row + (mx >> sh) * 2;
			const uint8_t *tp = gfx + (size_t)(e[0] % n) * (size_t)(tsz * tsz) + (size_t)py;
			const int col = base + (e[1] & 0xf) * 256;
			const int o = mx & (tsz - 1);
			int len = fl ? o + 1 : tsz - o;
			if (len > VIS_W - x)
				len = VIS_W - x;
			if (fl) {
				for (int i = 0; i < len; i++) {
					const uint8_t p = tp[o - i];
					if (p) {
						d[x + i] = (uint16_t)(col + p);
						pr[x + i] |= (uint8_t)pbit;
					}
				}
			} else {
				for (int i = 0; i < len; i++) {
					const uint8_t p = tp[o + i];
					if (p) {
						d[x + i] = (uint16_t)(col + p);
						pr[x + i] |= (uint8_t)pbit;
					}
				}
			}
			x += len;
		}
	}
}

static void draw_sprites(uint16_t *bm, int pitch)
{
	if (!s_spr_n)
		return;
	const uint16_t *src = s_snap->spr;
	for (int i = 0; i < (0x4000 - 0x10) / 2; i += 8) {
		const uint16_t *s = src + i;
		const uint16_t attr = s[0];
		if (!(attr & 4))
			continue;
		const int flipx = attr & 1, flipy = (attr >> 1) & 1;
		const uint32_t tx = s[1] & 0xff, ty = s[1] >> 8;
		const uint32_t code = (s[2] & 0x0fffu) % s_spr_n;
		const uint32_t color = (uint32_t)((s[2] >> 12) & 0xf) * 256;
		uint32_t w = (s[3] & 0xffu) + 1, h = (s[3] >> 8) + 1;
		if (w > 0x100 - tx) w = 0x100 - tx;   // (no zoom: the tetrisp2 clamp)
		if (h > 0x100 - ty) h = 0x100 - ty;
		const int sx = (s[5] & 0x3ff) - (s[5] & 0x400);
		const int sy = (s[4] & 0x1ff) - (s[4] & 0x200);
		const uint32_t pmask = s_snap->primask[(attr & 0xf0) >> 4] | 0x80000000u;
		const uint8_t *tex = s_spr + ((size_t)code << 16);
		for (uint32_t yy = 0; yy < h; yy++) {
			const int dy = sy + (int)yy;
			if (dy < 0 || dy >= VIS_H)
				continue;
			const uint32_t drawy = ty + (flipy ? h - 1 - yy : yy);
			const uint8_t *trow = tex + ((drawy >> 3) << 11) + ((drawy & 7) << 3);
			uint16_t *d = bm + dy * pitch;
			uint8_t *pr = s_pri + dy * VIS_W;
			for (uint32_t xx = 0; xx < w; xx++) {
				const int dx = sx + (int)xx;
				if (dx < 0 || dx >= VIS_W)
					continue;
				const uint32_t drawx = tx + (flipx ? w - 1 - xx : xx);
				const uint8_t p = trow[(drawx & 7) | ((drawx >> 3) << 6)];
				if (!p)
					continue;
				if (!((1u << (pr[dx] & 0x1f)) & pmask))
					d[dx] = (uint16_t)(color + p);
				pr[dx] = 31;
			}
		}
	}
}

static void tp_render(void)
{
	for (int i = 0; i < 0x8000; i++) {   // (BBBBBGGGGGRRRRRx, the even words; the changed ones)
		const unsigned v = s_snap->pal[i * 2];
		if (s_pal_ok && s_pal_last[i] == v)
			continue;
		s_pal_last[i] = (uint16_t)v;
		const unsigned r = (v >> 1) & 31, g = (v >> 6) & 31, b = (v >> 11) & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2));
	}
	s_pal_ok = 1;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS_H; y++)
		memset(bm + y * pitch, 0, sizeof(uint16_t) * VIS_W);
	memset(s_pri, 0, VIS_W * VIS_H);
	for (int k = 0; k < 3; k++) {
		const int l = s_snap->order[k];
		if (l < 3)
			draw_tilemap(bm, pitch, l, l == 0 ? 1 : l == 1 ? 2 : 4);
	}
	draw_sprites(bm, pitch);
}

static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->fg, T->fg, sizeof(T->fg));
	memcpy(s_snap->bg, T->bg, sizeof(T->bg));
	memcpy(s_snap->rot, T->rot, sizeof(T->rot));
	memcpy(s_snap->spr, T->spr, sizeof(T->spr));
	memcpy(s_snap->pal, T->pal, sizeof(T->pal));
	memcpy(s_snap->scroll_fg, T->scroll_fg, sizeof(T->scroll_fg));
	memcpy(s_snap->scroll_bg, T->scroll_bg, sizeof(T->scroll_bg));
	memcpy(s_snap->rotregs, T->rotregs, sizeof(T->rotregs));
	s_snap->flip = T->flip;
	s_snap->htotal = (uint16_t)(T->hblank + T->hdisp);
	s_snap->vtotal = (uint16_t)(T->vblank + T->vdisp);
	// the layers' order (screen_update_tetrisp2)
	const uint8_t *pr = T->priority;
	int asc = 0, scr = 0, rot = 0;
	if (pr[0x2b00 / 2] == 0x34) asc++; else rot++;
	if (pr[0x2e00 / 2] == 0x34) asc++; else scr++;
	if (pr[0x3a00 / 2] == 0x0c) scr++; else rot++;
	for (int k = 0; k < 3; k++)
		s_snap->order[k] = rot == k ? 1 : scr == k ? 0 : asc == k ? 2 : 3;
	static const uint16_t sel[8] = { 0x1500, 0x1400, 0x1100, 0x1000, 0x0500, 0x0400, 0x0100, 0x0000 };
	for (int p = 0; p < 16; p++) {
		uint8_t m = 0;
		for (int b = 0; b < 8; b++)
			if (pr[((p << 4) | 0x0a00 | sel[b]) / 2] & 0x38)
				m |= (uint8_t)(1 << b);
		s_snap->primask[p] = m;
	}
	rbx_video_frame_done();
}

// ---- frame ----
static void soft_reset(void);

static void run_to(uint64_t t)
{
	while (T->now < t) {
		if (T->timer_at && T->timer_at <= T->now) {   // (prg_timer_tick)
			T->irq_timer = 1;
			update_irq();
			T->timer_at = T->now + (uint64_t)T->interval * (CPU_HZ / 2000u);
		}
		uint64_t end = t;
		if (T->timer_at && T->timer_at < end)
			end = T->timer_at;
		const int ran = m68k_execute((int)(end - T->now));
		T->now += (uint64_t)(ran > 0 ? ran : 1);
	}
}

static void tp_frame(void)
{
	uint32_t htotal = (uint32_t)T->hblank + T->hdisp, vtotal = (uint32_t)T->vblank + T->vdisp;
	if (htotal < 64 || htotal > 2048) htotal = 384;
	if (vtotal < 32 || vtotal > 1024) vtotal = 263;
	const uint32_t div = T->dotclock ? 6 : 8;
	const uint32_t vdisp = T->vdisp && T->vdisp < vtotal ? T->vdisp : 224;
	// a line: htotal dots of 48 MHz / div, in 12 MHz CPU cycles
	const uint64_t line_c = (uint64_t)htotal * div / 4;
	const uint64_t start = T->now;
	for (uint32_t line = 0; line < vtotal; line++) {
		run_to(start + line * line_c);
		if (line == 0 && (T->frame & 1)) {
			T->irq_field = 1;
			update_irq();
		}
		if (line == vdisp) {
			T->frame++;
			capture();
			T->irq_vblank = 1;
			update_irq();
			if (s_mach == M_TETRISP2 && ++T->watchdog >= 8) {   // (8 vblanks)
				soft_reset();
				return;
			}
		}
	}
	run_to(start + vtotal * line_c);
	ymz_sync();
	for (int i = 0; i < s_n; i++)
		rbx_audio_put_stereo(s_l[i], s_r[i]);
	s_n = 0;
	rbx_audio.frame_mhz = (uint32_t)(48000000000ull / ((uint64_t)div * htotal * vtotal));
}

static void sysctrl_reset(void)
{
	T->dotclock = 0;
	T->hblank = 64;
	T->hdisp = 320;
	T->vblank = 39;
	T->vdisp = 224;
	T->timer_en = 0;
	T->interval = 1;
	T->timer_at = 0;
	T->irq_timer = T->irq_vblank = T->irq_field = 0;
	T->flip = 0;
}

static void soft_reset(void)   // (the watchdog: the devices reset, RAM kept)
{
	ymz_sync();
	sysctrl_reset();
	T->watchdog = 0;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	ymz280b_reset(&s_ymz);
	update_irq();
}

static void tp_reset(void)
{
	rbx_video_wait_idle();
	memset(T, 0, offsetof(struct tp_state, state_end));
	sysctrl_reset();
	T->rng = 0x9d14abd7;
	T->protectdata = s_protect;
	m68k_bus_irq_reset();
	m68k_pulse_reset();
	ymz280b_reset(&s_ymz);
	ymz_pages();
	s_n = 0;
}

static int machine_of(const char *m)   // ("machine" or "machine:init")
{
	static const char *const names[3] = { "tetrisp2", "rockn", "rockn2" };
	const char *colon = strchr(m, ':');
	const size_t n = colon ? (size_t)(colon - m) : strlen(m);
	for (int i = 0; i < 3; i++)
		if (strlen(names[i]) == n && !strncmp(m, names[i], n)) return i;
	return -1;
}
static int find_machine(const rbx_game *g) { return machine_of(g->machine); }

static int tp_supported(const char *m) { return machine_of(m) >= 0; }

static void tp_exit(void)
{
	rbx_video_wait_idle();
	free(T); T = NULL;
	free(s_snap); s_snap = NULL;
	free(s_pri); s_pri = NULL;
	free(s_pal_last); s_pal_last = NULL;
	s_pal_ok = 0;
	free(s_l); s_l = NULL;
	free(s_r); s_r = NULL;
	free(s_ymz_zero); s_ymz_zero = NULL;
}

static int tp_init(const rbx_game *g)
{
	s_mach = find_machine(g);
	s_protect = (uint8_t)(strstr(g->machine, ":rockn3") ? 4 : strstr(g->machine, ":rockn2") ? 2 : s_mach == M_ROCKN ? 1 : 0);
	uint32_t ss = 0, bs = 0, rs = 0, fs = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_spr = rbx_region("sprite", &ss);
	s_tbg = rbx_region("tiles_bg", &bs);
	s_trot = rbx_region("tiles_rot", &rs);
	s_tfg = rbx_region("tiles_fg", &fs);
	s_ymz_rom = rbx_region("ymz", &s_ymz_size);
	if (s_mach < 0 || !s_rom || s_rom_size < 0x100000 || !s_spr || !s_tbg || !s_trot || !s_tfg || !s_ymz_rom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_spr_n = ss >> 16;
	s_tbg_n = bs / 256;
	s_trot_n = rs / 256;
	s_tfg_n = fs / 64;
	T = calloc(1, sizeof(*T));
	s_snap = calloc(1, sizeof(*s_snap));
	s_pri = calloc(VIS_W * VIS_H, 1);
	s_pal_last = calloc(0x8000, sizeof(uint16_t));
	s_pal_ok = 0;
	s_ymz_zero = malloc(0x400000);
	if (!T || !s_snap || !s_pri || !s_pal_last || !s_ymz_zero) {
		rbx_fail("%s: out of memory", g->set);
		tp_exit();
		return -1;
	}
	memset(s_ymz_zero, 0xff, 0x400000);
	s_port_players = rbx_port_find("PLAYERS");
	s_port_system = rbx_port_find("SYSTEM");
	s_port_dsw = rbx_port_find("DSW");
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x0fffff, s_rom, 0x100000, 1, 0);
	m68k_bus_map(0x100000, 0x103fff, T->spr, sizeof(T->spr), 1, 1);
	m68k_bus_map(0x104000, 0x10ffff, T->ram, sizeof(T->ram), 1, 1);
	m68k_bus_map(0x300000, 0x31ffff, T->pal, sizeof(T->pal), 1, 1);
	const uint32_t vbase = s_mach == M_ROCKN2 ? 0x800000 : 0x400000;
	m68k_bus_map(vbase, vbase + 0x3fff, T->fg, sizeof(T->fg), 1, 1);
	m68k_bus_map(vbase + 0x4000, vbase + 0x7fff, T->bg, sizeof(T->bg), 1, 1);
	m68k_bus_map(vbase + 0x8000, vbase + 0x9fff, T->ram2, sizeof(T->ram2), 1, 1);
	m68k_bus_map(0x500000, 0x50ffff, T->line, sizeof(T->line), 1, 1);
	m68k_bus_map(0x600000, 0x60ffff, T->rot, sizeof(T->rot), 1, 1);
	m68k_bus.read8 = main_read8;
	m68k_bus.read16 = main_read16;
	m68k_bus.write8 = main_write8;
	m68k_bus.write16 = main_write16;
	ymz280b_init(&s_ymz, YMZ_HZ, s_ymz_rom, s_ymz_size, NULL, NULL);
	if (s_mach != M_TETRISP2)
		s_ymz.pages = s_ymz_pages;
	s_cap = (int)(ymz280b_rate(&s_ymz) / 40) + 64;
	s_l = calloc((size_t)s_cap, sizeof(int32_t));
	s_r = calloc((size_t)s_cap, sizeof(int32_t));
	if (!s_l || !s_r || rbx_audio_setup_stereo(ymz280b_rate(&s_ymz)) || rbx_video_setup(VIS_W, VIS_H, 0x8000)) {
		rbx_fail("%s: out of memory", g->set);
		tp_exit();
		return -1;
	}
	tp_reset();
	return 0;
}

static int tp_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	uint32_t irq[2] = { m68k_bus_irq_pending(), m68k_bus_cur->irq_asserted };
	int rc = rbx_state_io(ctx, "m68k", cpu, csize);
	rc |= rbx_state_io(ctx, "irq", irq, sizeof(irq));
	rc |= rbx_state_io(ctx, "tp", T, (uint32_t)offsetof(struct tp_state, state_end));
	rc |= rbx_state_io(ctx, "ymz", &s_ymz, YMZ280B_STATE_SIZE);
	if (!rc && load) {
		m68k_set_context(cpu);
		m68k_bus_set_irq_pending(irq[0]);
		m68k_bus_cur->irq_asserted = irq[1];
		m68k_bus_update_irq();
		ymz_pages();
		s_n = 0;
	}
	free(cpu);
	return rc ? -1 : 0;
}
static int tp_save(void *ctx) { return tp_state(ctx, 0); }
static int tp_load(void *ctx) { return tp_state(ctx, 1); }

const rbx_driver rbx_drv_tetrisp2 = { "Jaleco Tetris Plus 2", tp_init, tp_exit, tp_reset, tp_frame, tp_save, tp_load,
                                      tp_supported, tp_render, NULL };
