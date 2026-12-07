/*  Alpha Denshi Champion Base Ball hardware (Talbot, Champion Base Ball, Champion Base Ball Part-2, Exciting Soccer,
    Exciting Soccer II). Ported from MAME 0.289 src/mame/alpha/champbas.cpp (BSD-3-Clause, copyright-holders: Ernesto
    Corvi, Jarek Parchanski, Nicola Salmoria), with the palette's resistor weights of src/lib/util/resnet.cpp
    (BSD-3-Clause, Couriersud) and the watchdog of src/devices/machine/watchdog.cpp (BSD-3-Clause, Aaron Giles).
    A Z80 at 3.072 MHz (IRQ on vblank, a level line masked by the LS259's bit 0), the ALPHA-8201 / 8302 / 8303
    protection MCU on most sets (machine/alpha8201: an HMCS44 at 96k cycles a second, MAME's perfect quantum against
    the Z80), a 32x32 2bpp tile layer and 8 16x16 sprites (Exciting Soccer: 3bpp tiles, 8 3bpp and 8 4bpp sprites).
    Sound: an AY-3-8910 on the main CPU and a second Z80 playing a 6-bit DAC (Talbot: the AY only); Exciting Soccer's
    sound board: a Z80 at 3.58 MHz (NMI at 4 kHz, IRQ at 75 Hz) with four AY-3-8910 (Exciting Soccer II: two) and
    two DACs. Taikyoku Base Ball (a 68705 MAME does not emulate) is not supported.
    256 x 224 at 60 Hz (Exciting Soccer: 60.54 Hz).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/ay8910.h"
#include "../../video/gfxlayout.h"
#include "../machine/alpha8201.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

enum {
	M_TALBOT, M_CHAMPBAS, M_CHAMPBASJ, M_CHAMPBASJA, M_CHAMPBASJB, M_CHAMPBB2, M_CHAMPBB2J,
	M_EXCTSCCR, M_EXCTSCC2, M_EXCTSCCRB, M_COUNT
};
static const char *const s_mnames[M_COUNT] = {
	"talbot", "champbas", "champbasj", "champbasja", "champbasjb", "champbb2", "champbb2j",
	"exctsccr", "exctscc2", "exctsccrb"
};

#define LINES 256
#define VIS_Y0 16
#define VIS_H 224
#define MAIN_CLOCK 3072000    // 18.432 MHz / 6
#define MCU_CLOCK 96000       // 18.432 MHz / 6 / 8, 4 clocks a cycle
#define EXC_CLOCK 3579545     // (Exciting Soccer's sound board) 14.318181 MHz / 4
#define OUT_RATE 48000
#define MAX_AY 4

static int s_m;
static int s_has_mcu, s_ram6000, s_prot68, s_rom78, s_ay_inv, s_exc_video, s_exc_sound, s_ay_main, s_dac_cpu, s_pal_bank;
static uint32_t s_frame_mhz, s_snd_clk;
static uint8_t *s_rom, *s_arom, *s_proms;
static uint32_t s_rom_size, s_arom_size;
static rbx_gfx s_chars, s_sprites, s_sprites4;
static int s_p_p1, s_p_p2, s_p_dsw, s_p_sys;
static alpha8201_t s_mcu;
static z80 s_zm, s_za;
static unsigned long s_mc0, s_ac0;   // the CPUs' cycle counters at their counts' last update
static ay8910_t s_ay[MAX_AY];
static int s_nay;
static uint32_t s_ay_clock[MAX_AY];
static int32_t s_ay_gain[MAX_AY];     // route, 1/65536
static int32_t s_dac_gain;            // route x 32768
static int32_t *s_q[MAX_AY], *s_dq, *s_tmp;
static int s_qn[MAX_AY], s_dqn, s_qcap;
static int32_t s_qlast[MAX_AY];
static uint32_t s_pal[512];
static uint16_t s_pen[512];           // pen -> 32-colour index

static struct cb_state {
	uint8_t vram[0x800];      // 8000-87ff: codes, then colours
	uint8_t mainram[0x800];   // 8800-8fff
	uint8_t ram6000[0x400];   // (champbasja / jb) 6000-63ff
	uint8_t ram7c00[0x400];   // (exctsccr) 7c00-7fff
	uint8_t aram[0x800];      // the sound CPU's RAM
	uint8_t spr[0x10], spr2[0x10];
	uint8_t latch, irq_mask, gfx_bank, pal_bank, flip;
	uint8_t soundlatch;
	uint8_t dac[2];
	uint8_t watchdog;
	int m_irq, a_irq;
	uint64_t frac_main, frac_snd;
	int64_t m_t, m_goal;      // main CPU cycles done / wanted
	int64_t u_t;              // MCU cycles done
	int64_t a_t, a_goal;      // sound CPU cycles
	int64_t ay_done[MAX_AY];  // AY clocks rendered
	uint32_t ay_ph[MAX_AY];
	int32_t ay_n[MAX_AY];
	int64_t ay_acc[MAX_AY];
	int64_t dac_idx;          // output samples of the DAC timeline done
	uint64_t nmi_k, irq_k;    // (Exciting Soccer) the timers' periods done
	uint8_t reset_pending, int0_pend;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)

static struct {
	uint8_t vram[0x800];
	uint8_t attr[0x10];       // mainram 0x7f0 (champbas) or 0x000 (exctsccr)
	uint8_t spr[0x10], spr2[0x10];
	uint8_t gfx_bank, pal_bank, flip;
} *s_snap;

// ---- sound ----
static int64_t main_now(void) { return b.m_t + (int64_t)(unsigned long)(s_zm.cyc - s_mc0); }
static int64_t snd_now(void) { return b.a_t + (int64_t)(unsigned long)(s_za.cyc - s_ac0); }

// render AY i to time t (cycles of the sound time base s_snd_clk), its native samples box-averaged to OUT_RATE
static void ay_render_to(int i, int64_t t)
{
	const int64_t target = t * (int64_t)s_ay_clock[i] / (int64_t)s_snd_clk;
	int64_t clocks = target - b.ay_done[i];
	if (clocks <= 0)
		return;
	b.ay_done[i] = target;
	const uint32_t step = OUT_RATE * 8 * 4;   // (divider 4: a native sample = 32 clocks)
	while (clocks > 0) {
		const uint32_t c = clocks > 32 * 1024 ? 32 * 1024 : (uint32_t)clocks;
		clocks -= c;
		memset(s_tmp, 0, sizeof(int32_t) * 1100);
		const int n = ay8910_render(&s_ay[i], c, s_tmp, 1100);
		for (int k = 0; k < n; k++) {
			b.ay_acc[i] += s_tmp[k];
			b.ay_n[i]++;
			b.ay_ph[i] += step;
			if (b.ay_ph[i] >= s_ay_clock[i]) {
				b.ay_ph[i] -= s_ay_clock[i];
				const int32_t v = (int32_t)(b.ay_acc[i] / b.ay_n[i]);
				b.ay_acc[i] = 0;
				b.ay_n[i] = 0;
				if (s_qn[i] < s_qcap)
					s_q[i][s_qn[i]++] = (int32_t)(((int64_t)v * s_ay_gain[i]) >> 16);
			}
		}
	}
}

static int32_t dac_level(void)
{
	int32_t v = 0;
	for (int i = 0; i < (s_exc_sound ? 2 : 1); i++)   // (MAME's range -1 .. 1: value 0 is the low end)
		v += (int32_t)(((b.dac[i] & 63) / 32.0 - 1.0) * s_dac_gain);
	return s_dac_cpu ? v : 0;
}

static void dac_fill_to(int64_t t)
{
	const int64_t idx = t * OUT_RATE / (int64_t)s_snd_clk;
	if (idx <= b.dac_idx)
		return;
	const int32_t v = dac_level();
	while (b.dac_idx < idx) {
		if (s_dqn < s_qcap)
			s_dq[s_dqn++] = v;
		b.dac_idx++;
	}
}

static void ay_w(int i, int offset, uint8_t v, int64_t t)
{
	ay_render_to(i, t);
	ay8910_write(&s_ay[i], offset, v);
}

// ---- main CPU ----
static uint8_t watchdog_bit2(void) { return (uint8_t)(((0x10 - b.watchdog) >> 2) & 1); }

static uint8_t m_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x6000)
		return a < s_rom_size ? s_rom[a] : 0;
	if (a < 0x6400) {
		if (s_has_mcu)
			return alpha8201_ext_ram_r(&s_mcu, a & 0x3ff);
		if (s_ram6000)
			return b.ram6000[a & 0x3ff];
		return 0;
	}
	if (a >= 0x6800 && a < 0x6900 && s_prot68) {   // champbja_protection_r
		uint8_t d = 0;
		if (a & 0x01)
			d |= 0x80;
		if (a & 0x40)
			d |= 0x19;
		return d;
	}
	if (a >= 0x7800 && a < 0x8000) {
		if (s_rom78)
			return a < s_rom_size ? s_rom[a] : 0;
		if (s_m == M_EXCTSCCR || s_m == M_EXCTSCC2)
			return a >= 0x7c00 ? b.ram7c00[a & 0x3ff] : 0;
		return 0;
	}
	if (a >= 0x8000 && a < 0x8800)
		return b.vram[a & 0x7ff];
	if (a >= 0x8800 && a < 0x9000)
		return b.mainram[a & 0x7ff];
	switch (a) {
	case 0xa000: return (uint8_t)rbx_port_read(s_p_p1);
	case 0xa040: return (uint8_t)rbx_port_read(s_p_p2);
	case 0xa080:
	case 0xa0a0: return (uint8_t)((rbx_port_read(s_p_dsw) & 0x7f) | watchdog_bit2() << 7);
	case 0xa0c0: return (uint8_t)rbx_port_read(s_p_sys);
	}
	return 0;
}

static void latch_w(int bit, int d)
{
	const uint8_t old = b.latch;
	b.latch = (uint8_t)((b.latch & ~(1 << bit)) | (d << bit));
	if (old == b.latch)
		return;
	switch (bit) {
	case 0:   // irq_enable_w
		b.irq_mask = (uint8_t)d;
		if (!d)
			b.m_irq = 0;
		break;
	case 2:
		if (s_m != M_TALBOT)
			b.gfx_bank = (uint8_t)d;
		break;
	case 3:   // (inverted)
		b.flip = (uint8_t)!d;
		break;
	case 4:
		if (s_pal_bank)
			b.pal_bank = (uint8_t)d;
		break;
	case 6:
		if (s_has_mcu)
			b.int0_pend = (uint8_t)(d | 2);   // (set_input_line: synced, the MCU sees it from its next cycle)
		break;
	case 7:
		if (s_has_mcu)
			alpha8201_bus_dir_w(&s_mcu, d);
		break;
	}
}

static void m_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x6000 && a < 0x6400) {
		if (s_has_mcu)
			alpha8201_ext_ram_w(&s_mcu, a & 0x3ff, v);
		else if (s_ram6000)
			b.ram6000[a & 0x3ff] = v;
		return;
	}
	if (a >= 0x7000 && a < 0x8000) {
		if (s_m == M_EXCTSCCR || s_m == M_EXCTSCC2) {
			if (a >= 0x7c00)
				b.ram7c00[a & 0x3ff] = v;
			return;
		}
		// data_address_w (champbb2j: address_data_w): offset bit 0
		const int off = (a & 1) ^ (s_ay_inv ? 0 : 1);
		ay_w(0, off, v, main_now());
		return;
	}
	if (a >= 0x8000 && a < 0x8800) {
		b.vram[a & 0x7ff] = v;
		return;
	}
	if (a >= 0x8800 && a < 0x9000) {
		b.mainram[a & 0x7ff] = v;
		return;
	}
	if (a >= 0xa000 && a < 0xa008) {
		latch_w(a & 7, v & 1);
		return;
	}
	if (a >= 0xa040 && a < 0xa050) {
		if (s_exc_video)
			b.spr2[a & 0xf] = v;
		return;
	}
	if (a >= 0xa060 && a < 0xa070) {
		b.spr[a & 0xf] = v;
		return;
	}
	if (a == 0xa080) {
		b.soundlatch = v;
		return;
	}
	if (a == 0xa0c0)
		b.watchdog = 0x10;   // (reset_w)
}

static uint8_t m_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void m_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- sound CPU ----
static uint8_t a_read(void *u, uint16_t a)
{
	(void)u;
	if (s_exc_sound) {
		if (a < 0x9000)
			return a < s_arom_size ? s_arom[a] : 0;
		if (a >= 0xa000 && a < 0xa800)
			return b.aram[a & 0x7ff];
		if (a == 0xc00d)
			return b.soundlatch;
		return 0;
	}
	if (a < 0x6000)
		return a < s_arom_size ? s_arom[a] : 0;
	if (a < 0x8000)
		return b.soundlatch;
	if (a >= 0xe000)
		return b.aram[a & 0x3ff];
	return 0;
}

static void dac_w(int i, uint8_t v)
{
	dac_fill_to(snd_now());
	b.dac[i] = v;
}

static void a_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_exc_sound) {
		if (a >= 0xa000 && a < 0xa800)
			b.aram[a & 0x7ff] = v;
		else if (a == 0xc008)
			dac_w(0, v);
		else if (a == 0xc009)
			dac_w(1, v);
		else if (a == 0xc00c)
			b.soundlatch = 0;
		return;
	}
	if (a < 0x8000)
		return;
	if (a < 0xa000)
		return;   // (the 4-bit return code: not used)
	if (a < 0xc000)
		b.soundlatch = 0;   // clear_w
	else if (a < 0xe000)
		dac_w(0, v);
	else
		b.aram[a & 0x3ff] = v;
}

static uint8_t a_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }

static void a_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (!s_exc_sound)
		return;
	int chip = -1;
	if (s_m == M_EXCTSCC2) {
		if ((p & 0xfe) == 0x8a) chip = 0;
		else if ((p & 0xfe) == 0x8e) chip = 1;
	} else {
		switch (p & 0xfe) {
		case 0x82: chip = 0; break;
		case 0x86: chip = 1; break;
		case 0x8a: chip = 2; break;
		case 0x8e: chip = 3; break;
		}
	}
	if (chip >= 0)
		ay_w(chip, (p & 1) ? 0 : 1, v, snd_now());   // data_address_w: the even port is data
}

// ---- video ----
static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(s_snap->vram));
	memcpy(s_snap->attr, s_exc_video ? b.mainram : b.mainram + 0x7f0, 0x10);
	memcpy(s_snap->spr, b.spr, 0x10);
	memcpy(s_snap->spr2, b.spr2, 0x10);
	s_snap->gfx_bank = b.gfx_bank;
	s_snap->pal_bank = b.pal_bank;
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// a 16x16 element at (sx, sy) of the 256x256 screen; trans[pen] 1 = transparent
static void draw_sprite(uint16_t *bm, int pitch, const uint8_t *src, int fx, int fy, int sx, int sy, int base,
                        const uint8_t *trans)
{
	for (int y = 0; y < 16; y++) {
		const int dy = sy + y - VIS_Y0;
		if (dy < 0 || dy >= VIS_H)
			continue;
		const uint8_t *row = src + (fy ? 15 - y : y) * 16;
		uint16_t *d = bm + dy * pitch;
		for (int x = 0; x < 16; x++) {
			const int dx = sx + x;
			if (dx < 0 || dx >= 256)
				continue;
			const uint8_t p = row[fx ? 15 - x : x];
			if (!trans[p])
				d[dx] = (uint16_t)(base + p);
		}
	}
}

static void cb_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const int flip = s_snap->flip;
	const int gbank = s_snap->gfx_bank;
	const int cw = s_chars.width * s_chars.height;
	// tiles: 32x32 rows, opaque
	for (int y = 0; y < VIS_H; y++) {
		const int ly = flip ? 255 - (y + VIS_Y0) : y + VIS_Y0;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 256; x++) {
			const int lx = flip ? 255 - x : x;
			const int idx = (ly >> 3) * 32 + (lx >> 3);
			const uint32_t code = (uint32_t)(s_snap->vram[idx] | gbank << 8) % s_chars.count;
			const uint8_t attr = s_snap->vram[idx + 0x400];
			const uint8_t p = s_chars.pix[code * (uint32_t)cw + (ly & 7) * 8 + (lx & 7)];
			int pen;
			if (s_exc_video)
				pen = (attr & 0x0f) * 8 + p;
			else if (s_m == M_TALBOT)
				pen = 0x100 + ((attr & 0x1f) | 0x20) * 4 + p;
			else
				pen = (s_snap->pal_bank << 8) + ((attr & 0x1f) | 0x20) * 4 + p;
			d[x] = (uint16_t)(pen & 0x1ff);
		}
	}
	uint8_t trans[16];
	if (!s_exc_video) {
		for (int offs = 0x10 - 2; offs >= 0; offs -= 2) {
			const int sx = s_snap->spr[offs + 1] - 16, sy = 255 - s_snap->spr[offs];
			const uint8_t *attr = s_snap->attr;
			const uint32_t code = (uint32_t)((attr[offs] >> 2 & 0x3f) | gbank << 6) % s_sprites.count;
			const int color = (attr[offs + 1] & 0x1f) | (s_snap->pal_bank << 6);
			const int fx = !(attr[offs] & 1), fy = !(attr[offs] & 2);
			const int base = (color * 4) & 0x1ff;
			for (int p = 0; p < 4; p++)
				trans[p] = s_pen[(base + p) & 0x1ff] == 0;   // (transmask: the pens whose colour is 0)
			const uint8_t *src = s_sprites.pix + code * 256;
			draw_sprite(bm, pitch, src, fx, fy, sx, sy, base, trans);
			draw_sprite(bm, pitch, src, fx, fy, sx + 256, sy, base, trans);   // (wraparound)
		}
		return;
	}
	for (int offs = 0x10 - 2; offs >= 0; offs -= 2) {   // 3bpp sprites, pen 0 transparent
		const int sx = s_snap->spr[offs + 1] - 16, sy = 255 - s_snap->spr[offs];
		const uint8_t *v = s_snap->vram;
		const uint32_t code = (uint32_t)((v[offs] >> 2 & 0x3f) | (v[offs + 1] << 2 & 0x40)) % s_sprites.count;
		const int fx = !(v[offs] & 1), fy = !(v[offs] & 2);
		const int color = v[offs + 1] & 0xf;
		memset(trans, 0, sizeof(trans));
		trans[0] = 1;
		draw_sprite(bm, pitch, s_sprites.pix + code * 256, fx, fy, sx, sy, 0x80 + color * 8, trans);
	}
	for (int offs = 0x10 - 2; offs >= 0; offs -= 2) {   // 4bpp sprites, the pens of colour 0x10 transparent
		const int sx = s_snap->spr2[offs + 1] - 16, sy = 255 - s_snap->spr2[offs];
		const uint8_t *a = s_snap->attr;
		const uint32_t code = (uint32_t)(a[offs] >> 2 & 0x3f) % s_sprites4.count;
		const int fx = !(a[offs] & 1), fy = !(a[offs] & 2);
		const int color = a[offs + 1] & 0xf;
		const int base = 0x100 + color * 16;
		for (int p = 0; p < 16; p++)
			trans[p] = s_pen[base + p] == 0x10;
		draw_sprite(bm, pitch, s_sprites4.pix + code * 256, fx, fy, sx, sy, base, trans);
	}
}

// ---- frame ----
static void main_run_to(int64_t goal)
{
	if (b.m_t >= goal)
		return;
	s_mc0 = s_zm.cyc;
	z80_check_interrupts(&s_zm, b.m_irq);   // (MAME takes a raised line before the next instruction)
	z80_run(&s_zm, s_zm.cyc + (unsigned long)(goal - b.m_t), &b.m_irq, 0);
	b.m_t += (int64_t)(unsigned long)(s_zm.cyc - s_mc0);
	s_mc0 = s_zm.cyc;
}

static void snd_run_to(int64_t goal)
{
	while (b.a_t < goal) {
		int64_t end = goal;
		int64_t nmi_t = 0, irq_t = 0;
		if (s_exc_sound) {   // (4 kHz NMI pulse; 75 Hz IRQ hold, its first at 1/75 s)
			nmi_t = (int64_t)(((b.nmi_k + 1) * (uint64_t)EXC_CLOCK + 3999) / 4000);
			irq_t = (int64_t)(((b.irq_k + 1) * (uint64_t)EXC_CLOCK + 74) / 75);
			if (nmi_t <= b.a_t) {
				z80_gen_nmi(&s_za);
				b.nmi_k++;
				continue;
			}
			if (irq_t <= b.a_t) {
				b.a_irq = 1;
				b.irq_k++;
				continue;
			}
			if (nmi_t < end) end = nmi_t;
			if (irq_t < end) end = irq_t;
		}
		s_ac0 = s_za.cyc;
		z80_check_interrupts(&s_za, b.a_irq);
		if (b.a_irq && !s_za.int_pending)
			b.a_irq = 0;   // (taken: HOLD_LINE)
		z80_run(&s_za, s_za.cyc + (unsigned long)(end - b.a_t), &b.a_irq, 1);
		b.a_t += (int64_t)(unsigned long)(s_za.cyc - s_ac0);
		s_ac0 = s_za.cyc;
	}
}

static void run_main_line(void)
{
	const int mc = rbx_line_cycles(&b.frac_main, MAIN_CLOCK, s_frame_mhz, LINES);
	b.m_goal += mc;
	if (s_has_mcu) {
		// (MAME's perfect quantum: the Z80 and the MCU take turns a MCU cycle at a time; MCU cycle k ends at the
		// Z80's cycle 32 (k + 1))
		const int64_t q = MAIN_CLOCK / MCU_CLOCK;
		while (q * (b.u_t + 1) <= b.m_goal) {
			main_run_to(q * (b.u_t + 1));
			alpha8201_run(&s_mcu, 1);
			if (b.int0_pend) {
				alpha8201_mcu_start_w(&s_mcu, b.int0_pend & 1);
				b.int0_pend = 0;
			}
			b.u_t++;
		}
	}
	main_run_to(b.m_goal);
}

static void cb_reset_all(void);

static void cb_frame(void)
{
	rbx_audio.frame_mhz = s_frame_mhz;
	for (int line = 0; line < LINES; line++) {
		run_main_line();
		if (s_dac_cpu) {
			const uint32_t clk = s_exc_sound ? EXC_CLOCK : MAIN_CLOCK;
			b.a_goal += rbx_line_cycles(&b.frac_snd, clk, s_frame_mhz, LINES);
			snd_run_to(b.a_goal);
		}
	}
	// vblank-in at the frame's end (MAME's screen starts at the vblank: the frame's first line here is vpos 240)
	vblank_capture();
	if (b.watchdog && --b.watchdog == 0)   // (watchdog_vblank, 16 frames)
		b.reset_pending = 1;
	if (b.irq_mask)
		b.m_irq = 1;
	// sound out: the chips to the frame's end
	const int64_t t = s_exc_sound ? b.a_t : b.m_t;
	for (int i = 0; i < s_nay; i++)
		ay_render_to(i, t);
	dac_fill_to(s_dac_cpu ? b.a_t : b.m_t);
	const int n = s_dqn;
	for (int k = 0; k < n; k++) {
		int32_t v = s_dq[k];
		for (int i = 0; i < s_nay; i++) {
			if (k < s_qn[i])
				s_qlast[i] = s_q[i][k];
			v += s_qlast[i];
		}
		rbx_audio_put(v);
	}
	for (int i = 0; i < s_nay; i++) {
		const int used = s_qn[i] < n ? s_qn[i] : n;
		memmove(s_q[i], s_q[i] + used, sizeof(int32_t) * (size_t)(s_qn[i] - used));
		s_qn[i] -= used;
	}
	s_dqn = 0;
	if (b.reset_pending)
		cb_reset_all();
}

// ---- init / reset ----
static void z80_setup(z80 *z, uint8_t (*rd)(void *, uint16_t), void (*wr)(void *, uint16_t, uint8_t),
                      uint8_t (*in)(z80 *, uint8_t), void (*out)(z80 *, uint8_t, uint8_t))
{
	memset(z, 0, sizeof(*z));
	z80_init(z);
	z->read_byte = rd;
	z->write_byte = wr;
	z->port_in = in;
	z->port_out = out;
	z->int_data = 0xff;
}

// a machine reset (power on or the watchdog): the RAMs and the DACs keep their contents, as in MAME
static void cb_reset_all(void)
{
	b.reset_pending = 0;
	z80_setup(&s_zm, m_read, m_write, m_in, m_out);
	z80_setup(&s_za, a_read, a_write, a_in, a_out);
	s_mc0 = s_zm.cyc;
	s_ac0 = s_za.cyc;
	b.m_irq = b.a_irq = 0;
	// the LS259's reset: every output to 0 (flip on: Q3 is inverted)
	b.latch = 0;
	b.irq_mask = 0;
	b.gfx_bank = 0;
	b.pal_bank = 0;
	b.flip = 1;
	b.watchdog = 0x10;
	b.soundlatch = 0;
	for (int i = 0; i < s_nay; i++)
		ay8910_reset(&s_ay[i]);
	// (Exciting Soccer's timers start over)
	b.nmi_k = (uint64_t)(b.a_t * 4000 / EXC_CLOCK);
	b.irq_k = (uint64_t)(b.a_t * 75 / EXC_CLOCK);
}

static void cb_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int i = 0; i < s_nay; i++)
		s_qn[i] = 0, s_qlast[i] = 0;
	s_dqn = 0;
	alpha8201_reset(&s_mcu);
	cb_reset_all();
}

static int machine_of(const char *machine)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(machine, s_mnames[i]))
			return i;
	return -1;
}
static int cb_supported(const char *machine) { return machine_of(machine) >= 0; }

static void cb_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chars);
	rbx_gfx_free(&s_sprites);
	rbx_gfx_free(&s_sprites4);
	free(s_snap);
	s_snap = NULL;
	for (int i = 0; i < MAX_AY; i++) {
		free(s_q[i]);
		s_q[i] = NULL;
	}
	free(s_dq);
	free(s_tmp);
	s_dq = s_tmp = NULL;
	free(s_bp);
	s_bp = NULL;
}

static void resistor_palette(void)
{
	// compute_resistor_weights(0, 255, -1.0): 1k / 470 / 220 for red and green, 470 / 220 for blue, no pull-down
	static const double rr[3] = { 1000, 470, 220 };
	double wr[3], wb[2], sum = 0;
	for (int i = 0; i < 3; i++) sum += 1.0 / rr[i];
	for (int i = 0; i < 3; i++) wr[i] = (1.0 / rr[i]) / sum * 255.0;
	const double sb = 1.0 / 470 + 1.0 / 220;
	wb[0] = (1.0 / 470) / sb * 255.0;
	wb[1] = (1.0 / 220) / sb * 255.0;
	uint32_t col[32];
	for (int i = 0; i < 32; i++) {
		const uint8_t c = s_proms[i];
		const int r = (int)(wr[0] * (c & 1) + wr[1] * ((c >> 1) & 1) + wr[2] * ((c >> 2) & 1) + 0.5);
		const int g = (int)(wr[0] * ((c >> 3) & 1) + wr[1] * ((c >> 4) & 1) + wr[2] * ((c >> 5) & 1) + 0.5);
		const int bl = (int)(wb[0] * ((c >> 6) & 1) + wb[1] * ((c >> 7) & 1) + 0.5);
		col[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	for (int i = 0; i < 0x200; i++) {
		s_pen[i] = (uint16_t)((s_proms[0x20 + (i & 0xff)] & 0x0f) | ((i & 0x100) >> 4));
		s_pal[i] = col[s_pen[i]];
	}
}

static void exc_palette(void)
{
	uint32_t col[32];
	for (int i = 0; i < 32; i++) {
		const uint8_t c = s_proms[i];
		const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
		const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
		const int bl = 0x47 * ((c >> 6) & 1) + 0x97 * ((c >> 7) & 1);
		col[i] = (uint32_t)(r << 16 | g << 8 | bl);
	}
	for (int i = 0; i < 0x100; i++) {   // chars / 3bpp sprites: bitswap<8>(i, 2, 7, 6, 5, 4, 3, 1, 0)
		const int sw = ((i >> 2) & 1) << 7 | ((i >> 7) & 1) << 6 | ((i >> 6) & 1) << 5 | ((i >> 5) & 1) << 4 |
		               ((i >> 4) & 1) << 3 | ((i >> 3) & 1) << 2 | (i & 3);
		s_pen[i] = (uint16_t)((s_proms[0x20 + sw] & 0x0f) | ((i & 0x80) >> 3));
		s_pen[0x100 + i] = (uint16_t)((s_proms[0x120 + i] & 0x0f) | 0x10);
	}
	for (int i = 0; i < 0x200; i++)
		s_pal[i] = col[s_pen[i]];
}

static int cb_init(const rbx_game *g)
{
	s_m = machine_of(g->machine);
	if (s_m < 0) {
		rbx_fail("%s: machine %s is not emulated", g->set, g->machine);
		return -1;
	}
	s_has_mcu = s_m == M_TALBOT || s_m == M_CHAMPBASJ || s_m == M_CHAMPBB2 || s_m == M_CHAMPBB2J || s_m >= M_EXCTSCCR;
	s_ram6000 = s_m == M_CHAMPBASJA || s_m == M_CHAMPBASJB;
	s_prot68 = s_m == M_CHAMPBASJA;
	s_rom78 = s_m == M_CHAMPBB2 || s_m == M_CHAMPBB2J;
	s_ay_inv = s_m == M_CHAMPBB2J;
	s_exc_video = s_m >= M_EXCTSCCR;
	s_exc_sound = s_m == M_EXCTSCCR || s_m == M_EXCTSCC2;
	s_ay_main = !s_exc_sound;
	s_dac_cpu = s_m != M_TALBOT;
	s_pal_bank = !s_exc_video && s_m != M_TALBOT;
	s_frame_mhz = s_exc_sound ? 60540 : 60000;
	s_snd_clk = s_exc_sound ? EXC_CLOCK : MAIN_CLOCK;
	uint32_t mcu_size = 0, gsz1, gsz2, gsz3 = 0, psize;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_arom = rbx_region("audiocpu", &s_arom_size);
	uint8_t *mcu = rbx_region("alpha_8201:mcu", &mcu_size);
	uint8_t *g1 = rbx_region("gfx1", &gsz1), *g2 = rbx_region("gfx2", &gsz2), *g3 = rbx_region("gfx3", &gsz3);
	s_proms = rbx_region("proms", &psize);
	if (!s_rom || (s_dac_cpu && !s_arom) || (s_has_mcu && !mcu) || !g1 || !g2 || gsz1 != gsz2 ||
	    (s_exc_video && (!g3 || gsz1 < 0x4000 || psize < 0x220)) || !s_proms || psize < 0x120) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_bp = (struct cb_state *)calloc(1, sizeof(*s_bp));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_bp || !s_snap || (s_has_mcu && alpha8201_init(&s_mcu, mcu, mcu_size))) {
		rbx_fail("%s: out of memory", g->set);
		cb_exit();
		return -1;
	}
	if (s_exc_video) {   // init_exctsccr: the chars' and sprites' planes rearranged
		for (int i = 0; i < 0x1000; i++) {
			const uint8_t t = g1[i + 0x1000];
			g1[i + 0x1000] = g2[i];
			g2[i] = t;
		}
		for (int i = 0; i < 0x1000; i++) {
			g2[i + 0x3000] = (uint8_t)(g1[i + 0x3000] >> 4);
			g2[i + 0x2000] = (uint8_t)(g1[i + 0x3000] & 0x0f);
		}
		for (int i = 0; i < 0x1000; i++) {
			g1[i + 0x3000] = (uint8_t)(g1[i + 0x2000] >> 4);
			g1[i + 0x2000] &= 0x0f;
		}
	} else if (s_m != M_TALBOT) {   // init_champbas: chars and sprites mixed in the same ROMs
		for (uint32_t i = 0; i < gsz1 / 2; i++) {
			const uint8_t t = g1[i + gsz1 / 2];
			g1[i + gsz1 / 2] = g2[i];
			g2[i] = t;
		}
	}
	static const uint32_t cx[8] = { 64, 65, 66, 67, 0, 1, 2, 3 };
	static const uint32_t cy[8] = { 0, 8, 16, 24, 32, 40, 48, 56 };
	static const uint32_t sx[16] = { 64, 65, 66, 67, 128, 129, 130, 131, 192, 193, 194, 195, 0, 1, 2, 3 };
	static const uint32_t sy[16] = { 0, 8, 16, 24, 32, 40, 48, 56, 256, 264, 272, 280, 288, 296, 304, 312 };
	int fail;
	if (!s_exc_video) {
		static const uint32_t pl2[2] = { 0, 4 };
		const rbx_gfx_layout cl = { 8, 8, 2, pl2, cx, cy, 16 * 8 };
		const rbx_gfx_layout sl = { 16, 16, 2, pl2, sx, sy, 64 * 8 };
		fail = rbx_gfx_decode(&s_chars, &cl, g1, gsz1) || rbx_gfx_decode(&s_sprites, &sl, g2, gsz2);
		resistor_palette();
	} else {
		const uint32_t h1 = gsz1 * 8 / 2, h3 = gsz3 * 8 / 2;
		const uint32_t pl3[3] = { h1 + 4, 0, 4 };
		const uint32_t pl4[4] = { h3 + 0, h3 + 4, 0, 4 };
		const rbx_gfx_layout cl = { 8, 8, 3, pl3, cx, cy, 16 * 8 };
		const rbx_gfx_layout sl = { 16, 16, 3, pl3, sx, sy, 64 * 8 };
		const rbx_gfx_layout sl4 = { 16, 16, 4, pl4, sx, sy, 64 * 8 };
		fail = rbx_gfx_decode(&s_chars, &cl, g1, gsz1 / 2) || rbx_gfx_decode(&s_sprites, &sl, g2, gsz2 / 2) ||
		       rbx_gfx_decode(&s_sprites4, &sl4, g3, gsz3 / 2);
		exc_palette();
	}
	if (fail) {
		rbx_fail("%s: out of memory", g->set);
		cb_exit();
		return -1;
	}
	s_p_p1 = rbx_port_find("P1");
	s_p_p2 = rbx_port_find("P2");
	s_p_dsw = rbx_port_find("DSW");
	s_p_sys = rbx_port_find("SYSTEM");
	// sound chips
	if (s_exc_sound) {
		s_nay = s_m == M_EXCTSCC2 ? 2 : 4;
		for (int i = 0; i < s_nay; i++) {
			s_ay_clock[i] = 1789772;   // 14.318181 MHz / 8
			s_ay_gain[i] = (int32_t)(0.08 * 65536 + 0.5);
		}
		if (s_m == M_EXCTSCCR)
			s_ay_clock[0] = 1940000;   // (the melody AY's VR)
		s_dac_gain = (int32_t)(0.3 * 32768);
	} else {
		s_nay = 1;
		s_ay_clock[0] = 1536000;   // 18.432 MHz / 12
		s_ay_gain[0] = (int32_t)((s_m == M_TALBOT ? 0.5 : 0.3) * 65536 + 0.5);
		s_dac_gain = (int32_t)(0.7 * 32768);
	}
	for (int i = 0; i < s_nay; i++)
		ay8910_init(&s_ay[i], AY8910_TYPE_AY8910, s_ay_clock[i], AY8910_LEGACY_OUTPUT, 256, 4, 0);
	s_qcap = OUT_RATE / 50 + 256;
	for (int i = 0; i < s_nay; i++)
		s_q[i] = (int32_t *)calloc((size_t)s_qcap, sizeof(int32_t));
	s_dq = (int32_t *)calloc((size_t)s_qcap, sizeof(int32_t));
	s_tmp = (int32_t *)calloc(1100, sizeof(int32_t));
	for (int i = 0; i < s_nay; i++)
		if (!s_q[i])
			fail = 1;
	if (fail || !s_dq || !s_tmp || rbx_audio_setup(OUT_RATE) || rbx_video_setup(256, VIS_H, 512)) {
		cb_exit();
		return -1;
	}
	cb_reset();
	return 0;
}

static int cb_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "champbas", &b, (uint32_t)offsetof(struct cb_state, state_end));
	if (s_has_mcu) {
		rc |= rbx_state_io(ctx, "a8201", &s_mcu.st, sizeof(s_mcu.st));
		rc |= rbx_state_io(ctx, "hmcs40", &s_mcu.mcu.st, sizeof(s_mcu.mcu.st));
	}
	for (int i = 0; i < s_nay; i++)
		rc |= rbx_state_io(ctx, "ay", &s_ay[i], ay8910_state_size());
	z80 *zs[2] = { &s_zm, &s_za };
	for (int i = 0; i < 2; i++) {
		z80 t = *zs[i];
		rc |= rbx_state_io(ctx, i ? "z80a" : "z80m", &t, sizeof(t));
		if (!rc && load) {
			t.read_byte = zs[i]->read_byte;
			t.write_byte = zs[i]->write_byte;
			t.port_in = zs[i]->port_in;
			t.port_out = zs[i]->port_out;
			t.userdata = zs[i]->userdata;
			t.read_map = zs[i]->read_map;
			t.op_rom = zs[i]->op_rom;
			*zs[i] = t;
		}
	}
	// the AY samples made past the frame's end (the queues' heads)
	int32_t qn[MAX_AY + MAX_AY];
	for (int i = 0; i < MAX_AY; i++) {
		qn[i] = i < s_nay ? s_qn[i] : 0;
		qn[MAX_AY + i] = s_qlast[i];
	}
	rc |= rbx_state_io(ctx, "ayq", qn, sizeof(qn));
	for (int i = 0; i < s_nay; i++)
		rc |= rbx_state_io(ctx, "ayqd", s_q[i], (uint32_t)(sizeof(int32_t) * 64));
	if (!rc && load) {
		s_mc0 = s_zm.cyc;
		s_ac0 = s_za.cyc;
		for (int i = 0; i < s_nay; i++) {
			s_qn[i] = qn[i] >= 0 && qn[i] <= 64 ? qn[i] : 0;
			s_qlast[i] = qn[MAX_AY + i];
		}
		s_dqn = 0;
	}
	return rc;
}
static int cb_save(void *ctx) { return cb_state(ctx, 0); }
static int cb_load(void *ctx) { return cb_state(ctx, 1); }

const rbx_driver rbx_drv_champbas = {
	"Alpha Denshi Champion Base Ball", cb_init, cb_exit, cb_reset, cb_frame, cb_save, cb_load, cb_supported, cb_render, NULL
};
