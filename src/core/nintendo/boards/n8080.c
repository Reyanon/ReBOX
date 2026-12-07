/*  Nintendo 8080 hardware: Space Fever, SF-HiSplitter, Space Launcher, Sheriff / Bandido / Western Gun Part II, HeliFire.
    Ported from MAME src/mame/nintendo/n8080.cpp and n8080_a.cpp (BSD-3-Clause, copyright-holders: Pierpaolo Prazzoli).
    An 8080A at 2.016 MHz with a TTL shifter, RST 1 at line 128 and RST 2 at line 240 while interrupts are enabled; a
    256 x 256 1bpp bitmap (Space Fever: a column colour PROM with the red cannon / UFO / red screen effects, Sheriff: an
    8 x 8 cell colour PROM and a colour mode latch, HeliFire: a colour RAM over the sea / sky gradients and stars).
    Sound: an 8035 on the sound board reading the latched pins, a 1-bit DAC and an SN76477 driven by the board's
    monostables (Space Fever, Sheriff); HeliFire an 8035 at 5 MHz with an 8-bit DAC and its attack / decay volume.
    256 x 224 of 320 x 256 at 5.04 MHz (Western Gun II: 262 lines at 4.992 MHz).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/i8080/i8080.h"
#include "../../cpu/mcs48/mcs48.h"
#include "../../sound/sn76477.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_H 224
#define VIS_Y0 16
#define SND_RATE 48000

enum { M_SPACEFEV, M_SHERIFF, M_HELIFIRE };
static int s_m, s_lines;
static uint32_t s_cpu_clock, s_frame_mhz, s_snd_cycles, s_pixclock;   // (the 8035's machine cycles a second)
static uint8_t *s_rom, *s_prom, *s_snd;
static uint32_t s_rom_size, s_prom_size;
static uint8_t s_snd_rom[0x400];
static int s_port[4], s_port_video, s_port_pot[2];
static uint8_t s_lsfr[63];

static struct n8_state {
	uint8_t vram[0x4000], cram[0x2000];
	uint32_t shift_data;
	uint8_t shift_bits, inte, irq;
	uint8_t color_mode, color_data, flip;
	// Space Fever
	uint8_t prev_snd, red_screen, red_cannon;
	int64_t cannon_end;   // (main CPU clocks)
	// HeliFire
	uint8_t flash;
	uint32_t mv, sc;
	uint32_t pens[8];
	// the sound board
	uint16_t pins;
	uint8_t mono[3];
	int64_t mono_start[3], mono_end[3];   // (samples)
	uint8_t snd_irq, dac_bit, dac_data, dac_phase;
	double dac_volume, dac_timing;
	int64_t t;            // samples made
	uint32_t snd_frac;    // (the 8035's cycles a sample: the remainder in 1 / SND_RATE)
	int32_t snd_debt;
	uint64_t cpu_frac, smp_frac;
	int64_t cpu_done;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static i8080_t s_cpu;
static mcs48 s_mcu;
static sn76477_t s_sn;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static struct {
	uint8_t vram[0x2000], cram[0x2000];
	uint8_t flip, mono, red_screen, red_cannon, color_mode, color_data;
	uint32_t mv, sc, frame, pens[8];
	int sun, sea;
} *s_snap;
static uint32_t s_pal[8 + 0x400];

// ---- the sound board (n8080_sound_device_base and its three boards) ----
static void update_sn_status(void)
{
	if (s_m == M_HELIFIRE)
		return;
	if (s_m == M_SPACEFEV) {
		double r0 = 1e6, r1 = 1.5e6;
		if (!b.mono[0])
			r0 = 1.0 / (1.0 / 150e3 + 1.0 / r0);
		if (!b.mono[1])
			r1 = 1.0 / (1.0 / 620e3 + 1.0 / r1);
		s_sn.decay_res = r0;
		s_sn.vco_res = r1;
		sn76477_enable_w(&s_sn, (!b.mono[0] && !b.mono[1] && !b.mono[2]) ? 1 : 0);
		sn76477_vco_w(&s_sn, b.mono[1] ? 1 : 0);
		sn76477_mixer_w(&s_sn, 0, b.mono[0] ? 1 : 0, 0);
	} else {
		s_sn.vco_voltage = b.mono[1] ? 5 : 0;
		sn76477_enable_w(&s_sn, (!b.mono[0] && !b.mono[1]) ? 1 : 0);
		sn76477_vco_w(&s_sn, b.mono[0] ? 1 : 0);
		sn76477_mixer_w(&s_sn, 0, b.mono[0] ? 0 : 1, 0);
	}
}
static void start_mono(int n, double us)
{
	b.mono[n] = 1;
	update_sn_status();
	b.mono_start[n] = b.t;
	b.mono_end[n] = b.t + (int64_t)(us * SND_RATE / 1e6 + 0.5);
}
static void stop_mono(int n)
{
	b.mono[n] = 0;
	update_sn_status();
}
static void pins_changed(uint16_t curr, uint16_t prev)
{
	const uint16_t changes = (uint16_t)(~curr & prev);
	int irq;
	if (s_m == M_SPACEFEV) {
		if (changes & 8)
			stop_mono(1);
		if (changes & (8 | 0x40))
			stop_mono(2);
		if (changes & 8)
			start_mono(0, 550.0 * 36 * 100);
		if (changes & 0x40)
			start_mono(1, 550.0 * 22 * 33);
		if (changes & 0x10)
			start_mono(2, 550.0 * 22 * 33);
		irq = (~curr & 4) || (~curr & 8) || (~curr & 0x20);
	} else if (s_m == M_SHERIFF) {
		if (changes & 0x40)
			stop_mono(1);
		if (changes & 0x40)
			start_mono(0, 550.0 * 33 * 33);
		if (changes & 0x10)
			start_mono(1, 550.0 * 33 * 33);
		irq = (~curr & 4) || (~curr & 8) || (~curr & 0x20);
	} else
		irq = (~curr & 0x40) != 0;
	b.snd_irq = (uint8_t)irq;
	mcs48_set_irq(&s_mcu, irq);
}
static void sound1_w(uint8_t data)
{
	const uint16_t prev = b.pins;
	b.pins &= (uint16_t)~((1 << 7) | (1 << 5) | (1 << 6) | (1 << 3) | (1 << 4) | (1 << 1));
	if (!(data & 0x01)) b.pins |= 1 << 7;
	if (!(data & 0x02)) b.pins |= 1 << 5;
	if (!(data & 0x04)) b.pins |= 1 << 6;
	if (!(data & 0x08)) b.pins |= 1 << 3;
	if (!(data & 0x10)) b.pins |= 1 << 4;
	if (!(data & 0x20)) b.pins |= 1 << 1;
	pins_changed(b.pins, prev);
}
static void sound2_w(uint8_t data)
{
	const uint16_t prev = b.pins;
	b.pins &= (uint16_t)~((1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 2) | (1 << 12));
	if (!(data & 0x01)) b.pins |= 1 << 8;
	if (!(data & 0x02)) b.pins |= 1 << 9;
	if (!(data & 0x04)) b.pins |= 1 << 10;
	if (!(data & 0x08)) b.pins |= 1 << 11;
	if (!(data & 0x10)) b.pins |= 1 << 2;
	if (!(data & 0x20)) b.pins |= 1 << 12;
	pins_changed(b.pins, prev);
}
#define PIN(n) ((b.pins >> (n)) & 1)
static uint8_t mcu_port_r(void *u, int port)
{
	(void)u;
	if (s_m == M_HELIFIRE)
		return port == 2 ? (PIN(12) ? 0x10 : 0x00) : 0xff;
	if (port == 1)   // bitswap<8>(pins, 1, 2, 3, 5, 8, 9, 10, 11)
		return (uint8_t)(PIN(1) << 7 | PIN(2) << 6 | PIN(3) << 5 | PIN(5) << 4 | PIN(8) << 3 | PIN(9) << 2 | PIN(10) << 1 | PIN(11));
	return 0xff;
}
static int mcu_test_r(void *u, int t)
{
	(void)u;
	if (s_m == M_HELIFIRE)
		return t ? PIN(4) : PIN(3);
	return t ? PIN(12) : PIN(7);
}
static double snd_time(void) { return (double)b.t / SND_RATE; }
#define ATTACK_RATE (10e-6 * 500)
#define DECAY_RATE (10e-6 * 16000)
static void mcu_port_w(void *u, int port, uint8_t v)
{
	(void)u;
	if (s_m != M_HELIFIRE) {
		if (port == 2)
			b.dac_bit = v >> 7;
		return;
	}
	if (port == 1) {
		b.dac_data = v;
		return;
	}
	b.dac_phase = v >> 7;   // ctrl_w
	b.dac_timing = snd_time();
	if (b.dac_phase)
		b.dac_timing += ATTACK_RATE * log(1 - b.dac_volume);
	else
		b.dac_timing += DECAY_RATE * log(b.dac_volume);
}
static uint8_t mcu_ext_r(void *u, uint8_t a)   // HeliFire's ram_r: bitswap<4>(pins, 1, 9, 8, 7)
{
	(void)u;
	(void)a;
	return (uint8_t)(PIN(1) << 3 | PIN(9) << 2 | PIN(8) << 1 | PIN(7));
}

static void snd_run(int n)
{
	for (int i = 0; i < n; i++) {
		if (s_m != M_HELIFIRE) {
			for (int k = 0; k < 3; k++)
				if (b.mono[k] && b.t >= b.mono_end[k])
					stop_mono(k);
			if (s_m == M_SPACEFEV && b.t % (SND_RATE / 1000) == 0) {   // the 1 kHz VCO voltage timer
				double v = 0;
				if (b.mono[2])
					v = 5.0 * (1.0 - exp(-((double)(b.t - b.mono_start[2]) / SND_RATE) / 0.22));
				s_sn.vco_voltage = v;
			}
		} else if (b.t % (SND_RATE / 1000) == 0) {   // the 1 kHz volume timer
			const double t = b.dac_timing - snd_time();
			b.dac_volume = b.dac_phase ? 1.0 - exp(t / ATTACK_RATE) : exp(t / DECAY_RATE);
		}
		b.snd_frac += s_snd_cycles;
		b.snd_debt += (int32_t)(b.snd_frac / SND_RATE);
		b.snd_frac %= SND_RATE;
		while (b.snd_debt > 0)
			b.snd_debt -= mcs48_execute(&s_mcu, b.snd_debt);
		double out;
		if (s_m == M_HELIFIRE)
			out = (b.dac_data / 127.5 - 1.0) * b.dac_volume * 0.15;   // (MAME DAC_8BIT_R2R: -1 .. 1)
		else {
			float f;
			sn76477_render(&s_sn, &f, 1);
			out = b.dac_bit * 0.15 + f * 0.35;
		}
		if (s_mix_n < s_mix_cap)
			s_mix[s_mix_n++] = (int32_t)(out * 32767.0);
		b.t++;
	}
}

// ---- the main CPU ----
static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (s_m == M_HELIFIRE) {
		if (a < 0x4000) return a < s_rom_size ? s_rom[a] : 0;
		if (a < 0x8000) return b.vram[a - 0x4000];
		if (a >= 0xc000 && a < 0xe000) return b.cram[a - 0xc000];
		return 0;
	}
	a &= 0x7fff;
	if (a < 0x4000) return a < s_rom_size ? s_rom[a] : 0;
	return b.vram[a - 0x4000];
}
static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (s_m == M_HELIFIRE) {
		if (a >= 0x4000 && a < 0x8000) b.vram[a - 0x4000] = v;
		else if (a >= 0xc000 && a < 0xe000) b.cram[a - 0xc000] = v;
		return;
	}
	a &= 0x7fff;
	if (a >= 0x4000)
		b.vram[a - 0x4000] = v;
}
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
static uint8_t io_in(void *u, uint8_t p)
{
	(void)u;
	switch (p & 7) {
	case 0: return portv(s_port[0]);
	case 1: return portv(s_port[1]);
	case 2: return portv(s_port[2]);
	case 3: return (uint8_t)(b.shift_data >> (8 - b.shift_bits));
	case 4: return portv(s_port[3]);
	}
	return 0;
}
static void delayed_sound_1(uint8_t data)
{
	if (s_m == M_SPACEFEV) {
		if ((data & ~b.prev_snd) & 0x10) {   // start_red_cannon
			b.red_cannon = 1;
			b.cannon_end = b.cpu_done + (int64_t)(550.0 * 68 * 10 * s_cpu_clock / 1e6);
		}
		b.red_screen = (data >> 3) & 1;
		b.prev_snd = data;
	}
	sound1_w(data);
}
static void delayed_sound_2(uint8_t data)
{
	if (s_m == M_SPACEFEV)
		b.flip = (data >> 5) & 1;
	else if (s_m == M_HELIFIRE)
		b.flash = (data >> 5) & 1;
	sound2_w(data);
}
static void io_out(void *u, uint8_t p, uint8_t v)
{
	(void)u;
	switch (p & 7) {
	case 2: b.shift_bits = v & 7; break;
	case 3: b.shift_data = (b.shift_data >> 8) | ((uint32_t)v << 8); break;
	case 4: delayed_sound_1(v); break;
	case 5: delayed_sound_2(v); break;
	case 6:   // n8080_video_control_w
		b.color_mode = (v >> 3) & 3;
		b.color_data = v & 7;
		b.flip = (v >> 5) & 1;
		break;
	}
}
static uint8_t irq_ack(void *u, int line)   // (the INTA status clears the line; the vector set with it)
{
	(void)u;
	(void)line;
	const uint8_t v = b.irq;
	i8080_set_input(&s_cpu, I8080_INTR_LINE, 0);
	return v;
}
static void inte_cb(void *u, int state) { (void)u; b.inte = (uint8_t)(state != 0); }

// ---- HeliFire's lines and palette ----
static void next_line(int flip)
{
	b.mv++;
	if (b.sc % 4 == 2)
		b.mv %= 256;
	else
		b.mv %= flip ? 255 : 257;
	if (b.mv == 128)
		b.sc++;
}
static void hf_vblank_end(void)
{
	const int n = (int)((b.frame >> 1) % sizeof(s_lsfr));
	for (int i = 0; i < 8; i++) {
		int r = i & 1, g = i & 2, bl = i & 4;
		if (b.flash) {
			if (s_lsfr[n] & 0x20)
				g |= bl;
			if (b.frame & 4)
				r |= g;
		}
		b.pens[i] = (r ? 0xff0000u : 0) | (g ? 0xff00u : 0) | (bl ? 0xffu : 0);
	}
	for (int i = 0; i < 256; i++)
		next_line(b.flip);
}

// ---- drawing ----
static void draw_spacefev(void)
{
	static const uint8_t ufo_color[] = { 1, 2, 7, 3, 5, 6 };
	const uint8_t mask = s_snap->flip ? 0xff : 0x00;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < 256; y++) {
		const int yy = y ^ mask;
		if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H)
			continue;
		uint16_t *line = bm + (yy - VIS_Y0) * pitch;
		const uint8_t *ram = s_snap->vram + y * 32;
		for (int x = 0; x < 256; x += 8) {
			uint8_t color = 0;
			if (s_snap->red_screen)
				color = 1;
			else {
				const uint8_t val = (uint32_t)(x >> 3) < s_prom_size ? s_prom[x >> 3] : 0;
				if ((x >> 3) == 0x06)
					color = s_snap->red_cannon ? 1 : 7;
				if ((x >> 3) == 0x1b)
					color = ufo_color[(s_snap->frame / 32) % 6];
				for (int n = color + 1; n < 8; n++)
					if (~val & (1 << n))
						color = (uint8_t)n;
			}
			if (s_snap->mono)
				color = 7;
			for (int n = 0; n < 8; n++)
				line[(x + n) ^ mask] = (ram[x >> 3] & (1 << n)) ? color : 0;
		}
	}
}
static void draw_sheriff(void)
{
	const uint8_t mask = s_snap->flip ? 0xff : 0x00;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < 256; y++) {
		const int yy = y ^ mask;
		if (yy < VIS_Y0 || yy >= VIS_Y0 + VIS_H)
			continue;
		uint16_t *line = bm + (yy - VIS_Y0) * pitch;
		const uint8_t *ram = s_snap->vram + y * 32;
		for (int x = 0; x < 256; x += 8) {
			const uint32_t pa = 32 * (uint32_t)(y >> 3) + (uint32_t)(x >> 3);
			uint8_t color = pa < s_prom_size ? s_prom[pa] : 0;
			if (s_snap->color_mode == 1 && !(color & 8))
				color = s_snap->color_data ^ 7;
			if (s_snap->color_mode == 2)
				color = s_snap->color_data ^ 7;
			if (s_snap->color_mode == 3)
				color = 7;
			for (int n = 0; n < 8; n++)
				line[(x + n) ^ mask] = ((ram[x >> 3] >> n) & 1) ? (color & 7) : 0;
		}
	}
}
static void draw_helifire(void)
{
	static const int wave[8] = { 0, 1, 2, 2, 2, 1, 0, 0 };
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	uint32_t mv = s_snap->mv, sc = s_snap->sc;
	const int flip = s_snap->flip;
	uint16_t line[256];
	for (int i = 0; i < 8; i++)
		rbx_video.palette[i] = s_snap->pens[i];
	for (int y = 0; y < 256; y++) {
		const int level = 120 + wave[mv & 7];
		for (int x = level; x < 256; x++)
			line[x] = (uint16_t)(0x200 + 8 + s_snap->sun + x - level);
		if (mv % 8 == 4) {
			const int l = s_lsfr[(320 * (mv - 0)) % sizeof(s_lsfr)];
			const int data = ((l & 1) << 6) | ((l & 2) << 4) | ((l & 4) << 2) | ((l & 8) << 0);
			line[0x80 + data] |= 0x100;
		}
		if (mv % 8 == 5) {
			const int l = s_lsfr[(320 * (mv - 1)) % sizeof(s_lsfr)];
			const int data = ((l & 1) << 6) | ((l & 2) << 4) | ((l & 4) << 2) | ((l & 8) << 0);
			line[0x00 + data] |= 0x100;
		}
		for (int x = 0; x < level; x++)
			line[x] = (uint16_t)(8 + s_snap->sea + x);
		for (int x = 0; x < 256; x += 8) {
			const int offset = 32 * y + (x >> 3);
			for (int n = 0; n < 8; n++) {
				if (flip) {
					if ((s_snap->vram[offset ^ 0x1fff] << n) & 0x80)
						line[x + n] = s_snap->cram[offset ^ 0x1fff] & 7;
				} else if ((s_snap->vram[offset] >> n) & 1)
					line[x + n] = s_snap->cram[offset] & 7;
			}
		}
		if (y >= VIS_Y0 && y < VIS_Y0 + VIS_H)
			memcpy(bm + (y - VIS_Y0) * pitch, line, sizeof(line));
		// next_line
		mv++;
		if (sc % 4 == 2)
			mv %= 256;
		else
			mv %= flip ? 255 : 257;
		if (mv == 128)
			sc++;
	}
}
static void n8_render(void)
{
	if (s_m == M_HELIFIRE) {
		memcpy(rbx_video.palette, s_pal, sizeof(s_pal));
		draw_helifire();
		return;
	}
	memcpy(rbx_video.palette, s_pal, 8 * sizeof(uint32_t));
	if (s_m == M_SPACEFEV)
		draw_spacefev();
	else
		draw_sheriff();
}
static void capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->vram, b.vram, sizeof(s_snap->vram));
	if (s_m == M_HELIFIRE)
		memcpy(s_snap->cram, b.cram, sizeof(s_snap->cram));
	s_snap->flip = b.flip;
	s_snap->mono = s_port_video >= 0 && (rbx_port_read(s_port_video) & 1);
	s_snap->red_screen = b.red_screen;
	s_snap->red_cannon = b.red_cannon;
	s_snap->color_mode = b.color_mode;
	s_snap->color_data = b.color_data;
	s_snap->mv = b.mv;
	s_snap->sc = b.sc;
	s_snap->frame = b.frame;
	memcpy(s_snap->pens, b.pens, sizeof(b.pens));
	s_snap->sun = s_port_pot[0] >= 0 ? (int)(rbx_port_read(s_port_pot[0]) & 0xff) : 0x50;
	s_snap->sea = s_port_pot[1] >= 0 ? (int)(rbx_port_read(s_port_pot[1]) & 0xff) : 0;
	rbx_video_frame_done();
}

// ---- the frame ----
static void set_irq(uint8_t vector)
{
	b.irq = vector;
	i8080_set_input(&s_cpu, I8080_INTR_LINE, b.inte ? 1 : 0);
}
static void n8_frame(void)
{
	rbx_audio.frame_mhz = s_frame_mhz;
	// (a frame from the vblank's start, as MAME's screen starts there: its frame ends with the visible lines drawn)
	for (int i = 0; i < s_lines; i++) {
		const int line = (VIS_Y0 + VIS_H + i) % s_lines;
		if (line == VIS_Y0) {   // the vblank's end (MAME's frame number counts them)
			if (s_m == M_HELIFIRE)
				hf_vblank_end();
			b.frame++;
		}
		if (line == 128)
			set_irq(0xcf);
		if (line == VIS_Y0 + VIS_H)
			set_irq(0xd7);
		b.cpu_done += i8080_run(&s_cpu, 128);   // (a line: 320 pixel clocks, 128 CPU clocks on both boards)
		if (b.red_cannon && b.cpu_done >= b.cannon_end)
			b.red_cannon = 0;
		b.smp_frac += (uint64_t)SND_RATE * 320;   // (the samples a line, exactly)
		const int n = (int)(b.smp_frac / s_pixclock);
		b.smp_frac -= (uint64_t)n * s_pixclock;
		snd_run(n);
	}
	capture();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void sn_setup(void)
{
	sn76477_init(&s_sn, SND_RATE);
	s_sn.attack_decay_cap = 1e-6;
	s_sn.attack_res = 20e3;
	s_sn.amplitude_res = 150e3;
	s_sn.feedback_res = 47e3;
	s_sn.vco_voltage = 0;
	s_sn.vco_cap = 1e-9;
	s_sn.vco_res = 1.5e6;
	s_sn.pitch_voltage = 0;
	if (s_m == M_SPACEFEV) {
		s_sn.noise_clock_res = 36e3;
		s_sn.noise_filter_res = 150e3;
		s_sn.noise_filter_cap = 1e-9;
		s_sn.decay_res = 1e6;
		s_sn.slf_cap = 47e-9;
		s_sn.slf_res = 1e6;
		s_sn.one_shot_cap = 47e-9;
		s_sn.one_shot_res = 820e3;
	} else {
		s_sn.noise_clock_res = 36e3;
		s_sn.noise_filter_res = 100e3;
		s_sn.noise_filter_cap = 1e-9;
		s_sn.decay_res = 620e3;
		s_sn.slf_cap = 47e-9;
		s_sn.slf_res = 1.5e6;
		s_sn.one_shot_cap = 47e-9;
		s_sn.one_shot_res = 560e3;
	}
	sn76477_start(&s_sn, 0, 0, 0, 1, 0, 0, 1);
}

static void n8_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	memset(&s_cpu, 0, sizeof(s_cpu.s));
	s_cpu.read = rd;
	s_cpu.write = wr;
	s_cpu.in = io_in;
	s_cpu.out = io_out;
	s_cpu.irq_ack = irq_ack;
	s_cpu.inte = inte_cb;
	i8080_init(&s_cpu, 0);
	for (int p = 0; p < 256; p++)
		s_cpu.rpage[p] = NULL;
	for (int p = 0; p < 0x40; p++)
		if ((uint32_t)p * 256 + 256 <= s_rom_size)
			s_cpu.rpage[p] = s_cpu.rpage[p + (s_m == M_HELIFIRE ? 0 : 0x80)] = s_rom + p * 256;
	for (int p = 0; p < 0x40; p++) {
		s_cpu.rpage[0x40 + p] = b.vram + p * 256;
		if (s_m != M_HELIFIRE)
			s_cpu.rpage[0xc0 + p] = b.vram + p * 256;
	}
	if (s_m == M_HELIFIRE)
		for (int p = 0; p < 0x20; p++)
			s_cpu.rpage[0xc0 + p] = b.cram + p * 256;
	i8080_reset(&s_cpu);
	mcs48_init(&s_mcu, MCS48_I8035);
	s_mcu.rom = s_snd_rom;
	s_mcu.rom_mask = 0x3ff;
	s_mcu.port_r = mcu_port_r;
	s_mcu.port_w = mcu_port_w;
	s_mcu.test_r = mcu_test_r;
	s_mcu.ext_r = mcu_ext_r;
	mcs48_reset(&s_mcu);
	if (s_m != M_HELIFIRE)
		sn_setup();
	b.dac_volume = 1.0;
	// (MAME's 8035 reset writes 0xff to P1 / P2: the DACs at full, HeliFire's volume attacking from full)
	b.dac_bit = 1;
	b.dac_data = 0xff;
	b.dac_phase = 1;
	b.dac_timing = -1e30;
	for (int i = 0; i < 8; i++)
		b.pens[i] = s_pal[i];
	delayed_sound_1(0);   // (machine_reset)
	delayed_sound_2(0);
	s_mix_n = 0;
}

static void n8_exit(void)
{
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int n8_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct n8_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_m = !strcmp(g->machine, "helifire") ? M_HELIFIRE : !strcmp(g->machine, "spacefev") ? M_SPACEFEV : M_SHERIFF;
	const int westgun2 = !strcmp(g->machine, "westgun2");
	s_lines = westgun2 ? 262 : 256;
	s_cpu_clock = westgun2 ? 1996800 : 2016000;
	s_pixclock = westgun2 ? 4992000 : 5040000;
	s_frame_mhz = (uint32_t)((uint64_t)s_pixclock * 1000 / (320u * (uint32_t)s_lines));
	s_snd_cycles = s_m == M_HELIFIRE ? 5000000 / 15 : 6000000 / 15;
	uint32_t snd_size = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_snd = rbx_region("soundboard:cpu", &snd_size);
	s_prom = s_m == M_HELIFIRE ? NULL : rbx_region("proms", &s_prom_size);
	if (!s_rom || !s_snd || (s_m != M_HELIFIRE && !s_prom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	memset(s_snd_rom, 0, sizeof(s_snd_rom));
	memcpy(s_snd_rom, s_snd, snd_size < sizeof(s_snd_rom) ? snd_size : sizeof(s_snd_rom));
	for (int i = 0; i < 8; i++)
		s_pal[i] = (i & 1 ? 0xff0000u : 0) | (i & 2 ? 0xff00u : 0) | (i & 4 ? 0xffu : 0);
	if (s_m == M_HELIFIRE)
		for (int i = 0; i < 0x100; i++) {
			const uint32_t level = (uint32_t)(int)(0xff * exp(-3 * i / 255.));
			s_pal[0x000 + 8 + i] = level;
			s_pal[0x100 + 8 + i] = 0xc000u | level;
			s_pal[0x200 + 8 + i] = level << 16;
			s_pal[0x300 + 8 + i] = level << 16 | 0xc000u;
		}
	uint8_t data = 0;
	for (int i = 0; i < 63; i++) {
		const uint8_t bit = (uint8_t)((data >> 6) ^ (data >> 7) ^ 1);
		data = (uint8_t)((data << 1) | (bit & 1));
		s_lsfr[i] = data;
	}
	static const char *const names[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++)
		s_port[i] = rbx_port_find(names[i]);
	s_port_video = rbx_port_find("VIDEO");
	s_port_pot[0] = rbx_port_find("POT0");
	s_port_pot[1] = rbx_port_find("POT1");
	s_mix_cap = SND_RATE / 50 + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_snap || rbx_audio_setup(SND_RATE) ||
	    rbx_video_setup(VIS_W, VIS_H, s_m == M_HELIFIRE ? 8 + 0x400 : 8)) {
		rbx_fail("%s: out of memory", g->set);
		n8_exit();
		return -1;
	}
	n8_reset();
	return 0;
}

static int n8_state(void *ctx, int load)
{
	i8080_state c = s_cpu.s;
	double sn[3] = { s_sn.decay_res, s_sn.vco_res, s_sn.vco_voltage };   // (the SN76477 pins the monostables set)
	int rc = 0;
	rc |= rbx_state_io(ctx, "i8080", &c, sizeof(c));
	rc |= rbx_state_io(ctx, "n8080", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= rbx_state_io(ctx, "n8080_snd", (uint8_t *)&s_mcu + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
	if (s_m != M_HELIFIRE) {
		rc |= rbx_state_io(ctx, "sn76477", (uint8_t *)&s_sn + SN76477_STATE_OFFSET, (uint32_t)SN76477_STATE_SIZE);
		rc |= rbx_state_io(ctx, "sn76477_pins", sn, sizeof(sn));
	}
	if (!rc && load) {
		s_cpu.s = c;
		s_sn.decay_res = sn[0];
		s_sn.vco_res = sn[1];
		s_sn.vco_voltage = sn[2];
	}
	return rc ? -1 : 0;
}

static int n8_save(void *ctx) { return n8_state(ctx, 0); }
static int n8_load(void *ctx) { return n8_state(ctx, 1); }
static int n8_supported(const char *machine)
{
	return !strcmp(machine, "spacefev") || !strcmp(machine, "sheriff") || !strcmp(machine, "westgun2") ||
	       !strcmp(machine, "helifire");
}

const rbx_driver rbx_drv_n8080 = { "Nintendo 8080", n8_init, n8_exit, n8_reset, n8_frame, n8_save, n8_load,
                                   n8_supported, n8_render, NULL };
