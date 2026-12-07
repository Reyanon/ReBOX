/*  Exidy 'Universal' Game Board V1: Circus / Acrobat TV, Springboard, Robot Bowl, Trapeze, Crash, Smash, Rip Cord.
    Ported from MAME src/mame/exidy/circus.cpp, circus_v.cpp and circus_a.cpp (BSD-3-Clause, copyright-holders: Mike
    Coates).
    A 6502 at 705.6 kHz; a 32 x 32 tilemap of 8 x 8 1bpp characters, one 16 x 16 (Robot Bowl: 8 x 8) sprite whose
    pixels over lit ones raise the IRQ (Circus, Trapeze, Rip Cord: drawn line by line as MAME's VIDEO_UPDATE_SCANLINE;
    a paddle read clears it), the lines the sync generator / PROMs draw; Crash takes its IRQ at the vblank's start and
    end. Sound: MAME's sample sets (samples/<set>.zip, silent without, as MAME) and the 1-bit music DAC through its
    discrete filters (Crash also its 555 beeper), muted while bit 7 of the sound / clown register is set.
    248 x 256 of 336 x 280 at 5.6445 MHz.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/samples.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 248
#define VIS_H 256
#define LINES 280
#define LINE_CYCLES 42             // (336 pixel clocks at 11.289 MHz / 2; the CPU at 11.289 MHz / 16)
#define FRAME_MHZ 59997            // 5.6445 MHz / (336 x 280)
#define SND_RATE 48000
#define NSAMP 5

enum { M_CIRCUS, M_TRAPEZE, M_ROBOTBWL, M_CRASH, M_RIPCORD };
static int s_m;
static uint8_t *s_rom, *s_gfx1, *s_gfx2;
static uint32_t s_rom_size, s_gfx1_size, s_gfx2_size;
static int s_port_in, s_port_dsw, s_port_paddle;
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];
static double s_dt;

static struct ci_state {
	uint8_t ram[0x200], vram[0x400];
	uint8_t clown_x, clown_y, clown_z, irq, vblank, mute;
	uint8_t music;                 // (the discrete music input bit as written)
	uint8_t beep_trig;             // (Crash: the beeper's one-shot trigger pulse)
	double f1, f2, f3, f4;         // (the discrete filters' capacitor voltages)
	double beep_left, beep_cap;    // (Crash: the one-shot's time left, the astable's cap voltage)
	uint8_t beep_ff;               // (Crash: the astable's flip-flop)
	uint32_t smp_pos[NSAMP];
	uint8_t smp_on[NSAMP];
	uint64_t snd_done;             // (samples made since the reset)
	int64_t cpu_base, cpu_zero;     // (the frame's first clock, the reset's)
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint8_t *s_bitmap;          // (the frame drawn on the emulation side: the sprite's collisions read it)
static uint8_t *s_snap;

// ---- sound ----
static double rc_k(double rc) { return 1.0 - exp(-s_dt / rc); }
static double disc_step(void)
{
	double out = 0;
	if (s_m == M_ROBOTBWL) {   // INPUTX_LOGIC(30000), RC 10k / 0.47u, CR 32k / 0.1u
		const double in = b.music ? 30000.0 : 0.0;
		b.f1 += (in - b.f1) * rc_k(10e3 * 0.47e-6);
		b.f2 += (b.f1 - b.f2) * rc_k(32e3 * 0.1e-6);
		out = (b.f1 - b.f2) * 1.0;
	} else if (s_m == M_CRASH) {
		// music: MULTADD(bit, R63 = 90 % of 0 .. 5 x 100 / 147 - 0.5, + 0.5); the beeper: a 555 one-shot (22k, 0.47u,
		// not retriggered while running) enabling a 555 astable (4.7k, 4.7k, 0.1u; reset to an empty cap while off) at
		// 5 V, high 3.8 V, x R39 (40 %); MIXER2 resistor 22k / 5k (rF 100k) through 0.1u input caps, cAmp 0.1u
		// (100k), gain 10000
		const double r63 = 0.9 * (5.0 * 100e3 / 147e3 - 0.5), r39 = 0.4;
		const double music = (b.music ? 1.0 : 0.0) * r63 + 0.5;
		if (b.beep_trig) {
			if (b.beep_left <= 0)
				b.beep_left = 22e3 * 0.47e-6 * log(3.0);
			b.beep_trig = 0;
		}
		double beep = 0;
		if (b.beep_left > 0) {
			b.beep_left -= s_dt;
			const double tc = (4.7e3 + 4.7e3) * 0.1e-6, td = 4.7e3 * 0.1e-6, th = 5.0 * 2 / 3, tr = 5.0 / 3;
			double dt = s_dt;
			while (dt > 0) {
				if (b.beep_ff) {
					const double nx = b.beep_cap + (5.0 - b.beep_cap) * (1.0 - exp(-dt / tc));
					if (nx >= th) {
						dt -= tc * log((5.0 - b.beep_cap) / (5.0 - th));
						b.beep_cap = th;
						b.beep_ff = 0;
					} else {
						b.beep_cap = nx;
						dt = 0;
					}
				} else {
					const double nx = b.beep_cap * exp(-dt / td);
					if (nx <= tr) {
						dt -= td * log(b.beep_cap / tr);
						b.beep_cap = tr;
						b.beep_ff = 1;
					} else {
						b.beep_cap = nx;
						dt = 0;
					}
				}
			}
			beep = b.beep_ff ? 3.8 : 0.0;
		} else {
			b.beep_ff = 1;
			b.beep_cap = 0;
		}
		beep *= r39;
		const double g1 = 1 / 22e3, g2 = 1 / 5e3, gf = 1 / 100e3;
		b.f1 += (music - b.f1) * rc_k(0.1e-6 / (g1 + gf));   // (the input caps)
		b.f2 += (beep - b.f2) * rc_k(0.1e-6 / (g2 + gf));
		double v = ((music - b.f1) * g1 + (beep - b.f2) * g2) / (g1 + g2 + gf);
		b.f3 += (v - b.f3) * rc_k(100e3 * 0.1e-6);   // (cAmp)
		v -= b.f3;
		out = v * 10000.0 * 0.80;
	} else {   // circus, ripcord: INPUTX_NOT(20000), CR 50k / 0.1u
		const double in = b.music ? 0.0 : 20000.0;
		b.f1 += (in - b.f1) * rc_k(50e3 * 0.1e-6);
		out = (in - b.f1) * 0.50;
	}
	return out / 32768.0;
}
static void snd_step(void)
{
	double out = disc_step();
	int32_t s = 0;
	for (int i = 0; i < NSAMP; i++)
		if (b.smp_on[i]) {
			if (s_samp[i] && b.smp_pos[i] < s_samp_len[i])
				s += s_samp[i][b.smp_pos[i]++];
			else
				b.smp_on[i] = 0;
		}
	out += s * 0.80 / 32768.0;
	if (b.mute)
		out = 0;
	if (s_mix_n < s_mix_cap)
		s_mix[s_mix_n++] = (int32_t)(out * 32767.0);
}
static void snd_sync(void)
{
	const uint64_t want = (uint64_t)(s_cpu.cycles - b.cpu_zero) * (SND_RATE * 2) / 1411125;   // (705562.5 Hz)
	while (b.snd_done < want) {
		snd_step();
		b.snd_done++;
	}
}
static void sample_start(int ch)
{
	b.smp_on[ch] = 1;
	b.smp_pos[ch] = 0;
}
static void sound_w(uint8_t data)
{
	snd_sync();
	if (s_m == M_ROBOTBWL) {
		if (data & 0x40) sample_start(0);   // hit
		if (data & 0x20) sample_start(1);   // roll
		if (data & 0x10) sample_start(2);   // ball drop
		b.music = (data & 0x08) != 0;       // footsteps
		if (data & 0x02) sample_start(3);   // demerit
		if (data & 0x01) sample_start(4);   // reward
	} else {
		switch ((data & 0x70) >> 4) {
		case 0: b.music = 0; break;
		case 1: b.music = 1; break;
		case 2: sample_start(0); break;   // pop / crash / splash
		case 3: if (s_m == M_CRASH) b.beep_trig = 1; break;
		case 4: if (s_m != M_CRASH) sample_start(1); break;   // miss / scream
		case 5: if (s_m == M_CRASH) b.beep_trig = 1; break;
		case 6: if (s_m != M_CRASH) sample_start(2); break;   // bounce / chute
		case 7: if (s_m == M_RIPCORD) sample_start(3); break;   // whistle
		}
	}
	b.mute = (data & 0x80) != 0;   // (system_mute)
}

// ---- the CPU ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0; }
static uint8_t rd(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x1000) return b.ram[a & 0x1ff];
	if (a < 0x2000) return s_rom[(a - 0x1000) % s_rom_size];
	if (a >= 0x4000 && a < 0x6000) return b.vram[a & 0x3ff];
	if (a >= 0xa000 && a < 0xc000) return portv(s_port_in);
	if (a >= 0xc000 && a < 0xd000) return portv(s_port_dsw);
	if (a >= 0xd000 && a < 0xe000) {   // paddle_r: also clears the IRQ
		b.irq = 0;
		m6502_set_irq(&s_cpu, 0);
		return portv(s_port_paddle);
	}
	if (a >= 0xe000) return s_rom[(a & 0xfff) % s_rom_size];
	return 0;
}
static void wr(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0x1000) b.ram[a & 0x1ff] = v;
	else if (a >= 0x2000 && a < 0x3000) b.clown_x = v;
	else if (a >= 0x3000 && a < 0x4000) b.clown_y = v;
	else if (a >= 0x4000 && a < 0x6000) b.vram[a & 0x3ff] = v;
	else if (a >= 0x8000 && a < 0xa000) {   // clown_z_w: the sound, the amplifier, the clown's image
		sound_w(v);
		b.clown_z = v;
	}
}

// ---- drawing (on the emulation side: the sprite's collisions raise the IRQ) ----
static void draw_line(int y, int x1, int y1, int x2, int y2, int dotted)   // (line y of MAME's draw_line)
{
	const int skip = dotted ? 2 : 1;
	uint8_t *row = s_bitmap + y * 256;
	if (x1 == x2) {
		if (x1 >= 0 && x1 < VIS_W && y >= y1 && y <= y2 && (y2 - y) % skip == 0)
			row[x1] = 1;
	} else if (y1 == y) {
		for (int c = x2; c >= x1; c -= skip)
			if (c >= 0 && c < VIS_W)
				row[c] = 1;
	}
}
static void draw_box(int y, int x, int y0)
{
	const int ex = x + 24, ey = y0 + 26;
	draw_line(y, x, y0, ex, y0, 0);
	draw_line(y, x, ey, ex, ey, 0);
	draw_line(y, x, y0, x, ey, 0);
	draw_line(y, ex, y0, ex, ey, 0);
	const int ey2 = y0 + 10;
	draw_line(y, x + 8, ey2, ex, ey2, 0);
	draw_line(y, x + 8, y0, x + 8, ey2, 0);
	draw_line(y, x + 16, y0, x + 16, ey2, 0);
}
static int draw_row(int y)   // one line of the screen; 1 = the sprite hit a lit pixel
{
	uint8_t *row = s_bitmap + y * 256;
	for (int x = 0; x < VIS_W; x++) {   // the tilemap
		const uint8_t code = b.vram[(y >> 3) * 32 + (x >> 3)];
		const uint32_t o = (uint32_t)code * 8 + (uint32_t)(y & 7);
		row[x] = o < s_gfx1_size ? (s_gfx1[o] >> (7 - (x & 7))) & 1 : 0;
	}
	switch (s_m) {
	case M_CIRCUS:   // draw_fg
		draw_line(y, 0, 16, 255, 16, 0);
		draw_line(y, 0, 248, 255, 248, 1);
		draw_line(y, 0, 16, 0, 255, 0);
		draw_line(y, 247, 16, 247, 255, 0);
		draw_line(y, 0, 136, 17, 136, 0);
		draw_line(y, 231, 136, 248, 136, 0);
		draw_line(y, 0, 192, 17, 192, 0);
		draw_line(y, 231, 192, 248, 192, 0);
		break;
	case M_RIPCORD:
		draw_line(y, 0, 16, 255, 16, 0);
		draw_line(y, 0, 16, 0, 255, 0);
		draw_line(y, 247, 16, 247, 255, 0);
		break;
	case M_ROBOTBWL:
		for (int offs = 15; offs <= 63; offs += 24) {
			draw_box(y, offs, 31);
			draw_box(y, offs, 63);
			draw_box(y, offs, 95);
			draw_box(y, offs + 152, 31);
			draw_box(y, offs + 152, 63);
			draw_box(y, offs + 152, 95);
		}
		draw_box(y, 39, 127);
		draw_line(y, 39, 137, 47, 137, 0);
		draw_box(y, 39 + 152, 127);
		draw_line(y, 39 + 152, 137, 47 + 152, 137, 0);
		draw_line(y, 103, 17, 103, 205, 0);
		draw_line(y, 111, 17, 111, 203, 1);
		draw_line(y, 152, 17, 152, 205, 0);
		draw_line(y, 144, 17, 144, 203, 1);
		break;
	}
	// draw_sprite: Circus' clown 16 x 16 (16 of them), Robot Bowl's ball 8 x 8 (one)
	const int w = s_m == M_ROBOTBWL ? 8 : 16, h = w;
	const int n = s_m == M_ROBOTBWL ? 1 : (int)(s_gfx2_size / 32);
	if (!n)
		return 0;
	const int code = b.clown_z % n;
	const int cx = 256 - b.clown_y - w, cy = 256 - b.clown_x - h;
	int hit = 0;
	for (int sy = 0; sy < h; sy++) {
		const uint8_t dy = (uint8_t)(cy + sy - 1);
		if (dy != y)
			continue;
		for (int sx = 0; sx < w; sx++) {
			const uint8_t dx = (uint8_t)(cx + sx);
			if (dx >= VIS_W)
				continue;
			int pixel;
			if (w == 8)
				pixel = (s_gfx2[(uint32_t)sy % s_gfx2_size] >> (7 - sx)) & 1;
			else {
				const uint32_t o = (uint32_t)code * 32 + (sx < 8 ? 0 : 16) + (uint32_t)sy;
				pixel = (s_gfx2[o] >> (7 - (sx & 7))) & 1;
			}
			if (pixel) {
				if (row[dx])
					hit = 1;
				row[dx] = 1;
			}
		}
	}
	return hit;
}
static int scanline_mode(void) { return s_m == M_CIRCUS || s_m == M_TRAPEZE || s_m == M_RIPCORD; }

static void ci_render(void)
{
	rbx_video.palette[0] = 0;
	rbx_video.palette[1] = 0xffffff;
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VIS_H; y++)
		for (int x = 0; x < VIS_W; x++)
			bm[y * rbx_video.pitch + x] = s_snap[y * 256 + x];
}

// ---- the frame ----
static void ci_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// (from the vblank's start, as MAME's screen starts there)
	for (int i = 0; i < LINES; i++) {
		const int line = (VIS_H + i) % LINES;
		const uint8_t vb = line >= VIS_H;
		if (vb != b.vblank) {
			b.vblank = vb;
			rbx_port_custom(s_port_dsw, 0x80, vb ? 0x80 : 0);
			if (s_m == M_CRASH) {   // (vblank-in and -out IRQ)
				b.irq = 1;
				m6502_set_irq(&s_cpu, 1);
			}
		}
		if (line < VIS_H && scanline_mode() && draw_row(line)) {
			b.irq = 1;
			m6502_set_irq(&s_cpu, 1);
		}
		m6502_run_until(&s_cpu, b.cpu_base + (int64_t)(i + 1) * LINE_CYCLES);
		snd_sync();
	}
	b.cpu_base += (int64_t)LINES * LINE_CYCLES;
	if (!scanline_mode())
		for (int y = 0; y < VIS_H; y++)
			draw_row(y);
	rbx_video_wait_idle();
	memcpy(s_snap, s_bitmap, 256 * VIS_H);
	rbx_video_frame_done();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void ci_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	for (int i = 0; i < 0x100; i++)   // (machine_start: the RAM's fill the games rely on)
		b.ram[i * 2 + 1] = 0xf0;
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = rd;
	s_cpu.write = wr;
	for (int p = 0; p < 0x10; p++)
		s_cpu.rpage[p] = s_cpu.wpage[p] = b.ram + (p & 1) * 256;
	for (int p = 0; p < 0x10; p++)
		if ((uint32_t)p * 256 + 256 <= s_rom_size)
			s_cpu.rpage[0x10 + p] = s_cpu.rpage[0xe0 + p] = s_cpu.rpage[0xf0 + p] = s_rom + p * 256;
	for (int p = 0; p < 0x20; p++) {
		s_cpu.rpage[0x40 + p] = b.vram + (p & 3) * 256;
		s_cpu.wpage[0x40 + p] = b.vram + (p & 3) * 256;
	}
	m6502_reset(&s_cpu);
	b.cpu_base = b.cpu_zero = s_cpu.cycles;
	b.vblank = s_m == M_CRASH ? 0 : 1;   // (Crash: the screen starts visible, so the first vblank-in raises the IRQ)
	rbx_port_custom(s_port_dsw, 0x80, b.vblank ? 0x80 : 0);
	memset(s_bitmap, 0, 256 * VIS_H);
	s_mix_n = 0;
}

static void ci_exit(void)
{
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_mix);
	s_mix = NULL;
	free(s_bitmap);
	s_bitmap = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int ci_init(const rbx_game *g)
{
	static const char *const names[5][NSAMP] = {
		{ "pop", "miss", "bounce", NULL, NULL },
		{ "pop", "miss", "bounce", NULL, NULL },
		{ "hit", "roll", "balldrop", "demerit", "reward" },
		{ "crash", NULL, NULL, NULL, NULL },
		{ "splash", "scream", "chute", "whistle", NULL },
	};
	static const char *const sets[5] = { "circus", "circus", "robotbwl", "crash", "ripcord" };
	if (!s_bp && !(s_bp = (struct ci_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_m = !strcmp(g->set, "trapeze") ? M_TRAPEZE : !strcmp(g->machine, "robotbwl") ? M_ROBOTBWL :
	      !strcmp(g->machine, "crash") ? M_CRASH : !strcmp(g->machine, "ripcord") ? M_RIPCORD : M_CIRCUS;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx1 = rbx_region("gfx1", &s_gfx1_size);
	s_gfx2 = rbx_region("gfx2", &s_gfx2_size);
	if (!s_rom || !s_gfx1 || !s_gfx2 || !s_rom_size || !s_gfx2_size) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_port_in = rbx_port_find("INPUTS");
	s_port_dsw = rbx_port_find("DSW");
	s_port_paddle = rbx_port_find("PADDLE");
	s_dt = 1.0 / SND_RATE;
	s_mix_cap = SND_RATE / 50 + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_bitmap = (uint8_t *)calloc(256 * VIS_H, 1);
	s_snap = (uint8_t *)calloc(256 * VIS_H, 1);
	if (!s_mix || !s_bitmap || !s_snap || rbx_audio_setup(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 2)) {
		rbx_fail("%s: out of memory", g->set);
		ci_exit();
		return -1;
	}
	rbx_zip *z = rbx_samples_open(g->parent && s_m != M_TRAPEZE ? g->parent : sets[s_m]);
	if (!z && g->parent)
		z = rbx_samples_open(sets[s_m]);
	for (int i = 0; z && i < NSAMP; i++)
		if (names[s_m][i])
			s_samp[i] = rbx_sample_load(z, names[s_m][i], SND_RATE, &s_samp_len[i]);
	if (z)
		rbx_zip_close(z);
	ci_reset();
	return 0;
}

static int ci_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "circus", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	if (!rc && load) {
		memcpy(&s_cpu, &c, M6502_STATE_SIZE);
		rbx_port_custom(s_port_dsw, 0x80, b.vblank ? 0x80 : 0);
	}
	return rc ? -1 : 0;
}

static int ci_save(void *ctx) { return ci_state(ctx, 0); }
static int ci_load(void *ctx) { return ci_state(ctx, 1); }
static int ci_supported(const char *machine)
{
	return !strcmp(machine, "circus") || !strcmp(machine, "robotbwl") || !strcmp(machine, "crash") ||
	       !strcmp(machine, "ripcord");
}

const rbx_driver rbx_drv_circus = { "Exidy Universal Game Board", ci_init, ci_exit, ci_reset, ci_frame, ci_save,
                                    ci_load, ci_supported, ci_render, NULL };
