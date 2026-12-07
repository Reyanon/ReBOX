/*  Centuri / Pacific Polytechnical Killer Comet hardware, ported from MAME src/mame/alliedleisure/killcom.cpp, killcom.h
    (license BSD-3-Clause, copyright-holders: Chris Moore).
    Two 6502s: the main one with three 6522 VIAs (video, I/O, the sound interface; machine/via6522.c), the sound one with
    a 6532 RIOT (machine/mos6532.c) and an AY-3-8910. The video is a 256 x 256 x 3-bit bitmap drawn one pixel per VIA 1
    CA2 trigger (killcom_state::video_command_trigger_w); HBLANK drives VIA 1 PB6, VBLANK its CA1.
    Machines: killcom (3.579545 MHz / 4), leprechn (4 MHz / 4, the video status read back, the command in PB3-PB5, the 4K
    sound ROM) and piratetr (leprechn without VIA 1 at A4).
    MAME's partial screen updates (update_now before each pixel write and clear) are followed by taking each row of the
    bitmap when the beam leaves it (hpos 256).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../machine/via6522.h"
#include "../../machine/mos6532.h"
#include "../../sound/ay8910.h"

#include <stdlib.h>
#include <string.h>

#define HTOTAL 352
#define VTOTAL 280
#define VIS 256
#define PIXCLOCK 5834400   // 11.6688 MHz / 2
#define MIX_CAP 4096
#define SLICE 8

enum { M_KILLCOM, M_LEPRECHN, M_PIRATETR };

static struct {
	uint8_t ram[0x400];
	int64_t pix;   // pixel clocks since reset
	uint8_t current_port, audio_reset, audio_held;
	uint8_t video_x, video_y, video_command, video_command_trigger, video_data, video_previous;
	uint8_t state_end;
} *t;

static int s_mach;
static uint32_t s_num, s_den;   // CPU clocks per pixel clock
static uint8_t *s_rom, *s_srom;
static uint32_t s_rom_size, s_srom_size;
static uint8_t *s_vram;   // 64K
static uint8_t *s_snap;   // the rows as the beam left them
static m6502_t s_main, s_snd;
static via6522_t s_via[3];
static mos6532_t s_riot;
static ay8910_t s_ay;
static int s_port_in[4], s_port_dsw[4];
static int32_t s_mix[MIX_CAP];
static int s_mix_n;
static uint8_t s_zero[0x100];

static uint8_t port(int i) { return i >= 0 ? (uint8_t)rbx_port_read(i) : 0xff; }

// ---- VIA 1: video ----
static void video_command_trigger_w(void *u, int state)
{
	(void)u;
	if (state && !t->video_command_trigger) {
		switch (t->video_command) {
		case 0:   // draw a pixel, the X / Y registers adjusted first
			if (t->video_data & 0x10)
				t->video_x = (uint8_t)(t->video_data & 0x40 ? t->video_x - 1 : t->video_x + 1);
			if (t->video_data & 0x20)
				t->video_y = (uint8_t)(t->video_data & 0x80 ? t->video_y - 1 : t->video_y + 1);
			t->video_previous = s_vram[t->video_y << 8 | t->video_x];
			s_vram[t->video_y << 8 | t->video_x] = t->video_data & 7;
			break;
		case 1: t->video_x = t->video_data; break;
		case 2: t->video_y = t->video_data; break;
		case 3: memset(s_vram, t->video_data & 7, 0x10000); break;
		}
	}
	t->video_command_trigger = (uint8_t)state;
}
static void video_data_w(void *u, uint8_t d) { (void)u; t->video_data = d; }
static void video_command_w(void *u, uint8_t d)
{
	(void)u;
	t->video_command = (uint8_t)((s_mach == M_KILLCOM ? d : d >> 3) & 7);   // (leprechn: .rshift(3))
}
static uint8_t video_status_r(void *u)
{
	(void)u;
	return s_mach == M_KILLCOM ? 0xff : (uint8_t)(0xf8 | t->video_previous);   // (leprechn_videoram_r)
}

// ---- VIA 2: I/O ----
static uint8_t io_port_r(void *u)
{
	(void)u;
	uint8_t d = 0xff;
	for (int i = 0; i < 4; i++)
		if ((t->current_port >> i) & 1)
			d &= port(s_port_in[i]);
	for (int i = 0; i < 2; i++)
		if ((t->current_port >> (i ^ 7)) & 1)
			d &= port(s_port_dsw[i]);
	return d;
}
static void io_select_w(void *u, uint8_t d) { (void)u; t->current_port = d; }

// ---- VIA 3: the sound board ----
static void audio_cmd_w(void *u, uint8_t d) { (void)u; mos6532_pa_w(&s_riot, d, 0x7f); }
static void audio_trigger_w(void *u, int s) { (void)u; mos6532_pa_w(&s_riot, (uint8_t)(s ? 0x80 : 0), 0x80); }
static void audio_reset_w(void *u, int s)
{
	(void)u;
	if (s && !t->audio_reset) {
		ay8910_reset(&s_ay);
		mos6532_reset(&s_riot, s_snd.cycles);
	}
	t->audio_reset = (uint8_t)s;
	if (!s)
		t->audio_held = 1;   // (the reset line asserted)
	else if (t->audio_held) {
		t->audio_held = 0;
		m6502_reset(&s_snd);
	}
}
static void riot_pb_w(void *u, uint8_t d) { (void)u; via6522_write_pb(&s_via[2], d); }
static void main_irq(void *u, int s)
{
	(void)u;
	(void)s;
	m6502_set_irq(&s_main, via6522_irq(&s_via[0]) || via6522_irq(&s_via[1]) || via6522_irq(&s_via[2]));
}
static void snd_irq(void *u, int s) { (void)u; m6502_set_irq(&s_snd, s); }

// ---- memory ----
static int via_at(uint16_t a)   // the VIA at a (-1: none)
{
	if ((a & 0xc000) != 0)
		return -1;
	const int n = ((a >> 11) & 7) - 4;   // 0x2000, 0x2800, 0x3000
	if (n < 0 || n > 2)
		return -1;
	if (n == 0 && s_mach == M_PIRATETR && (a & 0x10))   // (piratetr_main_map: A4 unmapped)
		return -1;
	return n;
}

static uint8_t main_read(void *u, uint16_t a)
{
	(void)u;
	const int n = via_at(a);
	return n >= 0 ? via6522_read(&s_via[n], a & 15, s_main.cycles) : 0;
}

static void main_write(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	const int n = via_at(a);
	if (n >= 0)
		via6522_write(&s_via[n], a & 15, d, s_main.cycles);
}

static uint8_t snd_read(void *u, uint16_t a)
{
	(void)u;
	if ((a & 0xe800) == 0x0000)   // (RAM 0000-007f, mirror 1780)
		return s_riot.ram[a & 0x7f];
	if ((a & 0xe800) == 0x0800)
		return mos6532_io_r(&s_riot, a & 0x1f, s_snd.cycles);
	if ((a & 0xe003) == 0xa001)
		return ay8910_data_r(&s_ay);
	return 0;
}

static void snd_write(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	if ((a & 0xe800) == 0x0000)   // (RAM 0000-007f, mirror 1780)
		s_riot.ram[a & 0x7f] = d;
	else if ((a & 0xe800) == 0x0800)
		mos6532_io_w(&s_riot, a & 0x1f, d, s_snd.cycles);
	else if ((a & 0xe003) == 0xa000)
		ay8910_address_w(&s_ay, d);
	else if ((a & 0xe003) == 0xa002)
		ay8910_data_w(&s_ay, d);
}

static uint8_t ay_port_a(void *u) { (void)u; return port(s_port_dsw[2]); }
static uint8_t ay_port_b(void *u) { (void)u; return port(s_port_dsw[3]); }

static void map_cpus(void)
{
	for (int p = 0; p < 256; p++) {
		const uint32_t a = (uint32_t)p << 8;
		s_main.rpage[p] = a < 0x800 ? t->ram + (a & 0x300) : a >= 0x8000 ? s_rom + a : (a & 0xc000) == 0 && a >= 0x2000 ? NULL : s_zero;
		s_main.wpage[p] = a < 0x800 ? t->ram + (a & 0x300) : NULL;
		const uint32_t mask = s_mach == M_KILLCOM ? 0x7ff : 0xfff;
		s_snd.rpage[p] = (a & 0xe000) == 0xe000 ? s_srom + 0xe000 + (a & mask) : (a & 0xe000) == 0x0000 || (a & 0xe000) == 0xa000 ? NULL : s_zero;
		s_snd.wpage[p] = NULL;
	}
}

// ---- running ----
static int64_t cpu_at(int64_t pix) { return pix * s_num / s_den; }

static void run_slice(int64_t target);

static void run_to(int64_t target)   // (both CPUs in slices of a few clocks: the sound handshake through VIA 3 / RIOT)
{
	for (int64_t s = s_main.cycles; s < target;) {
		s += SLICE;
		if (s > target)
			s = target;
		run_slice(s);
	}
}

static void run_slice(int64_t target)
{
	while (s_main.cycles < target) {
		int64_t next = via6522_next_event(&s_via[0]);
		for (int i = 1; i < 3; i++)
			if (via6522_next_event(&s_via[i]) < next)
				next = via6522_next_event(&s_via[i]);
		if (next > target || next <= s_main.cycles)
			next = target;
		m6502_run_until(&s_main, next);
		for (int i = 0; i < 3; i++)
			via6522_update(&s_via[i], s_main.cycles);
	}
	while (s_snd.cycles < target) {
		const int64_t from = s_snd.cycles;
		int64_t next = mos6532_next_event(&s_riot);
		if (next > target || next <= s_snd.cycles)
			next = target;
		if (t->audio_held)
			s_snd.cycles = next;
		else
			m6502_run_until(&s_snd, next);
		mos6532_update(&s_riot, s_snd.cycles);
		s_mix_n += ay8910_render(&s_ay, (uint32_t)(s_snd.cycles - from) * 2, s_mix + s_mix_n, MIX_CAP - s_mix_n);
	}
}

static void kc_render(void)
{
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VIS; y++) {
		const uint8_t *s = s_snap + (y << 8);
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS; x++)
			d[x] = s[x];
	}
}

static void kc_frame(void)
{
	for (int y = 0; y < VTOTAL; y++) {
		via6522_set_pb_line(&s_via[0], 6, 0);   // (hblank_callback: PB6 low at hpos 0)
		if (y == VIS) {   // VBLANK to CA1
			via6522_write_ca1(&s_via[0], 1);
			rbx_video_wait_idle();
			rbx_video_frame_done();
		} else if (y == 0)
			via6522_write_ca1(&s_via[0], 0);
		run_to(cpu_at(t->pix + VIS));
		if (y < VIS) {   // (the row as the beam leaves it)
			if (y == 0)
				rbx_video_wait_idle();
			memcpy(s_snap + (y << 8), s_vram + (y << 8), VIS);
		}
		via6522_set_pb_line(&s_via[0], 6, 1);
		t->pix += HTOTAL;
		run_to(cpu_at(t->pix));
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, (size_t)s_mix_n * sizeof(s_mix[0]));   // (ay8910_render adds to the buffer)
	s_mix_n = 0;
}

static void setup_devices(void)
{
	m6502_init(&s_main, M6502_NMOS);
	s_main.read = main_read;
	s_main.write = main_write;
	m6502_init(&s_snd, M6502_NMOS);
	s_snd.read = snd_read;
	s_snd.write = snd_write;
	map_cpus();
	for (int i = 0; i < 3; i++) {
		via6522_init(&s_via[i], 0);
		s_via[i].irq_cb = main_irq;
	}
	s_via[0].out_a_cb = video_data_w;
	s_via[0].out_b_cb = video_command_w;
	s_via[0].in_b_cb = video_status_r;
	s_via[0].ca2_cb = video_command_trigger_w;
	s_via[1].in_a_cb = io_port_r;
	s_via[1].out_b_cb = io_select_w;
	s_via[2].out_a_cb = audio_cmd_w;
	s_via[2].ca2_cb = audio_trigger_w;
	s_via[2].cb2_cb = audio_reset_w;
	mos6532_init(&s_riot);
	s_riot.pb_out_cb = riot_pb_w;
	s_riot.irq_cb = snd_irq;
}

static void kc_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	memset(s_vram, 0, 0x10000);
	memset(s_snap, 0, 0x10000);
	s_mix_n = 0;
	memset(s_mix, 0, sizeof(s_mix));
	setup_devices();
	ay8910_reset(&s_ay);
	m6502_reset(&s_main);
	m6502_reset(&s_snd);
	for (int i = 0; i < 3; i++)
		via6522_reset(&s_via[i]);
	mos6532_reset(&s_riot, 0);
}

static void kc_exit(void)
{
	rbx_video_wait_idle();
	free(t);
	t = NULL;
	free(s_vram);
	s_vram = NULL;
	free(s_snap);
	s_snap = NULL;
}

static int find_machine(const char *m)
{
	static const char *const names[] = { "killcom", "leprechn", "piratetr" };
	for (int i = 0; i < 3; i++)
		if (!strcmp(m, names[i]))
			return i;
	return -1;
}

static int kc_init(const rbx_game *g)
{
	s_mach = find_machine(g->machine);
	if (s_mach < 0) {
		rbx_fail("%s: machine %s not emulated", g->set, g->machine);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("audiocpu", &s_srom_size);
	if (!s_rom || s_rom_size < 0x10000 || !s_srom || s_srom_size < 0x10000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_num = s_mach == M_KILLCOM ? 3579545 : 1000000;
	s_den = s_mach == M_KILLCOM ? 4u * PIXCLOCK : PIXCLOCK;
	t = calloc(1, sizeof(*t));
	s_vram = (uint8_t *)calloc(1, 0x10000);
	s_snap = (uint8_t *)calloc(1, 0x10000);
	if (!t || !s_vram || !s_snap) {
		kc_exit();
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	static const char *const in_names[4] = { "IN0", "IN1", "IN2", "IN3" };
	static const char *const dsw_names[4] = { "DSW0", "DSW1", "DSW2", "DSW3" };
	for (int i = 0; i < 4; i++) {
		s_port_in[i] = rbx_port_find(in_names[i]);
		s_port_dsw[i] = rbx_port_find(dsw_names[i]);
	}
	// AY: 3.579545 MHz / 2 (leprechn 4 MHz / 2), 0.33; 4 native samples per output sample
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, s_mach == M_KILLCOM ? 1789772 : 2000000, AY8910_LEGACY_OUTPUT, 84, 4, 0);
	s_ay.port_a_read = ay_port_a;
	s_ay.port_b_read = ay_port_b;
	if (rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS, VIS, 8)) {
		kc_exit();
		return -1;
	}
	for (int i = 0; i < 8; i++)   // RGB_3BIT
		rbx_video.palette[i] = (uint32_t)((i & 1 ? 0xff0000 : 0) | (i & 2 ? 0xff00 : 0) | (i & 4 ? 0xff : 0));
	kc_reset();
	return 0;
}

static int kc_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "killcom", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	rc |= rbx_state_io(ctx, "kc_vram", s_vram, 0x10000);
	rc |= rbx_state_io(ctx, "kc_main", &s_main, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "kc_snd", &s_snd, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "kc_via0", &s_via[0], VIA6522_STATE_SIZE);
	rc |= rbx_state_io(ctx, "kc_via1", &s_via[1], VIA6522_STATE_SIZE);
	rc |= rbx_state_io(ctx, "kc_via2", &s_via[2], VIA6522_STATE_SIZE);
	rc |= rbx_state_io(ctx, "kc_riot", &s_riot, MOS6532_STATE_SIZE);
	rc |= rbx_state_io(ctx, "kc_ay", &s_ay, ay8910_state_size());
	return rc ? -1 : 0;
}

static int kc_save(void *ctx) { return kc_state(ctx, 0); }
static int kc_load(void *ctx) { return kc_state(ctx, 1); }
static int kc_supported(const char *machine) { return find_machine(machine) >= 0; }

const rbx_driver rbx_drv_killcom = { "Centuri Killer Comet", kc_init, kc_exit, kc_reset, kc_frame, kc_save, kc_load,
                                     kc_supported, kc_render, NULL };
