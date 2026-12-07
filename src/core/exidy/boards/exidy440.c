/*  Exidy 440 (Crossbow, Cheyenne, Combat, Catch-22, Crackshot, Clay Pigeon, Chiller, Top Secret, Hit 'n Miss, Who Dunit,
    Showdown, Yukon). Ported from MAME 0.289 src/mame/exidy/exidy440.cpp, exidy440_v.cpp and exidy440_a.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles; the CVSD decoder after Zonn Moore and Neil Bradley's Retrocade one),
    with the parts of MAME's scheduler (src/emu/schedule.cpp, diexec.cpp; BSD-3-Clause, copyright-holders: Aaron Giles)
    and screen (src/emu/screen.cpp; BSD-3-Clause, copyright-holders: Aaron Giles) the board's timing needs.
    A 6809E at 1.62 MHz: a 320 x 240 bitmap of 4-bit pixels (written a byte = two pixels at a time on the line the
    scanline register selects), 40 16x16 sprites of 4 bits ORed over it (256 colours, two banks of 15-bit palette RAM),
    the light gun's beam FIRQs and the sprite collision FIRQs latched at their beam positions, banked ROM with an EEROM
    in its last bank. Sound: a 6809 at 811 kHz, an MC6844 DMA controller feeding four CVSD channels (two MC3418 at
    50.7 kHz, two MC3417 at 25.35 kHz) from 128 KB of sample ROM, left / right volumes: stereo at 50.7 kHz.
    This file is part of ReBOX. GPL-2.0-or-later.

    Timing as MAME's: the frame starts at vblank, and the two CPUs run in MAME's timeslices (the targets in attoseconds
    from the timers: vblank, line 0, the beam and collision timers, the sound manager's 50 Hz update; a write of an
    interrupt line, a sound command or a timer set first ends the running CPU's slice where MAME's synchronize does).
    The screen is drawn in MAME's partial updates (a sprite RAM write draws the lines up to the beam).
    The CVSD samples are decoded as they play (MAME decodes a sample whole when it starts: the same samples).
    Not done: the EEROM is not kept in a file (it starts cleared, as MAME's NVRAM without its file); the coin counter.
*/
#include "../../rbx.h"
#include "../../cpu/m6809/m6809.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

// ---- times (attoseconds) ----
#define AS_SEC 1000000000000000000LL
#define PX_AS 154092702169LL               // HZ_TO_ATTOSECONDS(6489600): the pixel
#define SCAN_AS (PX_AS * 416)              // a line (HTOTAL 416)
#define FRAME_AS (SCAN_AS * 260)           // a frame (VTOTAL 260)
#define MAIN_HZ 1622400                    // 12.9792 MHz / 8
#define AUD_HZ 811200                      // 12.9792 MHz / 4, the 6809's / 4
#define SND_TICK_AS 20000000000000000LL    // the sound manager's update, 50 Hz
#define SND_RATE 50700                     // the MC3418 clock: the stream
#define FPS_MHZ 60000
#define VIS_W 320
#define VBSTART 240                        // (the sprites wrap at the standard screen's bottom, Top Secret's too)

enum { M_EXIDY440, M_CLAYPIGN, M_SHOWDOWN, M_YUKON, M_TOPSECEX, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "exidy440:exidy440", "exidy440:claypign", "exidy440:showdown",
	"exidy440:yukon", "topsecex:topsecex" };
static int s_m;
static int s_vis_h;                        // 240, Top Secret 236
static uint8_t *s_rom, *s_arom, *s_samples;
static uint32_t s_rom_size, s_samples_size;
static int s_port_in[4], s_port_an0, s_port_an1, s_port_in4, s_port_hnm;
static uint8_t s_in3_last, s_whodunit;
static const uint8_t *s_pld[2];

static const uint8_t s_showdown_pld[2][0x18] = {
	{ 0x15,0x40,0xc1,0x8d,0x4c,0x84,0x0e,0xce, 0x52,0xd0,0x99,0x48,0x80,0x09,0xc9,0x45,
	  0xc4,0x8e,0x5a,0x92,0x18,0xd8,0x51,0xc0 },
	{ 0x11,0x51,0xc0,0x89,0x4d,0x85,0x0c,0xcc, 0x46,0xd2,0x98,0x59,0x91,0x08,0xc8,0x41,
	  0xc5,0x8c,0x4e,0x86,0x1a,0xda,0x50,0xd1 } };
static const uint8_t s_yukon_pld[2][0x18] = {
	{ 0x31,0x40,0xc1,0x95,0x54,0x90,0x16,0xd6, 0x62,0xe0,0xa5,0x44,0x80,0x05,0xc5,0x51,
	  0xd0,0x96,0x66,0xa2,0x24,0xe4,0x61,0xc0 },
	{ 0x21,0x61,0xc0,0x85,0x55,0x91,0x14,0xd4, 0x52,0xe2,0xa4,0x65,0xa1,0x04,0xc4,0x41,
	  0xd1,0x94,0x56,0x92,0x26,0xe6,0x60,0xe1 } };

static m6809_t s_main, s_aud;

// ---- the scheduler (MAME's device_scheduler::timeslice / execute_timers for these two CPUs) ----
enum { T_VBL, T_SCAN0, T_BEAM, T_SND, T_COLL, T_SYNC = T_COLL + 128, T_COUNT = T_SYNC + 16 };
enum { SY_NONE, SY_LINE, SY_CMD };         // a sync's kind: an input line's events, the sound command
enum { L_MAIN_IRQ, L_MAIN_FIRQ, L_AUD_IRQ, L_AUD_FIRQ };
typedef struct {
	int64_t expire;
	uint32_t seq;
	uint8_t on, kind;
	int16_t pad;
	int32_t param;
} e_timer;

// sound
typedef struct {
	int32_t active, address, counter, start_address, start_counter;
	uint8_t control, pad[3];
} m6844_ch;
typedef struct {
	int32_t offset, remaining;
	int32_t total, decoded, src;           // the sample's: bits, those decoded, its ROM address
	int32_t steps, has_base;
	double filter, integrator;
} cvsd_ch;

static struct e440_state {
	// scheduler
	int64_t base, local[2];
	int64_t abs_as;                        // the frame's start: abs_sec seconds + abs_as
	int32_t abs_sec;
	uint32_t seq;
	e_timer tm[T_COUNT];
	uint8_t line_pending[4], line_val[4];
	// main board
	uint8_t bank, firq_vblank, firq_beam, latched_x, firq_enable, firq_select, pal_io, pal_vis, beam_count;
	uint8_t topsecex_yscroll, pld_offset;
	int8_t pld_select;
	int32_t last_partial;                  // the screen's m_last_partial_scan
	uint32_t pens[512];                    // the palette's colours (0x00RRGGBB)
	// sound
	uint8_t sound_command, sound_command_ack, m6844_priority, m6844_interrupt, m6844_chain;
	uint8_t sound_volume[16], sound_banks[4];
	m6844_ch dma[4];
	cvsd_ch ch[4];
	int64_t snd_done;                      // stream samples made
	int64_t frame;
	uint8_t state_end;
} b;

static struct e440_mem {
	uint8_t image[0x2000], ram20[0xa00], ram30[0x1000], scanline, cmd_ram[0x20];
	uint8_t pal[1024];
	uint8_t video[256 * 256 * 2];
	uint8_t aram[0x2000];
	int32_t raw[4][64];                    // the CVSD decoders' history (the FIR's input)
	int16_t dec[4][2048];                  // decoded samples (by index & 2047)
} *s_mem;
#define DEC_MASK 2047

static uint8_t *s_bitmap;                  // VIS_W x s_vis_h pens
static struct snap {
	uint8_t px[VIS_W * 240];
	uint32_t pens[256];
} *s_snap;
static int32_t *s_mix;                     // a stream update's left / right
#define MIX_CAP 4096
static int16_t *s_out;                     // this frame's samples (left, right)
static int s_out_n;
#define OUT_CAP 4096

// the running CPU (-1 none), its cycles at the slice's start; the firing timer's time
static int s_exec = -1;
static int64_t s_exec_start;
static int s_in_cb;
static int64_t s_cb_time;
static int s_head = -2;                    // the first timer, cached (-2: to find)

static const int64_t s_period[2] = { AS_SEC / MAIN_HZ, AS_SEC / AUD_HZ };
static int s_shift[2];
static uint64_t s_divisor[2];

static inline m6809_t *cpu(int i) { return i ? &s_aud : &s_main; }

static int64_t now(void)
{
	if (s_in_cb)
		return s_cb_time;
	if (s_exec >= 0)
		return b.local[s_exec] + (cpu(s_exec)->cycles - s_exec_start) * s_period[s_exec];
	return b.base;
}

static int find_first(void)
{
	int best = -1;
	for (int i = 0; i < T_COUNT; i++) {
		const e_timer *t = &b.tm[i];
		if (!t->on)
			continue;
		if (best < 0 || t->expire < b.tm[best].expire ||
		    (t->expire == b.tm[best].expire && (int32_t)(t->seq - b.tm[best].seq) < 0))
			best = i;
	}
	return best;
}
static inline int first_timer(void)
{
	if (s_head == -2)
		s_head = find_first();
	return s_head;
}

// emu_timer::adjust (expire absolute, frame-relative): inserted as the head, the running CPU's slice ends
static void timer_set(int slot, int64_t expire, int32_t param)
{
	e_timer *t = &b.tm[slot];
	const int h = first_timer();
	t->expire = expire;
	t->param = param;
	t->on = 1;
	t->seq = b.seq++;
	if (h >= 0 && h != slot) {   // (the cached head stays valid unless this one goes before it)
		if (expire < b.tm[h].expire)
			s_head = slot;
	} else
		s_head = -2;
	if (first_timer() == slot && s_exec >= 0)
		cpu(s_exec)->stop = 1;
}

// synchronize(): a temporary timer at now
static void sync_add(int kind, int32_t param)
{
	for (int i = T_SYNC; i < T_COUNT; i++)
		if (!b.tm[i].on) {
			b.tm[i].kind = (uint8_t)kind;
			timer_set(i, now(), param);
			return;
		}
	rbx_log("exidy440: out of sync timers\n");
}

// set_input_line: queued, applied by a synchronize
static void set_line(int line, int state)
{
	b.line_val[line] = (uint8_t)(state != 0);
	if (!b.line_pending[line]) {
		b.line_pending[line] = 1;
		sync_add(SY_LINE, line);
	}
}


static int vpos(void)
{
	const int64_t d = now() + PX_AS / 2;
	const int v = (int)(d / SCAN_AS);   // (C's truncation, as MAME's attoseconds division)
	return (s_vis_h + v) % 260;
}

// screen_device::time_until_pos, as the absolute (frame-relative) time
static int64_t time_at_pos(int v, int h)
{
	v += 260 - s_vis_h;
	v %= 260;
	int64_t target = (int64_t)v * SCAN_AS + (int64_t)h * PX_AS;
	const int64_t cur = now();
	if (target <= cur + PX_AS / 2)
		target += FRAME_AS;
	while (target <= cur)
		target += FRAME_AS;
	return target;
}

// ---- sound: the MC6844 and the CVSD channels ----
static const int s_ch_bits[4] = { 4, 4, 3, 3 };
static double s_charge[2], s_decay[2], s_leak[2];   // (by frequency: 50700, 25350)

static void cvsd_constants(void)
{
	for (int k = 0; k < 2; k++) {
		const double f = k ? SND_RATE / 2 : SND_RATE;
		s_charge[k] = pow(exp(-1.0), 1.0 / ((18e3 * 0.33e-6) * f));
		s_decay[k] = pow(exp(-1.0), 1.0 / (((18e3 + 3.3e3) * 0.33e-6) * f));
		s_leak[k] = pow(exp(-1.0), 1.0 / ((10e3 * 0.1e-6) * f));
	}
}

static inline uint8_t sample_byte(int32_t a) { return a >= 0 && (uint32_t)a < s_samples_size ? s_samples[a] : 0; }

// decode_and_filter_cvsd, one sample (bit) at a time
static void cvsd_decode_one(int ch)
{
	cvsd_ch *c = &b.ch[ch];
	int32_t *raw = s_mem->raw[ch];
	const int k = ch >> 1;
	const int mask = (1 << s_ch_bits[ch]) - 1;
	const int n = c->decoded;
	const int databyte = sample_byte(c->src + (n >> 3));
	if (databyte & (1 << (n & 7))) {
		c->integrator += c->filter;
		c->steps = (c->steps << 1) | 1;
	} else {
		c->integrator -= c->filter;
		c->steps <<= 1;
	}
	c->steps &= mask;
	c->integrator *= s_leak[k];
	if (c->steps == 0 || c->steps == mask) {
		c->filter = 1.0954 - ((1.0954 - c->filter) * s_charge[k]);
		if (c->filter > 1.0954)
			c->filter = 1.0954;
	} else {
		c->filter *= s_decay[k];
		if (c->filter < 0.0416)
			c->filter = 0.0416;
	}
	const double temp = c->integrator * 10000.0;
	int sample;
	if (temp < 0)
		sample = (int)(temp / (-temp * (1.0 / 32768.0) + 1.0));
	else
		sample = (int)(temp / (temp * (1.0 / 32768.0) + 1.0));
	raw[n & 63] = sample;
	// fir_filter at this sample (input[-k] the k-th one before; 0 before the start)
#define I(o) (n - (o) >= 0 ? raw[(n - (o)) & 63] : 0)
	int32_t result = (I(1) - I(8) - I(48) + I(55)) << 2;
	result += (I(0) + I(18) + I(38) + I(56)) << 3;
	result += (-I(2) - I(4) + I(5) + I(51) - I(52) - I(54)) << 4;
	result += (-I(3) - I(11) - I(45) - I(53)) << 5;
	result += (I(6) + I(7) - I(9) - I(15) - I(41) - I(47) + I(49) + I(50)) << 6;
	result += (-I(10) + I(12) + I(13) + I(14) + I(21) + I(35) + I(42) + I(43) + I(44) - I(46)) << 7;
	result += (-I(16) - I(17) + I(19) + I(37) - I(39) - I(40)) << 8;
	result += (I(20) - I(22) - I(24) + I(25) + I(31) - I(32) - I(34) + I(36)) << 9;
	result += (-I(23) - I(33)) << 10;
	result += (I(26) + I(30)) << 11;
	result += (I(27) + I(28) + I(29)) << 12;
#undef I
	result >>= 14;
	if (result < -32768)
		result = -32768;
	else if (result > 32767)
		result = 32767;
	// the fade to 0 over the last 512 samples
	const int total = c->total;
	const int fade_start = total > 512 ? total - 512 : 0;
	int16_t out = (int16_t)result;
	if (n >= fade_start)
		out = (int16_t)(out * ((total - n) >> 9));
	s_mem->dec[ch][n & DEC_MASK] = out;
	c->decoded = n + 1;
}

static inline int16_t cvsd_get(int ch, int j)
{
	cvsd_ch *c = &b.ch[ch];
	if (j >= c->total || j < 0)
		return 0;
	while (c->decoded <= j)
		cvsd_decode_one(ch);
	return s_mem->dec[ch][j & DEC_MASK];
}

static void m6844_finished(m6844_ch *d)
{
	d->active = 0;
	d->counter = 0;
	d->address = d->start_address + d->start_counter;
	d->control &= (uint8_t)~0x40;
	d->control |= 0x80;
}

static void add_and_scale(int ch, int32_t *dest, int samples, int volume)
{
	cvsd_ch *c = &b.ch[ch];
	if (ch & 2) {
		int j = c->offset >> 1;
		if (c->offset & 1) {
			*dest++ += cvsd_get(ch, j++) * volume / 256;
			samples--;
		}
		for (int i = 0; i < samples; i += 2) {
			const int16_t s = (int16_t)(cvsd_get(ch, j++) * volume / 256);
			*dest++ += s;
			*dest++ += s;
		}
	} else {
		int j = c->offset;
		for (int i = 0; i < samples; i++)
			*dest++ += cvsd_get(ch, j++) * volume / 256;
	}
}

// sound_stream_update for n samples
static void stream_chunk(int n)
{
	int32_t *ml = s_mix, *mr = s_mix + MIX_CAP;
	if (n > MIX_CAP - 2) {   // (never: updates come at least every 20 ms)
		stream_chunk(MIX_CAP - 2);
		stream_chunk(n - (MIX_CAP - 2));
		return;
	}
	memset(ml, 0, (size_t)(n + 2) * sizeof(int32_t));
	memset(mr, 0, (size_t)(n + 2) * sizeof(int32_t));
	for (int ch = 0; ch < 4; ch++) {
		cvsd_ch *c = &b.ch[ch];
		if (c->remaining <= 0)
			continue;
		const int length = n > c->remaining ? c->remaining : n;
		int vol = b.sound_volume[2 * ch];
		if (vol)
			add_and_scale(ch, ml, length, vol);
		vol = b.sound_volume[2 * ch + 1];
		if (vol)
			add_and_scale(ch, mr, length, vol);
		c->offset += length;
		c->remaining -= length;
		const int eff = (ch & 2) ? c->offset / 2 : c->offset;
		b.dma[ch].address = b.dma[ch].start_address + eff / 8;
		b.dma[ch].counter = b.dma[ch].start_counter - eff / 8;
		if (b.dma[ch].counter <= 0)
			m6844_finished(&b.dma[ch]);
	}
	for (int i = 0; i < n; i++) {
		if (s_out_n < OUT_CAP) {
			const int32_t l = ml[i] < -32768 ? -32768 : ml[i] > 32767 ? 32767 : ml[i];
			const int32_t r = mr[i] < -32768 ? -32768 : mr[i] > 32767 ? 32767 : mr[i];
			s_out[2 * s_out_n] = (int16_t)l;
			s_out[2 * s_out_n + 1] = (int16_t)r;
			s_out_n++;
		}
	}
}

// the stream's sample index at a (frame-relative) time: floor(t x 50700 / 1e18), t absolute
static int64_t sample_index(int64_t t)
{
	int64_t sec = b.abs_sec, as = b.abs_as + t;
	while (as >= AS_SEC) { as -= AS_SEC; sec++; }
	while (as < 0) { as += AS_SEC; sec--; }
	const int64_t a = as / 10000000000000000LL, r = as % 10000000000000000LL;   // (as x 507 / 1e16, no overflow)
	return sec * SND_RATE + a * 507 + (r * 507) / 10000000000000000LL;
}

// sound_stream::update: the samples up to now's (that one included); none at time zero
static void stream_update(void)
{
	const int64_t t = now();
	if (b.abs_sec == 0 && b.abs_as == 0 && t == 0)
		return;
	const int64_t todo = sample_index(t) - b.snd_done + 1;
	if (todo > 0) {
		stream_chunk((int)todo);
		b.snd_done += todo;
	}
}

static void play_cvsd(int ch)
{
	cvsd_ch *c = &b.ch[ch];
	int address = b.dma[ch].address;
	const int length = b.dma[ch].counter;
	if (b.sound_banks[ch] & 1)
		address += 0x00000;
	else if (b.sound_banks[ch] & 2)
		address += 0x08000;
	else if (b.sound_banks[ch] & 4)
		address += 0x10000;
	else if (b.sound_banks[ch] & 8)
		address += 0x18000;
	// a new decoder on the sample (MAME's cache holds the same decoded data)
	c->src = address;
	c->total = length > 0 ? length * 8 : 0;
	c->decoded = 0;
	c->steps = 0xaa;
	c->filter = 0.0416;
	c->integrator = 0.0;
	c->has_base = length != 0;
	if (length <= 3) {
		c->offset = length;
		c->remaining = 0;
		m6844_finished(&b.dma[ch]);
		return;
	}
	c->offset = 0;
	c->remaining = length * 8;
	if (ch & 2)
		c->remaining *= 2;
}

static void stop_cvsd(int ch)
{
	b.ch[ch].remaining = 0;
	stream_update();
}

static uint8_t m6844_r(int o)
{
	stream_update();
	int result = 0;
	if (o < 0x10) {
		const m6844_ch *d = &b.dma[o >> 2];
		switch (o & 3) {
		case 0: result = d->address >> 8; break;
		case 1: result = d->address & 0xff; break;
		case 2: result = d->counter >> 8; break;
		case 3: result = d->counter & 0xff; break;
		}
	} else if (o < 0x14) {
		result = b.dma[o - 0x10].control;
		b.dma[o - 0x10].control &= (uint8_t)~0x80;
	} else if (o == 0x14)
		result = b.m6844_priority;
	else if (o == 0x15) {
		b.m6844_interrupt &= (uint8_t)~0x80;
		b.m6844_interrupt |= (uint8_t)((b.dma[0].control & 0x80) | (b.dma[1].control & 0x80) |
		                               (b.dma[2].control & 0x80) | (b.dma[3].control & 0x80));
		result = b.m6844_interrupt;
	} else if (o == 0x16)
		result = b.m6844_chain;
	return (uint8_t)result;
}

static void m6844_w(int o, uint8_t v)
{
	stream_update();
	if (o < 0x10) {
		m6844_ch *d = &b.dma[o >> 2];
		switch (o & 3) {
		case 0: d->address = (d->address & 0xff) | (v << 8); break;
		case 1: d->address = (d->address & 0xff00) | v; break;
		case 2: d->counter = (d->counter & 0xff) | (v << 8); break;
		case 3: d->counter = (d->counter & 0xff00) | v; break;
		}
	} else if (o < 0x14) {
		m6844_ch *d = &b.dma[o - 0x10];
		d->control = (uint8_t)((d->control & 0xc0) | (v & 0x3f));
	} else if (o == 0x14) {
		b.m6844_priority = v;
		for (int i = 0; i < 4; i++) {
			m6844_ch *d = &b.dma[i];
			if (!d->active && (v & (1 << i))) {
				d->active = 1;
				d->control |= 0x40;
				d->control &= (uint8_t)~0x80;
				d->start_address = d->address;
				d->start_counter = d->counter;
				play_cvsd(i);
			} else if (d->active && !(v & (1 << i))) {
				d->active = 0;
				stop_cvsd(i);
			}
		}
	} else if (o == 0x15)
		b.m6844_interrupt = (uint8_t)((b.m6844_interrupt & 0x80) | (v & 0x7f));
	else if (o == 0x16)
		b.m6844_chain = v;
}

// ---- the audio CPU ----
static uint8_t aud_r(void *ctx, uint16_t a)
{
	(void)ctx;
	switch (a >> 10) {
	case 0x20: return m6844_r(a & 0x1f);                   // 8000-83ff
	case 0x21: return b.sound_volume[a & 0x0f];            // 8400-87ff
	case 0x22:                                             // 8800-8bff: the command
		set_line(L_AUD_FIRQ, 0);
		b.sound_command_ack = 1;
		return b.sound_command;
	}
	return 0;
}

static void aud_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	switch (a >> 10) {
	case 0x20: m6844_w(a & 0x1f, v); return;
	case 0x21:
		stream_update();
		b.sound_volume[a & 0x0f] = (uint8_t)~v;
		return;
	case 0x25: b.sound_banks[a & 3] = v; return;          // 9400-97ff
	case 0x26: set_line(L_AUD_IRQ, 0); return;            // 9800-9bff
	}
}

// ---- video ----
static void set_pen(int i, int word)
{
	const int r = (word >> 10) & 0x1f, g = (word >> 5) & 0x1f, bl = word & 0x1f;
	b.pens[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (bl << 3 | bl >> 2));
}

static void beam_set(int64_t at, int beamx)
{
	timer_set(T_BEAM, at, beamx);
}

static void draw_sprites(int top, int bottom, int scroll, int check)
{
	const uint8_t *palette = &s_mem->pal[b.pal_vis * 512];
	const uint8_t *spr = s_mem->ram20 + 39 * 4;   // (sprite RAM: 0x2000-0x209f)
	int count = 0;
	for (int i = 0; i < 40; i++, spr -= 4) {
		const int image = ~spr[3] & 0x3f;
		int xoffs = ~((spr[1] << 8) | spr[2]) & 0x1ff;
		int yoffs = (~spr[0] & 0xff) + 1;
		if (yoffs < top || yoffs >= bottom + 16)
			continue;
		const uint8_t *src = &s_mem->image[image * 128];
		if (xoffs >= 0x1ff - 16)
			xoffs -= 0x1ff;
		int sy = yoffs + scroll;
		for (int y = 0; y < 16; y++, yoffs--, sy--) {
			if (sy >= VBSTART)
				sy -= VBSTART;
			else if (sy < 0)
				sy += VBSTART;
			if (yoffs < top)
				break;
			if (yoffs <= bottom) {
				const uint8_t *old = &s_mem->video[sy * 512];
				uint8_t *row = s_bitmap + yoffs * VIS_W;
				int currx = xoffs;
				for (int x = 0; x < 8; x++) {
					const int ipixel = *src++;
					const int left = ipixel & 0xf0, right = (ipixel << 4) & 0xf0;
					if (left && currx >= 0 && currx < VIS_W) {
						const int pen = left | old[currx];
						row[currx] = (uint8_t)pen;
						if (check && (palette[2 * pen] & 0x80) && count < 128) {
							timer_set(T_COLL + count, time_at_pos(yoffs, currx), currx);
							count++;
						}
					}
					currx++;
					if (right && currx >= 0 && currx < VIS_W) {
						const int pen = right | old[currx];
						row[currx] = (uint8_t)pen;
						if (check && (palette[2 * pen] & 0x80) && count < 128) {
							timer_set(T_COLL + count, time_at_pos(yoffs, currx), currx);
							count++;
						}
					}
					currx++;
				}
			} else
				src += 8;
		}
	}
}

// screen_update for lines top .. bottom
static void screen_update(int top, int bottom)
{
	const int topsec = s_m == M_TOPSECEX;
	const int scroll = topsec ? b.topsecex_yscroll : 0;
	int sy = scroll + top;
	for (int y = top; y <= bottom; y++, sy++) {
		if (sy >= VBSTART)
			sy -= VBSTART;
		memcpy(s_bitmap + y * VIS_W, &s_mem->video[sy * 512], VIS_W);
	}
	draw_sprites(top, bottom, scroll, !topsec);
	if (!topsec && bottom == s_vis_h - 1) {   // the beam's FIRQs, once a frame
		const int beamx = ((int)(rbx_port_read(s_port_an0) & 0xff) * VIS_W) >> 8;
		const int beamy = ((int)(rbx_port_read(s_port_an1) & 0xff) * VBSTART) >> 8;
		int64_t at = time_at_pos(beamy, beamx) - SCAN_AS * 6;
		const int64_t t = now();
		if (at < t)
			at = t;
		b.beam_count = 0;
		beam_set(at, beamx);
	}
}

// screen_device::update_partial
static void update_partial(int scanline)
{
	if (scanline < b.last_partial)
		return;
	const int top = b.last_partial > 0 ? b.last_partial : 0;
	const int bottom = scanline < s_vis_h - 1 ? scanline : s_vis_h - 1;
	if (top > bottom)
		return;
	screen_update(top, bottom);
	b.last_partial = scanline + 1;
}

static void update_firq(void) { set_line(L_MAIN_FIRQ, b.firq_vblank || (b.firq_enable && b.firq_beam)); }

static void set_main_bank(void)
{
	const uint8_t *p = s_rom + 0x10000 + b.bank * 0x4000;
	const int pld = s_pld[0] && b.bank == 0;
	for (int i = 0; i < 0x40; i++)
		s_main.rpage[0x40 + i] = pld ? NULL : p + i * 256;
}

static void control_w(uint8_t v)
{
	const int oldvis = b.pal_vis;
	b.bank = v >> 4;
	set_main_bank();
	b.firq_enable = (v >> 3) & 1;
	b.firq_select = (v >> 2) & 1;
	b.pal_io = (v >> 1) & 1;
	b.pal_vis = v & 1;
	update_firq();
	if (oldvis != b.pal_vis) {
		int o = b.pal_vis * 512;
		for (int i = 0; i < 256; i++, o += 2)
			set_pen(i, (s_mem->pal[o] << 8) + s_mem->pal[o + 1]);
	}
}

// ---- the main CPU ----
static uint8_t pld_r(int offset)
{
	uint8_t result = 0xff;
	if (b.pld_select >= 0) {
		result = s_pld[b.pld_select][b.pld_offset++];
		if (b.pld_offset == 0x18)
			b.pld_offset = 0;
	}
	if (offset == 0x0055)
		b.pld_select = -1;
	else if (b.pld_select == -1) {
		b.pld_select = (int8_t)((offset == 0x00ed) ? 0 : (offset == 0x1243) ? 1 : 0);
		b.pld_offset = 0;
	}
	return result;
}

static uint8_t in0_r(void)
{
	const int p = s_port_in[0];
	uint32_t mask = 0xc0, val = (b.firq_beam ? 0x40 : 0) | (b.firq_vblank ? 0x80 : 0);
	if (s_port_hnm >= 0) {   // (Hit 'n Miss: button 1 on bits 0 and 1)
		mask |= 0x03;
		val |= (rbx_port_read(s_port_hnm) & 1) ? 0x03 : 0;
	} else if (s_whodunit) {   // (Who Dunit: the vblank FIRQ on bit 0 too)
		mask |= 0x01;
		val |= b.firq_vblank ? 0x01 : 0;
	}
	rbx_port_custom(p, mask, val);
	return (uint8_t)rbx_port_read(p);
}

static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	if (a >= 0x4000 && a < 0x8000)   // (the showdown / yukon PLD in bank 0)
		return pld_r(a - 0x4000);
	switch (a >> 8) {
	case 0x2a: {
		const uint8_t *p = &s_mem->video[(s_mem->scanline * 256 + (a & 0xff)) * 2];
		return (uint8_t)((p[0] << 4) | p[1]);
	}
	case 0x2b:
		switch (a & 0xff) {
		case 0: {
			const int v = vpos();
			return (uint8_t)(v < 255 ? v : 255);
		}
		case 1:
			b.firq_beam = 0;
			update_firq();
			return b.latched_x;
		case 2: return s_mem->scanline;
		case 3: return in0_r();
		}
		return 0;
	case 0x2c: case 0x2d: return s_mem->pal[b.pal_io * 512 + (a & 0x1ff)];
	case 0x2e: {
		const int o = a & 0xff;
		if (o < 0x20) return s_mem->cmd_ram[o];
		if (o < 0x40) {
			set_line(L_MAIN_IRQ, 0);
			return (uint8_t)rbx_port_read(s_port_in[3]);
		}
		if (o < 0x60) return 0;
		if (o < 0x80) return (uint8_t)rbx_port_read(s_port_in[1]);
		if (o < 0xa0) return (uint8_t)rbx_port_read(s_port_in[2]);
		if (o < 0xc0) return b.sound_command_ack ? 0xf7 : 0xff;
		if (s_m == M_CLAYPIGN && o < 0xc4) return 0x76;
		if (s_m == M_TOPSECEX) {
			if (o == 0xc5) return (rbx_port_read(s_port_an1) & 1) ? 0x01 : 0x02;
			if (o == 0xc6) return (uint8_t)rbx_port_read(s_port_an0);
			if (o == 0xc7) return (uint8_t)rbx_port_read(s_port_in4);
		}
		return 0;
	}
	}
	return 0;
}

static void main_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x4000 && a < 0x8000) {   // EEROM: the upper 8K of bank 15
		if (b.bank == 15 && a >= 0x6000)
			s_rom[0x10000 + 15 * 0x4000 + (a - 0x4000)] = v;
		return;
	}
	if (a >= 0x2000 && a < 0x2a00) {   // sprite RAM: the screen drawn up to the beam first; then RAM
		if (a < 0x20a0)
			update_partial(vpos());
		s_mem->ram20[a - 0x2000] = v;
		return;
	}
	switch (a >> 8) {
	case 0x2a: {
		uint8_t *p = &s_mem->video[(s_mem->scanline * 256 + (a & 0xff)) * 2];
		p[0] = (v >> 4) & 15;
		p[1] = v & 15;
		return;
	}
	case 0x2b:
		switch (a & 0xff) {
		case 1:
			b.firq_vblank = 0;
			update_firq();
			return;
		case 2: s_mem->scanline = v; return;
		case 3: control_w(v); return;
		}
		return;
	case 0x2c: case 0x2d: {
		const int o = a & 0x1ff;
		s_mem->pal[b.pal_io * 512 + o] = v;
		if (b.pal_io == b.pal_vis) {
			const int off = b.pal_vis * 512 + (o & 0x1fe);
			set_pen(off / 2, (s_mem->pal[off] << 8) + s_mem->pal[off + 1]);
		}
		return;
	}
	case 0x2e: {
		const int o = a & 0xff;
		if (o < 0x20)
			sync_add(SY_CMD, v);
		else if (o < 0x40)
			set_line(L_MAIN_IRQ, 0);
		else if (s_m == M_TOPSECEX && o == 0xc1)
			b.topsecex_yscroll = v;
		return;
	}
	}
}

// ---- timers ----
static void fire(int slot, int32_t param)
{
	switch (slot) {
	case T_SCAN0:   // reset_partial_updates; the next frame's line 0
		b.last_partial = 0;
		timer_set(T_SCAN0, time_at_pos(0, 0), 0);
		return;
	case T_BEAM:
		if (b.firq_select && b.firq_enable) {
			b.firq_beam = 1;
			update_firq();
		}
		b.latched_x = (uint8_t)((((param + 1) / 2) + 3) ^ 2);
		if (b.beam_count++ < 12)
			timer_set(T_BEAM, s_cb_time + SCAN_AS, param);
		return;
	case T_SND:   // the sound manager's update
		stream_update();
		timer_set(T_SND, s_cb_time + SND_TICK_AS, 0);
		return;
	}
	if (slot >= T_COLL && slot < T_COLL + 128) {
		if (!b.firq_select && b.firq_enable) {
			b.firq_beam = 1;
			update_firq();
		}
		b.latched_x = (uint8_t)(((((param + 1) / 2) + 3) ^ 2));
		return;
	}
	if (slot >= T_SYNC) {
		const int kind = b.tm[slot].kind;
		b.tm[slot].kind = SY_NONE;
		if (kind == SY_LINE) {
			const int l = param;
			b.line_pending[l] = 0;
			const int v = b.line_val[l];
			switch (l) {
			case L_MAIN_IRQ: m6809_set_irq(&s_main, v); break;
			case L_MAIN_FIRQ: m6809_set_firq(&s_main, v); break;
			case L_AUD_IRQ: m6809_set_irq(&s_aud, v); break;
			case L_AUD_FIRQ: m6809_set_firq(&s_aud, v); break;
			}
		} else if (kind == SY_CMD) {   // exidy440_sound_command
			b.sound_command = (uint8_t)param;
			b.sound_command_ack = 0;
			set_line(L_AUD_FIRQ, 1);
		}
	}
}

static void vblank(void)
{
	// frame_update: the rest of the screen, the frame shown
	update_partial(s_vis_h - 1);
	rbx_video_wait_idle();
	memcpy(s_snap->px, s_bitmap, (size_t)VIS_W * s_vis_h);
	memcpy(s_snap->pens, b.pens, sizeof(s_snap->pens));
	rbx_video_frame_done();
	// the screen's vblank callbacks
	b.firq_vblank = 1;
	update_firq();
	set_line(L_AUD_IRQ, 1);
	timer_set(T_VBL, s_cb_time + FRAME_AS, 0);
}

// the scheduler to the vblank (device_scheduler::timeslice; the CPUs in order, a CPU stopped early bringing the
// target back to its time)
static void run_to_vblank(void)
{
	s_head = -2;
	for (;;) {
		int head = first_timer();
		while (head >= 0 && b.base < b.tm[head].expire) {
			int64_t target = b.tm[head].expire;
			for (int i = 0; i < 2; i++) {
				const int64_t delta = target - b.local[i];
				if (delta < s_period[i])
					continue;
				const uint64_t x = (uint64_t)delta >> s_shift[i];
				uint64_t n = (uint64_t)((double)x / (double)s_divisor[i]);
				while (n && n * s_divisor[i] > x)
					n--;
				while ((n + 1) * s_divisor[i] <= x)
					n++;
				m6809_t *c = cpu(i);
				s_exec = i;
				s_exec_start = c->cycles;
				m6809_run_until(c, c->cycles + (int64_t)n);
				const int64_t ran = c->cycles - s_exec_start;
				s_exec = -1;
				b.local[i] += ran * s_period[i];
				if (b.local[i] < target)
					target = b.local[i] > b.base ? b.local[i] : b.base;
			}
			b.base = target;
			head = first_timer();
		}
		int stop = 0;
		while ((head = first_timer()) >= 0 && b.tm[head].expire <= b.base) {
			e_timer *t = &b.tm[head];
			const int32_t param = t->param;
			s_in_cb = 1;
			s_cb_time = t->expire;
			t->on = 0;
			s_head = -2;
			if (head == T_VBL) {
				vblank();
				stop = 1;
			} else
				fire(head, param);
			s_in_cb = 0;
		}
		if (stop)
			return;
	}
}

static void e440_render(void)
{
	for (int i = 0; i < 256; i++)
		rbx_video.palette[i] = s_snap->pens[i];
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < s_vis_h; y++) {
		const uint8_t *s = s_snap->px + y * VIS_W;
		uint16_t *d = bm + y * rbx_video.pitch;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

static void e440_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	s_out_n = 0;
	// the coin inputs (PORT_CHANGED at the previous vblank: an IRQ on a press)
	const uint8_t in3 = (uint8_t)rbx_port_read(s_port_in[3]);
	if ((s_in3_last & ~in3) & 0x03)
		set_line(L_MAIN_IRQ, 1);
	s_in3_last = in3;
	run_to_vblank();
	// the stream to the frame's end, then the frame's samples
	stream_update();
	for (int i = 0; i < s_out_n; i++)
		rbx_audio_put_stereo(s_out[2 * i], s_out[2 * i + 1]);
	// the next frame's times from its start
	b.base -= FRAME_AS;
	for (int i = 0; i < 2; i++)
		b.local[i] -= FRAME_AS;
	for (int i = 0; i < T_COUNT; i++)
		if (b.tm[i].on)
			b.tm[i].expire -= FRAME_AS;
	b.abs_as += FRAME_AS;
	while (b.abs_as >= AS_SEC) {
		b.abs_as -= AS_SEC;
		b.abs_sec++;
	}
	b.frame++;
}

static void e440_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	memset(s_mem, 0, sizeof(*s_mem));
	memset(s_bitmap, 0, (size_t)VIS_W * 240);
	memset(s_rom + 0x10000 + 15 * 0x4000 + 0x2000, 0, 0x2000);   // (the EEROM: MAME's NVRAM, all 0)
	b.sound_command_ack = 1;
	b.pld_select = 0;
	s_in3_last = 0xff;
	s_head = -2;
	s_exec = -1;
	s_in_cb = 0;
	// the CPUs
	m6809_init(&s_main);
	m6809_init(&s_aud);
	s_main.read = main_r;
	s_main.write = main_w;
	s_aud.read = aud_r;
	s_aud.write = aud_w;
	for (int p = 0; p < 0x20; p++) {
		s_main.rpage[p] = s_mem->image + p * 256;
		s_main.wpage[p] = s_mem->image + p * 256;
	}
	s_main.rpage[0x20] = s_mem->ram20;   // (sprite RAM written through main_w)
	for (int p = 0x21; p < 0x2a; p++) {
		s_main.rpage[p] = s_mem->ram20 + (p - 0x20) * 256;
		s_main.wpage[p] = s_mem->ram20 + (p - 0x20) * 256;
	}
	for (int p = 0x30; p < 0x40; p++) {
		s_main.rpage[p] = s_mem->ram30 + (p - 0x30) * 256;
		s_main.wpage[p] = s_mem->ram30 + (p - 0x30) * 256;
	}
	for (int p = 0x80; p < 0x100; p++)
		s_main.rpage[p] = s_rom + p * 256;
	for (int p = 0xa0; p < 0xc0; p++) {
		s_aud.rpage[p] = s_mem->aram + (p - 0xa0) * 256;
		s_aud.wpage[p] = s_mem->aram + (p - 0xa0) * 256;
	}
	for (int p = 0xe0; p < 0x100; p++)
		s_aud.rpage[p] = s_arom + (p - 0xe0) * 256;
	// machine_reset: bank 0
	b.bank = 0;
	set_main_bank();
	m6809_reset(&s_main);
	m6809_reset(&s_aud);
	// the timers at time 0: vblank a frame on, line 0, the sound manager's update
	timer_set(T_VBL, FRAME_AS, 0);
	timer_set(T_SCAN0, (int64_t)(260 - s_vis_h) * SCAN_AS, 0);
	timer_set(T_SND, SND_TICK_AS, 0);
	s_head = -2;
}

static int e440_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void e440_exit(void)
{
	rbx_video_wait_idle();
	free(s_mem); s_mem = NULL;
	free(s_bitmap); s_bitmap = NULL;
	free(s_snap); s_snap = NULL;
	free(s_mix); s_mix = NULL;
	free(s_out); s_out = NULL;
}

static int e440_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	uint32_t asz;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_arom = rbx_region("440audio:audiocpu", &asz);
	s_samples = rbx_region("440audio:samples", &s_samples_size);
	if (!s_rom || s_rom_size < 0x50000 || !s_arom || asz < 0x2000 || !s_samples) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_vis_h = s_m == M_TOPSECEX ? 0xec : 240;
	s_whodunit = !strncmp(g->set, "whodunit", 8);
	s_pld[0] = s_pld[1] = NULL;
	if (s_m == M_SHOWDOWN) {
		s_pld[0] = s_showdown_pld[0];
		s_pld[1] = s_showdown_pld[1];
	} else if (s_m == M_YUKON) {
		s_pld[0] = s_yukon_pld[0];
		s_pld[1] = s_yukon_pld[1];
	}
	for (int i = 0; i < 2; i++) {
		int64_t a = s_period[i];
		s_shift[i] = 0;
		while (a >= (1LL << 31)) {
			s_shift[i]++;
			a >>= 1;
		}
		s_divisor[i] = (uint64_t)a;
	}
	cvsd_constants();
	s_mem = calloc(1, sizeof(*s_mem));
	s_bitmap = calloc(1, (size_t)VIS_W * 240);
	s_snap = calloc(1, sizeof(*s_snap));
	s_mix = calloc(2 * MIX_CAP, sizeof(int32_t));
	s_out = calloc(2 * OUT_CAP, sizeof(int16_t));
	if (!s_mem || !s_bitmap || !s_snap || !s_mix || !s_out)
		goto oom;
	static const char *const in_names[4] = { "IN0", "IN1", "IN2", "IN3" };
	for (int i = 0; i < 4; i++)
		s_port_in[i] = rbx_port_find(in_names[i]);
	s_port_an0 = rbx_port_find("AN0");
	s_port_an1 = rbx_port_find("AN1");
	s_port_in4 = rbx_port_find("IN4");
	s_port_hnm = rbx_port_find("HITNMISS_BUTTON1");
	if (rbx_audio_setup_stereo(SND_RATE) || rbx_video_setup(VIS_W, s_vis_h, 256))
		goto oom;
	e440_reset();
	return 0;
oom:
	rbx_fail("%s: out of memory", g->set);
	e440_exit();
	return -1;
}

static int e440_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "e440", &b, (uint32_t)offsetof(struct e440_state, state_end));
	rc |= rbx_state_io(ctx, "mem", s_mem, sizeof(*s_mem));
	rc |= rbx_state_io(ctx, "eerom", s_rom + 0x10000 + 15 * 0x4000 + 0x2000, 0x2000);
	rc |= rbx_state_io(ctx, "main", &s_main, M6809_STATE_SIZE);
	rc |= rbx_state_io(ctx, "aud", &s_aud, M6809_STATE_SIZE);
	if (load && !rc) {
		set_main_bank();
		s_head = -2;
	}
	return rc ? -1 : 0;
}

static int e440_save(void *ctx) { return e440_state(ctx, 0); }
static int e440_load(void *ctx) { return e440_state(ctx, 1); }

const rbx_driver rbx_drv_exidy440 = { "Exidy 440", e440_init, e440_exit, e440_reset, e440_frame, e440_save, e440_load,
                                      e440_supported, e440_render, NULL };
