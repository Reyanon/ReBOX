/*  SNK 6502 boards' sound, ported from MAME src/mame/snk/snk6502_a.cpp (BSD-3-Clause, copyright-holders: Nicola
    Salmoria, Dan Boris; from Andrew Scott, updated by BUT).
    The custom tone chip: three channels stepping through music ROM pages at a slow clock (~40 Hz), each a 16-step
    waveform at a ROM-given pitch; its stream is made in MAME's 50 Hz stream-update steps (its state, "music 0
    playing", is read by the games, so that timing is kept). The HD38880 speech commands as MAME: the address picks a
    sample of MAME's set (samples/vanguard.zip, fantasy.zip, sasuke.zip: silent without them, as MAME).
    Vanguard's SHOT B SN76477 (sound/sn76477.c) and Fantasy / Nibbler / Pioneer Balloon's BOMB: an SN76477's noise
    gating an RC envelope through the band pass and RC filters of MAME's fantasy_discrete netlist. The other SN76477s
    of the boards keep their /ENABLE high in MAME (silent: not run).
    The streams are mixed with MAME's route gains; the output trails the emulated time by one 50 Hz step.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "snk6502_a.h"
#include "../../rbx.h"
#include "../../sound/sn76477.h"
#include "../../sound/samples.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define FRAC_BITS 16
#define FRAC_ONE (1 << FRAC_BITS)
#define FRAC_MASK (FRAC_ONE - 1)
#define RING 4096          // (power of two, above the most samples kept: two updates and a frame)
#define NCH 3

typedef struct {
	int32_t mute, offset, base, mask, sample_rate, sample_step;
	uint32_t sample_cur;
	int16_t form[16];
} tone_t;

typedef struct {
	int16_t *data;
	uint32_t len;
} sample_t;

// the fantasy_discrete netlist's state
typedef struct {
	double bomb_en, rcdisc2, y1, y2, x1, x2, rc1, rc2, rc3;
} disc_t;

static int s_kind;
static const uint8_t *s_rom;
static uint32_t s_rom_size;

// saved state
static struct {
	tone_t tone[NCH];
	int32_t tone_clock_expire, tone_clock, sound0_stop_on_rollover;
	int32_t hd38880_cmd, hd38880_data_bytes;
	uint32_t hd38880_addr;
	double hd38880_speed;
	uint8_t last_port1;
	uint8_t pad_[7];
	int64_t cust_pos, an_pos, out_pos;   // samples made by the custom chip / the other streams, samples output
	int32_t smp_idx[4];                  // the samples' channels: the sample playing (-1: none) and its position
	uint32_t smp_pos[4];
	disc_t d;
} S;
static sn76477_t s_sn;                   // Vanguard's SN76477 #2 (SHOT B) or Fantasy's #1 (BOMB)
static float s_cust[RING], s_an[RING];   // (the custom chip's samples as MAME's stream values before the route gain)

static sample_t s_smp[18];
static int s_nsmp, s_nch;
static float s_smp_gain;

// the discrete coefficients (fixed)
static double s_exp0, s_exp1, s_rc1e, s_rc2e, s_rc3e, s_rt, s_a1, s_a2, s_b0, s_b2;

static const char *const sasuke_names[] = { "hit", "boss_start", "shot", "boss_attack" };
static const char *const vanguard_names[] = { "fire", "explsion", "vg_voi-0", "vg_voi-1", "vg_voi-2", "vg_voi-3",
	"vg_voi-4", "vg_voi-5", "vg_voi-6", "vg_voi-7", "vg_voi-8", "vg_voi-9", "vg_voi-a", "vg_voi-b", "vg_voi-c",
	"vg_voi-d", "vg_voi-e", "vg_voi-f" };
static const char *const fantasy_names[] = { "ft_voi-0", "ft_voi-1", "ft_voi-2", "ft_voi-3", "ft_voi-4", "ft_voi-5",
	"ft_voi-6", "ft_voi-7", "ft_voi-8", "ft_voi-9", "ft_voi-a", "ft_voi-b" };

// ---- the samples device ----
static void smp_start(int ch, int n)
{
	if (ch >= s_nch || n >= s_nsmp || !s_smp[n].data)
		return;
	S.smp_idx[ch] = n;
	S.smp_pos[ch] = 0;
}
static void smp_stop(int ch) { if (ch < s_nch) S.smp_idx[ch] = -1; }
static int smp_playing(int ch) { return ch < s_nch && S.smp_idx[ch] >= 0; }

// ---- the custom chip ----
static void validate_tone_channel(int ch)
{
	tone_t *t = &S.tone[ch];
	if (!t->mute) {
		const uint32_t a = (uint32_t)(t->base + t->offset);
		const uint8_t romdata = a < s_rom_size ? s_rom[a] : 0xff;
		t->sample_step = romdata != 0xff ? t->sample_rate / (256 - romdata) : 0;
	}
}

static void sasuke_build_waveform(int mask)
{
	const int bit0 = mask & 1, bit1 = (mask >> 1) & 1, bit2 = 1, bit3 = (mask >> 2) & 1;
	const int base = (bit0 + bit1 + bit2 + bit3 + 1) / 2;
	for (int i = 0; i < 16; i++) {
		const int data = (bit0 & i) + (bit1 & (i >> 1)) + (bit2 & (i >> 2)) + (bit3 & (i >> 3));
		S.tone[0].form[i] = (int16_t)((data - base) * (65535 / 16));
	}
}

static void satansat_build_waveform(int mask)
{
	const int bit0 = 1, bit1 = 1, bit2 = 1, bit3 = mask & 1;
	const int base = (bit0 + bit1 + bit2 + bit3 + 1) / 2;
	for (int i = 0; i < 16; i++) {
		const int data = (bit0 & i) + (bit1 & (i >> 1)) + (bit2 & (i >> 2)) + (bit3 & (i >> 3));
		S.tone[1].form[i] = (int16_t)((data - base) * (65535 / 16));
	}
}

static void build_waveform(int ch, int mask)
{
	int bit0 = 0, bit1 = 0, bit2 = 0, bit3 = 0;
	if ((mask & 1) || (mask & 2)) bit3 = 8;
	else if (mask & 4) bit3 = 4;
	else if (mask & 8) bit3 = 2;
	if (mask & 4) bit2 = 8;
	else if ((mask & 2) || (mask & 8)) bit2 = 4;
	if (mask & 8) bit1 = 8;
	else if (mask & 4) bit1 = 4;
	else if (mask & 2) bit1 = 2;
	bit0 = bit1 >> 1;
	if (bit0 + bit1 + bit2 + bit3 < 16) {
		bit0 <<= 1;
		bit1 <<= 1;
		bit2 <<= 1;
		bit3 <<= 1;
	}
	const int base = (bit0 + bit1 + bit2 + bit3 + 1) / 2;
	for (int i = 0; i < 16; i++) {
		int v;
		if (ch == 2)   // (special channel for fantasy)
			v = (i & 8) ? 7 : -8;
		else
			v = ((i & 1) ? bit0 : 0) + ((i & 2) ? bit1 : 0) + ((i & 4) ? bit2 : 0) + ((i & 8) ? bit3 : 0) - base;
		S.tone[ch].form[i] = (int16_t)(v * (65535 / 160));
	}
}

static void set_music_freq(int freq)
{
	for (int i = 0; i < NCH; i++) {
		tone_t *t = &S.tone[i];
		t->mute = 1;
		t->offset = 0;
		t->base = i * 0x800;
		t->mask = 0xff;
		t->sample_step = 0;
		t->sample_cur = 0;
		t->sample_rate = (int32_t)((double)(freq * 8) / S6_RATE * FRAC_ONE);
		build_waveform(i, 1);
	}
}

static void set_music_clock(double clock_time)
{
	S.tone_clock_expire = (int32_t)(clock_time * S6_RATE * FRAC_ONE);
	S.tone_clock = 0;
}

static void set_channel_base(int ch, int base, int mask)
{
	S.tone[ch].base = base;
	S.tone[ch].mask = mask;
}

static void mute_channel(int ch)
{
	S.tone[ch].mute = 1;
	S.tone[ch].offset = 0;
}

static void unmute_channel(int ch)
{
	if (S.tone[ch].mute)
		S.tone[ch].offset = 0;
	S.tone[ch].mute = 0;
}

int s6snd_music0_playing(void) { return S.tone[0].mute ? 1 : 0; }

// sound_stream_update of one 50 Hz step
void s6snd_tick(void)
{
	for (int i = 0; i < NCH; i++)
		validate_tone_channel(i);
	for (int n = 0; n < S6_TICK; n++) {
		int32_t data = 0;
		for (int i = 0; i < NCH; i++) {
			tone_t *v = &S.tone[i];
			if (!v->mute && v->sample_step) {
				const uint32_t cur_pos = v->sample_cur + (uint32_t)v->sample_step;
				const int32_t prev = v->form[(v->sample_cur >> FRAC_BITS) & 15];
				const int32_t cur = v->form[(cur_pos >> FRAC_BITS) & 15];
				data += (prev * (int32_t)(FRAC_ONE - (cur_pos & FRAC_MASK)) + cur * (int32_t)(cur_pos & FRAC_MASK)) >> FRAC_BITS;
				v->sample_cur = cur_pos;
			}
		}
		s_cust[(S.cust_pos++) & (RING - 1)] = (float)data / 3768.0f;   // (put_int(..., 3768))
		S.tone_clock += FRAC_ONE;
		if (S.tone_clock >= S.tone_clock_expire) {
			for (int i = 0; i < NCH; i++) {
				S.tone[i].offset = (S.tone[i].offset + 1) & S.tone[i].mask;
				validate_tone_channel(i);
			}
			if (S.tone[0].offset == 0 && S.sound0_stop_on_rollover)
				S.tone[0].mute = 1;
			S.tone_clock -= S.tone_clock_expire;
		}
	}
}

// ---- the HD38880 speech commands (snk6502_sound_device::speech_w) ----
enum { HD38880_ADSET = 2, HD38880_READ = 3, HD38880_INT1 = 4, HD38880_INT2 = 6, HD38880_SYSPD = 8, HD38880_STOP = 10,
       HD38880_CONDT = 11, HD38880_START = 12, HD38880_SSTART = 14 };

static void hd38880_w(uint8_t data, const uint16_t *table, int start)
{
	if (!((data & 0x10) && (data & 0x20)))   // CTP and CMV
		return;
	data &= 0x0f;
	switch (S.hd38880_cmd) {
	case 0:
		switch (data) {
		case HD38880_START:
			if (S.hd38880_data_bytes == 5 && !smp_playing(0)) {
				for (int i = 0; i < 16; i++)
					if (table[i] && table[i] == S.hd38880_addr) {
						smp_start(0, start + i);
						break;
					}
			}
			break;
		case HD38880_STOP: smp_stop(0); break;
		case HD38880_SYSPD: case HD38880_INT1: case HD38880_INT2: S.hd38880_cmd = data; break;
		case HD38880_ADSET:
			S.hd38880_cmd = data;
			S.hd38880_addr = 0;
			S.hd38880_data_bytes = 0;
			break;
		default: break;
		}
		break;
	case HD38880_INT1:
	case HD38880_INT2:
		S.hd38880_cmd = 0;
		break;
	case HD38880_SYSPD:
		S.hd38880_speed = (double)(data + 1) / 10.0;
		S.hd38880_cmd = 0;
		break;
	case HD38880_ADSET:
		S.hd38880_addr |= (uint32_t)data << (S.hd38880_data_bytes++ * 4);
		if (S.hd38880_data_bytes == 5)
			S.hd38880_cmd = 0;
		break;
	}
}

void s6snd_speech_w(uint8_t data)
{
	static const uint16_t vanguard_table[16] = { 0x4000, 0x4325, 0x44a2, 0x45b7, 0x46ee, 0x4838, 0x4984, 0x4b01, 0x4c38,
		0x4de6, 0x4f43, 0x5048, 0x5160, 0x5289, 0x539e, 0x54ce };
	static const uint16_t fantasy_table[16] = { 0x4000, 0x4297, 0x44b6, 0x4682, 0x4927, 0x4be0, 0x4cc2, 0x4e36, 0x5000,
		0x5163, 0x52c9, 0x53fd, 0, 0, 0, 0 };
	if (s_kind == S6_VANGUARD)
		hd38880_w(data, vanguard_table, 2);
	else if (s_kind == S6_FANTASY)
		hd38880_w(data, fantasy_table, 0);
	// (nibbler: MAME removes its samples device; no speech)
}

// ---- the boards' sound_w ----
void s6snd_sound_w(int offset, uint8_t data)
{
	const uint8_t last = S.last_port1;
	switch (s_kind) {
	case S6_VANGUARD:
		switch (offset) {
		case 0:
			set_channel_base(0, (data & 0x07) << 8, 0xff);
			S.sound0_stop_on_rollover = 1;
			if ((data & 0x20) && !(last & 0x20))   // SHOT A
				smp_start(1, 0);
			else if (!(data & 0x20) && (last & 0x20))
				smp_stop(1);
			if ((data & 0x80) && !(last & 0x80))   // BOMB
				smp_start(2, 1);
			if (data & 0x08)
				mute_channel(0);
			if (data & 0x10)
				unmute_channel(0);
			sn76477_enable_w(&s_sn, (data & 0x40) ? 0 : 1);   // SHOT B
			S.last_port1 = data;
			break;
		case 1:
			set_channel_base(1, 0x0800 | ((data & 0x07) << 8), 0xff);
			if (data & 0x08)
				unmute_channel(1);
			else
				mute_channel(1);
			break;
		case 2:
			build_waveform(0, (data & 0x3) | ((data & 4) << 1) | ((data & 8) >> 1));
			build_waveform(1, data >> 4);
			break;
		}
		break;
	case S6_FANTASY:
	case S6_NIBBLER:
	case S6_PBALLOON:
		switch (offset) {
		case 0:
			set_channel_base(0, (data & 0x07) << 8, 0xff);
			S.sound0_stop_on_rollover = 0;
			if (data & 0x08)
				unmute_channel(0);
			else
				mute_channel(0);
			if (data & 0x10)
				unmute_channel(2);
			else
				mute_channel(2);
			S.d.bomb_en = (data & 0x80) ? 1 : 0;   // (DISCRETE_INPUT_LOGIC)
			S.last_port1 = data;
			break;
		case 1:
			set_channel_base(1, 0x0800 | ((data & 0x07) << 8), 0xff);
			if (data & 0x08)
				unmute_channel(1);
			else
				mute_channel(1);
			break;
		case 2:
			build_waveform(0, (data & 0x9) | ((data & 2) << 1) | ((data & 4) >> 1));
			build_waveform(1, data >> 4);
			break;
		case 3:
			set_channel_base(2, 0x1000 | ((data & 0x70) << 4), 0xff);
			break;
		}
		break;
	case S6_SASUKE:
		switch (offset) {
		case 0:
			for (int b = 0; b < 4; b++)   // hit, boss start, shot, boss attack
				if ((~data & last) >> b & 1)
					smp_start(b, b);
			if ((data & ~last) & 0x80) {
				S.tone[0].offset = 0;   // (reset_offset)
				unmute_channel(0);
			} else if ((~data & last) & 0x80)
				mute_channel(0);
			S.last_port1 = data;
			break;
		case 1:
			set_channel_base(0, (data & 0x70) << 4, 0xff);
			S.sound0_stop_on_rollover = 1;
			sasuke_build_waveform((data & 0x0e) >> 1);
			break;
		}
		break;
	case S6_SATANSAT:
		switch (offset) {
		case 0:
			if ((data & 0x04) && !(last & 0x04))
				smp_start(0, 1);
			if (data & 0x08)
				mute_channel(0);
			sasuke_build_waveform((data & 0x70) >> 4);
			satansat_build_waveform((data & 0x80) >> 7);
			S.last_port1 = data;
			break;
		case 1:
			set_channel_base(0, (data & 0x0e) << 7, 0xff);
			set_channel_base(1, 0x0800 | ((data & 0x60) << 4), 0x1ff);
			S.sound0_stop_on_rollover = 1;
			if (data & 0x01)
				unmute_channel(0);
			if (data & 0x10)
				unmute_channel(1);
			else
				mute_channel(1);
			break;
		}
		break;
	}
}

// ---- the other streams: the SN76477, the discrete netlist, the samples ----
static float s_snbuf[RING];

void s6snd_sync(int64_t pos)
{
	if (pos <= S.an_pos)
		return;
	int n = (int)(pos - S.an_pos);
	if (n > RING / 2)
		n = RING / 2;
	const int sn_on = s_kind != S6_SASUKE && s_kind != S6_SATANSAT;
	if (sn_on)
		sn76477_render(&s_sn, s_snbuf, n);
	for (int i = 0; i < n; i++) {
		double v = 0;
		if (s_kind == S6_VANGUARD)
			v = s_snbuf[i] * 0.25;
		else if (sn_on) {   // fantasy_discrete
			disc_t *d = &S.d;
			// DISCRETE_INPUT_STREAM (x 32768) clamped to 0 .. 1: the noise logic
			double noise = s_snbuf[i] * 32768.0;
			noise = noise < 0 ? 0 : noise > 1 ? 1 : noise;
			// DISCRETE_RCDISC2: to 0 V through 43k, or to TTL 1 - 0.5 V through 1k while BOMB is on
			double diff = (d->bomb_en == 0 ? 0.0 : 3.4 - 0.5) - d->rcdisc2;
			diff -= diff * (d->bomb_en == 0 ? s_exp0 : s_exp1);
			d->rcdisc2 += diff;
			const double sw = noise ? d->rcdisc2 : 0;   // DISCRETE_SWITCH
			// DISCRETE_OP_AMP_FILTER band pass 1M (vRef 0, rails 12 - 1.5 / -12)
			const double vin = sw / 10.5e3 * s_rt;
			double vo = -s_a1 * d->y1 - s_a2 * d->y2 + s_b0 * vin + s_b2 * d->x2;
			d->x2 = d->x1;
			d->x1 = vin;
			d->y2 = d->y1;
			if (vo > 10.5) vo = 10.5;
			if (vo < -12) vo = -12;
			d->y1 = vo;
			// the three RC filters
			d->rc1 += (vo - d->rc1) * s_rc1e;
			d->rc2 += (d->rc1 - d->rc2) * s_rc2e;
			d->rc3 += (d->rc2 - d->rc3) * s_rc3e;
			v = d->rc3 * (32760.0 / 12) / 32768.0 * 0.5;   // DISCRETE_OUTPUT, the route
		}
		for (int c = 0; c < s_nch; c++)
			if (S.smp_idx[c] >= 0) {
				const sample_t *sm = &s_smp[S.smp_idx[c]];
				v += sm->data[S.smp_pos[c]] / 32768.0 * s_smp_gain;
				if (++S.smp_pos[c] >= sm->len)
					S.smp_idx[c] = -1;
			}
		s_an[(S.an_pos + i) & (RING - 1)] = (float)v;
	}
	S.an_pos += n;
}

void s6snd_output(int64_t pos)
{
	const int64_t end = pos - S6_DELAY;
	while (S.out_pos < end) {
		const int64_t p = S.out_pos++;
		if (p < 0) {
			rbx_audio_put(0);
			continue;
		}
		const double v = (p < S.cust_pos ? s_cust[p & (RING - 1)] * 0.5 : 0) + (p < S.an_pos ? s_an[p & (RING - 1)] : 0);
		rbx_audio_put((int32_t)lrint(v * 32768.0));
	}
}

// ---- init / reset ----
static void load_samples(const char *set, const char *const *names, int count)
{
	rbx_zip *z = rbx_samples_open(set);
	s_nsmp = count;
	for (int i = 0; i < count; i++)
		s_smp[i].data = z ? rbx_sample_load(z, names[i], S6_RATE, &s_smp[i].len) : NULL;
	if (z)
		rbx_zip_close(z);
}

int s6snd_init(int kind, const uint8_t *rom, uint32_t rom_size)
{
	s_kind = kind;
	s_rom = rom;
	s_rom_size = rom ? rom_size : 0;
	s_nsmp = s_nch = 0;
	memset(s_smp, 0, sizeof(s_smp));
	switch (kind) {
	case S6_SASUKE: load_samples("sasuke", sasuke_names, 4); s_nch = 4; s_smp_gain = 0.12f; break;
	case S6_SATANSAT: load_samples("vanguard", vanguard_names, 18); s_nch = 3; s_smp_gain = 0.25f; break;
	case S6_VANGUARD: load_samples("vanguard", vanguard_names, 18); s_nch = 3; s_smp_gain = 0.25f; break;
	case S6_FANTASY: load_samples("fantasy", fantasy_names, 12); s_nch = 1; s_smp_gain = 0.5f; break;
	default: break;   // (nibbler, pballoon: no samples device)
	}
	// the discrete coefficients at 48 kHz
	const double t = 1.0 / S6_RATE;
	s_exp0 = exp(-t / ((10e3 + 33e3) * 1e-6));
	s_exp1 = exp(-t / (1e3 * 1e-6));
	s_rc1e = 1.0 - exp(-t / (22e3 * 0.01e-6));
	s_rc2e = 1.0 - exp(-t / ((22e3 + 22e3) * 2200e-12));
	s_rc3e = 1.0 - exp(-t / ((22e3 + 22e3 + 22e3) * 0.001e-6));
	{   // calculate_filter2_coefficients (band pass) with fantasy_filter: r1 10.5k, r3 33k, rF 470k, c1 = c2 = 0.01u
		const double r1 = 10.5e3, r3 = 33e3, rf = 470e3, c1 = 0.01e-6, c2 = 0.01e-6;
		s_rt = 1.0 / (1.0 / r1 + 1.0 / r3);
		const double fc = 1.0 / (2 * M_PI * sqrt(s_rt * rf * c1 * c2));
		const double d = (c1 + c2) / sqrt(rf / s_rt * c1 * c2);
		const double gain = -rf / s_rt * c2 / (c1 + c2);
		const double two_t = 2.0 * S6_RATE, two_t2 = two_t * two_t;
		const double wc = S6_RATE * 2.0 * tan(M_PI * fc / S6_RATE), wc2 = wc * wc;
		const double den = two_t2 + d * wc * two_t + wc2;
		s_a1 = 2.0 * (-two_t2 + wc2) / den;
		s_a2 = (two_t2 - d * wc * two_t + wc2) / den;
		s_b0 = d * wc * two_t / den * gain;
		s_b2 = -(d * wc * two_t / den) * gain;
	}
	return 0;
}

void s6snd_exit(void)
{
	for (int i = 0; i < 18; i++) {
		free(s_smp[i].data);
		s_smp[i].data = NULL;
	}
	s_nsmp = s_nch = 0;
}

void s6snd_reset(void)
{
	memset(&S, 0, sizeof(S));
	memset(s_cust, 0, sizeof(s_cust));
	memset(s_an, 0, sizeof(s_an));
	for (int c = 0; c < 4; c++)
		S.smp_idx[c] = -1;
	S.out_pos = -S6_DELAY;   // (the first update's span output as silence)
	// snk6502_sound_device::device_start
	set_music_freq(43000);
	set_music_clock(M_LN2 * (18e3 * 2 + 1e3) * 1e-6);
	// the SN76477 (device_start with the machine config's pins)
	sn76477_init(&s_sn, S6_RATE);
	if (s_kind == S6_VANGUARD) {   // sn76477.2, SHOT B
		s_sn.noise_clock_res = 10e3;
		s_sn.noise_filter_res = 30e3;
		s_sn.noise_filter_cap = 0;
		s_sn.decay_res = 0;
		s_sn.attack_decay_cap = 0;
		s_sn.attack_res = 0;
		s_sn.amplitude_res = 47e3;
		s_sn.feedback_res = 4.7e3;
		s_sn.vco_voltage = s_sn.vco_cap = s_sn.vco_res = 0;
		s_sn.pitch_voltage = 0;
		s_sn.slf_cap = s_sn.slf_res = 0;
		s_sn.one_shot_cap = s_sn.one_shot_res = 0;
		sn76477_start(&s_sn, 0, 1, 0, 0, 1, 0, 1);
	} else if (s_kind == S6_FANTASY || s_kind == S6_NIBBLER || s_kind == S6_PBALLOON) {   // sn76477.1, BOMB
		s_sn.noise_clock_res = 470e3;
		s_sn.noise_filter_res = 1.5e6;
		s_sn.noise_filter_cap = 220e-12;
		s_sn.decay_res = 0;
		s_sn.attack_decay_cap = 0;
		s_sn.attack_res = 0;
		s_sn.amplitude_res = 470e3;
		s_sn.feedback_res = 4.7e3;
		s_sn.vco_voltage = s_sn.vco_cap = s_sn.vco_res = 0;
		s_sn.pitch_voltage = 0;
		s_sn.slf_cap = s_sn.slf_res = 0;
		s_sn.one_shot_cap = s_sn.one_shot_res = 0;
		sn76477_start(&s_sn, 0, 1, 0, 0, 1, 0, 0);
	}
	// the boards' device_reset
	switch (s_kind) {
	case S6_VANGUARD: case S6_FANTASY: case S6_NIBBLER: set_music_clock(1 / 41.6); break;
	case S6_PBALLOON: set_music_clock(1 / 40.3); break;
	case S6_SASUKE:
		set_music_clock(M_LN2 * (18e3 + 1e3) * 1e-6);
		set_music_freq(35300);
		break;
	case S6_SATANSAT: set_music_freq(38000); break;
	}
}

int s6snd_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "s6snd", &S, sizeof(S));
	rc |= rbx_state_io(ctx, "s6sn", (uint8_t *)&s_sn + SN76477_STATE_OFFSET, SN76477_STATE_SIZE);
	rc |= rbx_state_io(ctx, "s6cust", s_cust, sizeof(s_cust));
	rc |= rbx_state_io(ctx, "s6an", s_an, sizeof(s_an));
	if (!rc && load)
		for (int c = 0; c < 4; c++)
			if (S.smp_idx[c] >= s_nsmp || (S.smp_idx[c] >= 0 && (!s_smp[S.smp_idx[c]].data ||
			                                                     S.smp_pos[c] >= s_smp[S.smp_idx[c]].len)))
				S.smp_idx[c] = -1;
	return rc ? -1 : 0;
}
