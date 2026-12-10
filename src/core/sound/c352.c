/*  Namco C352 PCM sound chip. Ported from MAME 0.289 src/devices/sound/c352.cpp (BSD-3-Clause, copyright-holders:
    R. Belmont, superctr). See c352.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "c352.h"
#include <string.h>

enum {
	FLG_BUSY = 0x8000, FLG_KEYON = 0x4000, FLG_KEYOFF = 0x2000, FLG_LOOPTRG = 0x1000, FLG_LOOPHIST = 0x0800,
	FLG_FM = 0x0400, FLG_PHASERL = 0x0200, FLG_PHASEFL = 0x0100, FLG_PHASEFR = 0x0080, FLG_LDIR = 0x0040,
	FLG_LINK = 0x0020, FLG_NOISE = 0x0010, FLG_MULAW = 0x0008, FLG_FILTER = 0x0004, FLG_REVLOOP = 0x0003,
	FLG_LOOP = 0x0002, FLG_REVERSE = 0x0001
};

void c352_init(c352_t *c, const uint8_t *rom, uint32_t rom_size)
{
	memset(c, 0, sizeof(*c));
	c->rom = rom;
	uint32_t m = 1;
	while (m < rom_size)
		m <<= 1;
	c->rom_mask = rom && rom_size ? m - 1 : 0;
	// the mu-law table (output similar to Namco's VC emulator)
	int j = 0;
	for (int i = 0; i < 128; i++) {
		c->mulawtab[i] = (int16_t)(j << 5);
		if (i < 16)
			j += 1;
		else if (i < 24)
			j += 2;
		else if (i < 48)
			j += 4;
		else if (i < 100)
			j += 8;
		else
			j += 16;
	}
	for (int i = 0; i < 128; i++)
		c->mulawtab[i + 128] = (int16_t)((~c->mulawtab[i]) & 0xffe0);
	c352_reset(c);
}

void c352_reset(c352_t *c)
{
	memset(c->v, 0, sizeof(c->v));
	c->random = 0x1234;
	c->control = 0;
}

static inline uint8_t rom_byte(const c352_t *c, uint32_t a)
{
	if (!c->rom)
		return 0;
	a &= 0xffffff & c->rom_mask;
	return c->rom[a];
}

static void fetch_sample(c352_t *c, c352_voice_t *v)
{
	v->last_sample = v->sample;
	if (v->flags & FLG_NOISE) {
		c->random = (uint16_t)((c->random >> 1) ^ ((-(c->random & 1)) & 0xfff6));
		v->sample = (int16_t)c->random;
	} else {
		const int8_t s = (int8_t)rom_byte(c, v->pos);
		if (v->flags & FLG_MULAW)
			v->sample = c->mulawtab[s & 0xff];
		else
			v->sample = (int16_t)(s * 256);
		const uint16_t pos = (uint16_t)(v->pos & 0xffff);
		if ((v->flags & FLG_LOOP) && (v->flags & FLG_REVERSE)) {
			if ((v->flags & FLG_LDIR) && pos == v->wave_loop)   // backwards > forwards
				v->flags &= (uint16_t)~FLG_LDIR;
			else if (!(v->flags & FLG_LDIR) && pos == v->wave_end)   // forwards > backwards
				v->flags |= FLG_LDIR;
			v->pos += (v->flags & FLG_LDIR) ? (uint32_t)-1 : 1;
		} else if (pos == v->wave_end) {
			if ((v->flags & FLG_LINK) && (v->flags & FLG_LOOP)) {
				v->pos = ((uint32_t)v->wave_start << 16) | v->wave_loop;
				v->flags |= FLG_LOOPHIST;
			} else if (v->flags & FLG_LOOP) {
				v->pos = (v->pos & 0xff0000) | v->wave_loop;
				v->flags |= FLG_LOOPHIST;
			} else {
				v->flags |= FLG_KEYOFF;
				v->flags &= (uint16_t)~FLG_BUSY;
				v->sample = 0;
			}
		} else {
			v->pos += (v->flags & FLG_REVERSE) ? (uint32_t)-1 : 1;
		}
	}
}

static inline void ramp_volume(c352_voice_t *v, int ch, uint8_t val)
{
	const int vol_delta = v->curr_vol[ch] - val;
	if (vol_delta != 0)
		v->curr_vol[ch] = (uint8_t)(v->curr_vol[ch] + ((vol_delta > 0) ? -1 : 1));
}

// a sample of a busy voice (the counter stepped, the next ROM sample fetched, the volumes ramped), as MAME's
static inline int voice_step(c352_t *c, c352_voice_t *v)
{
	const int32_t next_counter = (int32_t)(v->counter + v->freq);
	if (next_counter & 0x10000)
		fetch_sample(c, v);
	if ((next_counter ^ (int32_t)v->counter) & 0x18000) {
		ramp_volume(v, 0, (uint8_t)(v->vol_f >> 8));
		ramp_volume(v, 1, (uint8_t)(v->vol_f & 0xff));
		ramp_volume(v, 2, (uint8_t)(v->vol_r >> 8));
		ramp_volume(v, 3, (uint8_t)(v->vol_r & 0xff));
	}
	v->counter = (uint32_t)next_counter & 0xffff;
	int s = v->sample;
	if ((v->flags & FLG_FILTER) == 0)   // interpolate
		s = (int16_t)(v->last_sample + (int)((v->counter * (uint32_t)(v->sample - v->last_sample)) >> 16));   // (MAME: u32 arithmetic)
	return s;
}

static inline int ramp(int cur, int target) { return cur > target ? cur - 1 : cur < target ? cur + 1 : cur; }
// n ramp steps at once (the target does not change within a block)
static inline int ramp_n(int cur, int target, uint32_t n)
{
	if (cur > target)
		return (uint32_t)(cur - target) > n ? cur - (int)n : target;
	if (cur < target)
		return (uint32_t)(target - cur) > n ? cur + (int)n : target;
	return cur;
}

/*  A busy voice that is not noise for n samples, its state in locals (after ReSys12's src/sound/c352.c, the same MAME
    port): the interpolation's branch out of the loop (filter: a constant at each call), the phase flags folded into
    signed volumes ((-s * v) >> 8 == (s * -v) >> 8), the front volumes ramped only when off their targets, the rear
    ones (not mixed) stepped after the loop by the ticks counted. A voice that ends mixes that sample and stops. */
static inline __attribute__((always_inline)) void render_pcm_(c352_t *c, c352_voice_t *v, int32_t *a0, int32_t *a1,
	int n, const int filter)
{
	static const uint8_t zero = 0;
	const uint8_t *rom = c->rom ? c->rom : &zero;
	const uint32_t mask = c->rom ? (0xffffff & c->rom_mask) : 0;
	const int16_t *mulaw = c->mulawtab;
	const uint32_t freq = v->freq, wave_end = v->wave_end, wave_loop = v->wave_loop;
	const uint32_t link_pos = ((uint32_t)v->wave_start << 16) | wave_loop;
	const int tgt0 = v->vol_f >> 8, tgt1 = v->vol_f & 0xff, tgt2 = v->vol_r >> 8, tgt3 = v->vol_r & 0xff;
	uint32_t flags = v->flags;
	const int sgn_l = (flags & FLG_PHASEFL) ? -1 : 1, sgn_r = (flags & FLG_PHASEFR) ? -1 : 1;
	uint32_t pos = v->pos, counter = v->counter;
	int32_t sample = v->sample, last = v->last_sample;
	int cv0 = v->curr_vol[0], cv1 = v->curr_vol[1];
	int32_t el = sgn_l * cv0, er = sgn_r * cv1;
	uint32_t rear_steps = 0;
	for (int i = 0; i < n; i++) {
		const uint32_t next = counter + freq;
		if (next & 0x10000) {   // fetch_sample
			last = sample;
			const int8_t b = (int8_t)rom[pos & mask];
			sample = (flags & FLG_MULAW) ? mulaw[(uint8_t)b] : (int16_t)(b * 256);
			const uint32_t ps = pos & 0xffff;
			if ((flags & FLG_LOOP) && (flags & FLG_REVERSE)) {
				if ((flags & FLG_LDIR) && ps == wave_loop)   // backwards > forwards
					flags &= ~(uint32_t)FLG_LDIR;
				else if (!(flags & FLG_LDIR) && ps == wave_end)   // forwards > backwards
					flags |= FLG_LDIR;
				pos += (flags & FLG_LDIR) ? (uint32_t)-1 : 1u;
			} else if (ps == wave_end) {
				if ((flags & FLG_LINK) && (flags & FLG_LOOP)) {
					pos = link_pos;
					flags |= FLG_LOOPHIST;
				} else if (flags & FLG_LOOP) {
					pos = (pos & 0xff0000) | wave_loop;
					flags |= FLG_LOOPHIST;
				} else {
					flags |= FLG_KEYOFF;
					flags &= ~(uint32_t)FLG_BUSY;
					sample = 0;
					n = i + 1;   // (this sample still mixed, the later ones silent)
				}
			} else
				pos += (flags & FLG_REVERSE) ? (uint32_t)-1 : 1u;
		}
		if ((next ^ counter) & 0x18000) {
			if (cv0 != tgt0 || cv1 != tgt1) {
				cv0 = ramp(cv0, tgt0);
				cv1 = ramp(cv1, tgt1);
				el = sgn_l * cv0;
				er = sgn_r * cv1;
			}
			rear_steps++;
		}
		counter = next & 0xffff;
		const int32_t smp = filter ? sample
		                           : (int16_t)(uint16_t)((uint32_t)last + ((counter * (uint32_t)(sample - last)) >> 16));
		a0[i] += (smp * el) >> 8;
		a1[i] += (smp * er) >> 8;
	}
	v->pos = pos;
	v->counter = counter;
	v->sample = (int16_t)sample;
	v->last_sample = (int16_t)last;
	v->flags = (uint16_t)flags;
	v->curr_vol[0] = (uint8_t)cv0;
	v->curr_vol[1] = (uint8_t)cv1;
	v->curr_vol[2] = (uint8_t)ramp_n(v->curr_vol[2], tgt2, rear_steps);
	v->curr_vol[3] = (uint8_t)ramp_n(v->curr_vol[3], tgt3, rear_steps);
}
static void render_pcm_interp(c352_t *c, c352_voice_t *v, int32_t *a0, int32_t *a1, int n) { render_pcm_(c, v, a0, a1, n, 0); }
static void render_pcm_filter(c352_t *c, c352_voice_t *v, int32_t *a0, int32_t *a1, int n) { render_pcm_(c, v, a0, a1, n, 1); }

// Voice by voice over the samples (the same sums: integers), the idle voices left out (they add 0); the noise voices,
// which share the chip's random word, sample by sample in voice order after them, as MAME's loop takes them. Namco
// NB-1's 1408 samples a frame were ~4 ms on the Vita with the 32 voices walked for each sample
#define BLK 1024
void c352_render(c352_t *c, int32_t *l, int32_t *r, int n)
{
	static int32_t a0[BLK], a1[BLK];
	while (n > 0) {
		const int k = n < BLK ? n : BLK;
		uint32_t noise = 0, busy = 0;
		for (int j = 0; j < 32; j++)
			busy |= c->v[j].flags & FLG_BUSY;
		if (busy) {
			memset(a0, 0, (size_t)k * sizeof(a0[0]));
			memset(a1, 0, (size_t)k * sizeof(a1[0]));
			for (int j = 0; j < 32; j++) {
				c352_voice_t *v = &c->v[j];
				const uint16_t f = v->flags;
				if (!(f & FLG_BUSY))
					continue;
				if (f & FLG_NOISE)
					noise |= 1u << j;
				else if (f & FLG_FILTER)
					render_pcm_filter(c, v, a0, a1, k);
				else
					render_pcm_interp(c, v, a0, a1, k);
			}
			for (int i = 0; i < k && noise; i++)
				for (uint32_t m = noise; m; m &= m - 1) {
					c352_voice_t *v = &c->v[__builtin_ctz(m)];
					const int s = voice_step(c, v);
					a0[i] += (((v->flags & FLG_PHASEFL) ? -s : s) * v->curr_vol[0]) >> 8;
					a1[i] += (((v->flags & FLG_PHASEFR) ? -s : s) * v->curr_vol[1]) >> 8;
				}
			for (int i = 0; i < k; i++) {
				l[i] += (int16_t)(a0[i] >> 3);
				r[i] += (int16_t)(a1[i] >> 3);
			}
		}
		l += k;
		r += k;
		n -= k;
	}
}

/*  Applies c352_render's effect on voice positions and flags (busy, key-off, loop history, loop direction) without
    making samples. A copy of the chip that gets the same writes at the same sample times reads back the same flags.
    namconb1 uses this because its CPU polls the flags while another thread renders. Each carry out of the counter is
    one fetch. Fetches up to the end of the wave are skipped in one jump; ping-pong loops step one fetch at a time.
    Volumes, samples and the noise generator are not tracked. */
static void advance_voice(c352_voice_t *v, uint32_t n)
{
	uint32_t c0 = v->counter;
	const uint32_t freq = v->freq;
	uint32_t fetches = (uint32_t)(((uint64_t)c0 + (uint64_t)freq * n) >> 16);
	if (v->flags & FLG_NOISE) {
		v->counter = (uint32_t)((c0 + (uint64_t)freq * n) & 0xffff);
		return;
	}
	uint32_t flags = v->flags, pos = v->pos, done = 0;   // done: fetches made so far
	while (done < fetches) {
		const uint32_t ps = pos & 0xffff;
		if ((flags & FLG_LOOP) && (flags & FLG_REVERSE)) {   // ping-pong loop: one fetch at a time
			if ((flags & FLG_LDIR) && ps == v->wave_loop)
				flags &= ~(uint32_t)FLG_LDIR;
			else if (!(flags & FLG_LDIR) && ps == v->wave_end)
				flags |= FLG_LDIR;
			pos += (flags & FLG_LDIR) ? (uint32_t)-1 : 1u;
			done++;
			continue;
		}
		const int rev = (flags & FLG_REVERSE) != 0;
		const uint32_t d = rev ? ((ps - v->wave_end) & 0xffff) : ((v->wave_end - ps) & 0xffff);   // steps to the wave end
		if (fetches - done <= d) {
			pos += rev ? (uint32_t)-(fetches - done) : (fetches - done);
			done = fetches;
			break;
		}
		pos += rev ? (uint32_t)-d : d;
		done += d + 1;   // plus the fetch at the end
		if ((flags & FLG_LINK) && (flags & FLG_LOOP)) {
			pos = ((uint32_t)v->wave_start << 16) | v->wave_loop;
			flags |= FLG_LOOPHIST;
		} else if (flags & FLG_LOOP) {
			pos = (pos & 0xff0000) | v->wave_loop;
			flags |= FLG_LOOPHIST;
		} else {   // end of the wave: the voice stops at the step that made this fetch
			flags |= FLG_KEYOFF;
			flags &= ~(uint32_t)FLG_BUSY;
			const uint64_t steps = (((uint64_t)done << 16) - c0 + freq - 1) / freq;   // the step that makes fetch `done`
			v->pos = pos;
			v->flags = (uint16_t)flags;
			v->counter = (uint32_t)((c0 + freq * steps) & 0xffff);
			v->sample = 0;
			return;
		}
	}
	v->pos = pos;
	v->flags = (uint16_t)flags;
	v->counter = (uint32_t)((c0 + (uint64_t)freq * n) & 0xffff);
}

void c352_advance(c352_t *c, int n)
{
	if (n <= 0)
		return;
	for (int j = 0; j < 32; j++)
		if (c->v[j].flags & FLG_BUSY)
			advance_voice(&c->v[j], (uint32_t)n);
}

static uint16_t *reg_ptr(c352_t *c, uint32_t offset)
{
	c352_voice_t *v = &c->v[offset / 8];
	switch (offset % 8) {
	case 0: return &v->vol_f;
	case 1: return &v->vol_r;
	case 2: return &v->freq;
	case 3: return &v->flags;
	case 4: return &v->wave_bank;
	case 5: return &v->wave_start;
	case 6: return &v->wave_end;
	default: return &v->wave_loop;
	}
}

uint16_t c352_read(c352_t *c, uint32_t offset)
{
	if (offset < 0x100)
		return *reg_ptr(c, offset);
	if (offset == 0x200)
		return c->control;
	return 0;
}

void c352_write(c352_t *c, uint32_t offset, uint16_t data, uint16_t mem_mask)
{
	if (offset < 0x100) {
		uint16_t *p = reg_ptr(c, offset);
		*p = (uint16_t)((*p & ~mem_mask) | (data & mem_mask));
	} else if (offset == 0x200) {
		c->control = (uint16_t)((c->control & ~mem_mask) | (data & mem_mask));
	} else if (offset == 0x202) {   // execute key-ons / key-offs (16-bit accesses only)
		if (mem_mask != 0xffff)
			return;
		for (int i = 0; i < 32; i++) {
			c352_voice_t *v = &c->v[i];
			if (v->flags & FLG_KEYON) {
				v->pos = ((uint32_t)v->wave_bank << 16) | v->wave_start;
				v->sample = 0;
				v->last_sample = 0;
				v->counter = 0xffff;
				v->flags |= FLG_BUSY;
				v->flags &= (uint16_t)~(FLG_KEYON | FLG_LOOPHIST);
				v->curr_vol[0] = v->curr_vol[1] = 0;
				v->curr_vol[2] = v->curr_vol[3] = 0;
			}
			if (v->flags & FLG_KEYOFF) {
				v->flags &= (uint16_t)~(FLG_BUSY | FLG_KEYOFF);
				v->counter = 0xffff;
			}
		}
	}
}
