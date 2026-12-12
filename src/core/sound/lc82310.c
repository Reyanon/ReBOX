/*  Sanyo LC82310 MP3 decoder, ported to C99 from MAME 0.289 src/devices/sound/lc82310.cpp (license: BSD-3-Clause,
    copyright-holders: windyfairy): see lc82310.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include <stdlib.h>
#include <string.h>

#include "lc82310.h"
#include "../rbx.h"

enum { ACCEPTING_CMD, ACCEPTING_PARAM };
enum { CMD_UNK13_VOL = 0x13, CMD_UNK15_VOL = 0x15 };

#define MP3DATA_SIZE ((uint32_t)sizeof(((lc82310_t *)0)->mp3data))

void lc82310_init(lc82310_t *c)
{
	lc82310_ahead *a = c->ahead;
	memset(c, 0, sizeof(*c));
	c->ahead = a;
	c->frame_sample_rate = 44100;
	c->stream_rate = 44100;
	c->gain[0] = c->gain[1] = 1.0f;   // (MAME: the stream's output gain until a volume command)
	mp3_audio_clear(&c->dec);
	lc82310_reset(c);
}

void lc82310_reset(lc82310_t *c)
{
	c->output_gain[0] = c->output_gain[1] = 0.0f;
	c->csctl = 0;
	c->ckctl = 0;
	c->dictl = 0;
	c->doctl = 0;
	c->ctl_bits = 0;
	c->ctl_byte = 0;
	c->ctl_out_byte = 0;
	c->ctl_state = ACCEPTING_CMD;
	lc82310_reset_playback(c);
}

void lc82310_reset_playback(lc82310_t *c)
{
	lc82310_ahead_drop(c);
	memset(c->mp3data, 0, sizeof(c->mp3data));
	memset(c->samples, 0, sizeof(c->samples));
	mp3_audio_clear(&c->dec);
	c->mp3data_count = 0;
	c->sample_count = 0;
	c->samples_idx = 0;
	c->frame_channels = 2;
}

void lc82310_zcsctl_w(lc82310_t *c, int state) { c->csctl = (uint8_t)state; }

static void handle_command(lc82310_t *c, uint8_t cmd, uint8_t param)
{
	if (cmd == CMD_UNK13_VOL || cmd == CMD_UNK15_VOL) {
		// These are calculated based on the configurable values in-game vs what is sent to the MP3 decoder
		static const float gain_table[] = {
			1.0f,                                // 0
			30.0f / 31.0f, 29.0f / 31.0f, 28.0f / 31.0f, 27.0f / 31.0f, 26.0f / 31.0f, 25.0f / 31.0f, 24.0f / 31.0f,
			23.0f / 31.0f, 22.0f / 31.0f, 21.0f / 31.0f, 20.0f / 31.0f, 19.0f / 31.0f, 18.0f / 31.0f, 17.0f / 31.0f,
			16.0f / 31.0f, 15.0f / 31.0f, 14.0f / 31.0f, 13.0f / 31.0f, 12.0f / 31.0f, 11.0f / 31.0f, 10.0f / 31.0f,
			9.0f / 31.0f,                        // 22
			8.5f / 31.0f, 8.0f / 31.0f, 7.0f / 31.0f, 6.0f / 31.0f, 5.5f / 31.0f, 5.0f / 31.0f, 4.5f / 31.0f,
			4.0f / 31.0f, 3.5f / 31.0f, 3.0f / 31.0f, 2.75f / 31.0f, 2.5f / 31.0f, 2.25f / 31.0f, 2.0f / 31.0f,   // 36
			(float)((1.0 + (1.0 / 6) * 5) / 31.0), (float)((1.0 + (1.0 / 6) * 4) / 31.0),
			(float)((1.0 + (1.0 / 6) * 3) / 31.0), (float)((1.0 + (1.0 / 6) * 2) / 31.0),
			(float)((1.0 + (1.0 / 6) * 1) / 31.0),                                                                // 41
			1.0f / 31.0f,                        // 42
			(float)(((1.0 / 34) * 33) / 31.0), (float)(((1.0 / 34) * 32) / 31.0), (float)(((1.0 / 34) * 31) / 31.0),
			(float)(((1.0 / 34) * 30) / 31.0), (float)(((1.0 / 34) * 29) / 31.0), (float)(((1.0 / 34) * 28) / 31.0),
			(float)(((1.0 / 34) * 27) / 31.0), (float)(((1.0 / 34) * 26) / 31.0), (float)(((1.0 / 34) * 25) / 31.0),
			(float)(((1.0 / 34) * 24) / 31.0), (float)(((1.0 / 34) * 23) / 31.0), (float)(((1.0 / 34) * 22) / 31.0),
			(float)(((1.0 / 34) * 21) / 31.0), (float)(((1.0 / 34) * 20) / 31.0), (float)(((1.0 / 34) * 19) / 31.0),
			(float)(((1.0 / 34) * 18) / 31.0), (float)(((1.0 / 34) * 17) / 31.0), (float)(((1.0 / 34) * 16) / 31.0),
			(float)(((1.0 / 34) * 15) / 31.0), (float)(((1.0 / 34) * 14) / 31.0), (float)(((1.0 / 34) * 13) / 31.0),
			(float)(((1.0 / 34) * 12) / 31.0), (float)(((1.0 / 34) * 11) / 31.0), (float)(((1.0 / 34) * 10) / 31.0),
			(float)(((1.0 / 34) * 9) / 31.0), (float)(((1.0 / 34) * 8) / 31.0), (float)(((1.0 / 34) * 7) / 31.0),
			(float)(((1.0 / 34) * 6) / 31.0), (float)(((1.0 / 34) * 5) / 31.0), (float)(((1.0 / 34) * 4) / 31.0),
			(float)(((1.0 / 34) * 3) / 31.0), (float)(((1.0 / 34) * 2) / 31.0), (float)(((1.0 / 34) * 1) / 31.0),  // 75
			0.0f,                                // 76
		};
		typedef char gain_table_check[sizeof(gain_table) / sizeof(gain_table[0]) == 0x4d ? 1 : -1];
		const int speaker_idx = cmd == CMD_UNK15_VOL ? 1 : 0;   // guessed, both are set at the same time in current use cases
		c->output_gain[speaker_idx] = gain_table[param < 0x4c ? param : 0x4c];
		c->gain[speaker_idx] = c->output_gain[speaker_idx];   // (set_output_gain)
	}
}

void lc82310_ckctl_w(lc82310_t *c, int state)
{
	if (c->csctl == 0 && c->ckctl == 0 && state == 1) {
		c->ctl_byte |= (uint8_t)(c->dictl << c->ctl_bits);
		c->ctl_bits++;

		if (c->ctl_bits > 7) {
			if (c->ctl_state == ACCEPTING_CMD) {
				// Expected to be able to read the return value while sending the second byte
				c->ctl_out_byte = 0;
				c->ctl_cmd = c->ctl_byte;
				c->ctl_state = ACCEPTING_PARAM;
			} else if (c->ctl_state == ACCEPTING_PARAM) {
				handle_command(c, c->ctl_cmd, c->ctl_byte);
				c->ctl_state = ACCEPTING_CMD;
			}
			c->ctl_byte = 0;
			c->ctl_bits = 0;
		}

		c->doctl = c->ctl_out_byte & 1;
		c->ctl_out_byte >>= 1;
	}
	c->ckctl = (uint8_t)state;
}

void lc82310_dictl_w(lc82310_t *c, int state) { c->dictl = (uint8_t)state; }
int lc82310_doctl_r(const lc82310_t *c) { return c->doctl; }
int lc82310_demand_r(const lc82310_t *c) { return c->mp3data_count < MP3DATA_SIZE; }

void lc82310_dimpg_w(lc82310_t *c, uint8_t data)
{
	if (c->mp3data_count >= MP3DATA_SIZE) {
		// Drop a byte if the buffer is full and it's still trying to send data
		memmove(c->mp3data, c->mp3data + 1, MP3DATA_SIZE - 1);
		c->mp3data_count--;
	}
	c->mp3data[c->mp3data_count++] = data;
}

// ---- decoding ahead (lc82310.h) ----
#define AH_N 4          // frames queued at most
#define AH_IN 1448      // a frame and the next header (layer III, not free format: 1441 bytes at most)
typedef struct {
	uint8_t in[AH_IN];
	int in_len, fresh;  // fresh: dec holds the state to start from (else the item before's result)
	int ret, pos, count, rate, ch;
	mp3_audio dec;      // decoded: the state after
	int16_t pcm[1152 * 2];
} ah_item;
struct lc82310_ahead {
	ah_item it[AH_N];
	unsigned head, tail;    // (emulation thread) taken, queued
	unsigned done;          // (worker) decoded
	int plan_off;           // the next frame to queue: its place in the buffer, its header's (the last queued's)
	uint8_t plan_hdr[4];
	mp3_audio w;            // (worker) the state the next item starts from
	uint32_t taken, here, missed; // (stats)
};
static lc82310_ahead *s_ah;   // the job's
static unsigned s_ah_want;

int lc82310_ahead_start(lc82310_t *c)
{
	if (c->ahead)
		return 0;
	lc82310_ahead *a = (lc82310_ahead *)calloc(1, sizeof(*a));
	if (!a)
		return -1;
	c->ahead = a;
	s_ah = a;
	return 0;
}

void lc82310_ahead_stop(lc82310_t *c)
{
	if (!c->ahead)
		return;
	rbx_aux2_sync();
	if (s_ah == c->ahead)
		s_ah = NULL;
	free(c->ahead);
	c->ahead = NULL;
}

void lc82310_ahead_job(void)
{
	lc82310_ahead *a = s_ah;
	if (!a)
		return;
	unsigned d = __atomic_load_n(&a->done, __ATOMIC_ACQUIRE);
	const unsigned t = __atomic_load_n(&a->tail, __ATOMIC_ACQUIRE);
	while (d != t) {
		ah_item *it = &a->it[d % AH_N];
		if (it->fresh)
			a->w = it->dec;
		it->ret = mp3_audio_decode_buffer(&a->w, it->in, &it->pos, it->in_len, it->pcm, &it->count, &it->rate, &it->ch);
		it->dec = a->w;
		__atomic_store_n(&a->done, ++d, __ATOMIC_RELEASE);
	}
}

void lc82310_ahead_stats(const lc82310_t *c, uint32_t *taken, uint32_t *here, uint32_t *missed)
{
	*taken = c->ahead ? c->ahead->taken : 0;
	*here = c->ahead ? c->ahead->here : 0;
	*missed = c->ahead ? c->ahead->missed : 0;
}

void lc82310_ahead_drop(lc82310_t *c)
{
	lc82310_ahead *a = c->ahead;
	if (!a)
		return;
	if (a->head != a->tail) {
		rbx_aux2_sync();   // (the worker done with the items: done == tail)
		a->missed++;
	}
	a->head = a->tail;   // (the counts only go up: a late run of the job finds nothing to do)
	a->plan_off = 0;
}

static int ah_ready(void) { return (int)(__atomic_load_n(&s_ah->done, __ATOMIC_ACQUIRE) - s_ah_want) > 0; }

// the decode of the call fill_buffer is about to make, from the queue: 1 when taken (as mp3_audio_decode_buffer's
// results), 0 when not queued (all ahead dropped)
static int ahead_take(lc82310_t *c, int *pos, int *count, int *rate, int *ch, int *ret)
{
	lc82310_ahead *a = c->ahead;
	if (a->head == a->tail)
		return 0;
	const ah_item *it = &a->it[a->head % AH_N];
	const int fs = c->dec.found_stream ? mp3_audio_next_frame(c->dec.header, c->dec.free_format_bytes, c->mp3data,
	                                                         (int)c->mp3data_count) : 0;
	if (!fs || it->in_len != fs + 4 || memcmp(it->in, c->mp3data, (size_t)fs + 4)) {
		lc82310_ahead_drop(c);
		return 0;
	}
	s_ah_want = a->head;
	if (!ah_ready())
		rbx_aux2_wait_until(ah_ready);
	*ret = it->ret;
	*pos = it->pos;
	*count = it->count;
	*rate = it->rate;
	*ch = it->ch;
	c->dec = it->dec;
	if (it->count > 0)   // (what the decode wrote: count pairs of ch samples)
		memcpy(c->samples, it->pcm, (size_t)it->count * (size_t)it->ch * sizeof(int16_t));
	a->head++;
	a->taken++;
	return 1;
}

// after a render: the frames the decoder will take next that are whole in the buffer, queued (the worker kicked)
static void ahead_plan(lc82310_t *c)
{
	lc82310_ahead *a = c->ahead;
	if (!c->dec.found_stream)
		return;
	int queued = 0;
	while (a->tail - a->head < AH_N) {
		const int fresh = a->tail == a->head;
		const int off = fresh ? 0 : a->plan_off;
		const int fs = mp3_audio_next_frame(fresh ? c->dec.header : a->plan_hdr, c->dec.free_format_bytes,
		                                    c->mp3data + off, (int)c->mp3data_count - off);
		if (!fs || fs + 4 > AH_IN)
			break;
		ah_item *it = &a->it[a->tail % AH_N];
		it->fresh = fresh;
		if (fresh)
			it->dec = c->dec;
		memcpy(it->in, c->mp3data + off, (size_t)fs + 4);
		it->in_len = fs + 4;
		memcpy(a->plan_hdr, c->mp3data + off, 4);
		a->plan_off = off + fs;
		__atomic_store_n(&a->tail, a->tail + 1, __ATOMIC_RELEASE);
		queued = 1;
	}
	if (queued)
		rbx_aux2_kick();
}

// MAME fill_buffer: 1 when the frames' rate changed
static int fill_buffer(lc82310_t *c)
{
	int pos = 0, frame_sample_rate = 0, count = 0, channels = 0, decoded_frame = 0;
	if (!c->ahead || !ahead_take(c, &pos, &count, &frame_sample_rate, &channels, &decoded_frame)) {
		decoded_frame = mp3_audio_decode_buffer(&c->dec, c->mp3data, &pos, (int)c->mp3data_count, c->samples, &count,
		                                        &frame_sample_rate, &channels);
		if (c->ahead && decoded_frame && count > 0)
			c->ahead->here++;
	} else if (!decoded_frame || count <= 0 || pos <= 0)
		lc82310_ahead_drop(c);   // (the buffer not moved on as the queue was planned)
	else
		c->ahead->plan_off -= pos;
	c->sample_count = count;
	c->frame_channels = channels;
	c->samples_idx = 0;

	if (!decoded_frame || c->sample_count <= 0) {
		// Frame decode failed
		if (c->mp3data_count >= MP3DATA_SIZE) {
			memmove(c->mp3data, c->mp3data + 1, MP3DATA_SIZE - 1);
			c->mp3data_count--;
		}
		return 0;
	}

	memmove(c->mp3data, c->mp3data + pos, MP3DATA_SIZE - (uint32_t)pos);
	c->mp3data_count -= (uint32_t)pos;

	// Sample rate changed
	if ((uint32_t)frame_sample_rate != c->frame_sample_rate) {
		c->frame_sample_rate = (uint32_t)frame_sample_rate;
		return 1;
	}
	return 0;
}

// MAME append_buffer
static void append_buffer(lc82310_t *c, int16_t *dst, int *pos, int scount)
{
	const int s1 = scount - *pos < c->sample_count ? scount - *pos : c->sample_count;
	const int words_per_sample = c->frame_channels < 2 ? c->frame_channels : 2;

	for (int i = 0; i < s1; i++) {
		dst[2 * *pos] = c->samples[c->samples_idx * words_per_sample];
		dst[2 * *pos + 1] = c->samples[c->samples_idx * words_per_sample + (words_per_sample >> 1)];
		c->samples_idx++;
		(*pos)++;
		if (c->samples_idx >= c->sample_count) {
			c->sample_count = 0;
			return;
		}
	}
}

// MAME sound_stream_update: csamples pairs at the stream's rate (zeros where MAME's stream keeps none)
static void stream_update(lc82310_t *c, int16_t *dst, int csamples)
{
	int pos = 0;
	memset(dst, 0, (size_t)csamples * 2 * sizeof(int16_t));
	while (pos < csamples) {
		if (c->sample_count == 0 && fill_buffer(c))
			return;   // (the rest silent; the next update at the new rate)
		if (c->sample_count <= 0)
			return;
		append_buffer(c, dst, &pos, csamples);
	}
}

#define CHUNK 512
// (d * f) / d_out truncated toward zero, as the 64-bit division: |d| <= 65535, f < d_out <= 65536, inv = 0xffffffff / d_out
static inline int32_t lerp_part(int32_t d, uint32_t f, uint32_t d_out, uint32_t inv)
{
	const uint32_t n = (uint32_t)(d < 0 ? -d : d) * f;
	uint32_t q = (uint32_t)(((uint64_t)n * inv) >> 32);   // (q or a little under)
	while (n - q * d_out >= d_out)
		q++;
	return d < 0 ? -(int32_t)q : (int32_t)q;
}
void lc82310_render(lc82310_t *c, int32_t *mix, int n, uint32_t out_rate)
{
	int16_t src[(CHUNK * 2 + 2) * 2];   // (rates up to twice out_rate: the MP3 rates are at most 48 kHz)
	if (n <= 0 || !out_rate)
		return;
	c->stream_rate = c->frame_sample_rate;   // (MAME: update_sample_rate at the sync after the change)
	uint32_t rate = c->stream_rate;
	if (rate > out_rate * 2)
		rate = out_rate * 2;
	const float g0 = c->gain[0], g1 = c->gain[1];
	while (n > 0) {
		const int k_n = n < CHUNK ? n : CHUNK;
		const uint64_t end = (uint64_t)c->rs_pos + (uint64_t)k_n * rate;
		const int m = (int)(end / out_rate);   // (the source pairs this chunk passes)
		src[0] = c->rs_last[0];
		src[1] = c->rs_last[1];
		stream_update(c, src + 2, m);
		if (out_rate <= 65536 && c->rs_pos < out_rate) {
			// (the same steps without 64-bit divisions: the place moved on by rate each pair, the products
			// |difference| * f below 2^32, divided through a reciprocal)
			const uint32_t inv = 0xffffffffu / out_rate;
			uint32_t f = c->rs_pos;
			int k = 0;
			for (int j = 0; j < k_n; j++) {
				const int k2 = k < m ? k + 1 : k;
				int32_t l = src[2 * k], r = src[2 * k + 1];
				if (f) {
					l += lerp_part(src[2 * k2] - l, f, out_rate, inv);
					r += lerp_part(src[2 * k2 + 1] - r, f, out_rate, inv);
				}
				mix[2 * j] += (int32_t)((float)l * g0);
				mix[2 * j + 1] += (int32_t)((float)r * g1);
				f += rate;
				while (f >= out_rate) {
					f -= out_rate;
					k++;
				}
			}
		} else
		for (int j = 0; j < k_n; j++) {
			const uint64_t p = (uint64_t)c->rs_pos + (uint64_t)j * rate;
			const int k = (int)(p / out_rate);
			const int32_t f = (int32_t)(p % out_rate);
			const int k2 = k < m ? k + 1 : k;
			const int32_t l = src[2 * k] + (int32_t)(((int64_t)(src[2 * k2] - src[2 * k]) * f) / (int32_t)out_rate);
			const int32_t r = src[2 * k + 1] +
			                  (int32_t)(((int64_t)(src[2 * k2 + 1] - src[2 * k + 1]) * f) / (int32_t)out_rate);
			mix[2 * j] += (int32_t)((float)l * g0);
			mix[2 * j + 1] += (int32_t)((float)r * g1);
		}
		c->rs_last[0] = src[2 * m];
		c->rs_last[1] = src[2 * m + 1];
		c->rs_pos = (uint32_t)(end - (uint64_t)m * out_rate);
		mix += 2 * k_n;
		n -= k_n;
	}
	if (c->ahead)
		ahead_plan(c);
}
