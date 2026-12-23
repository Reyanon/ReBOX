#include "sampler.h"
#include "frontend/audio.h"

#include <math.h>
#include <string.h>

#include <psp2/audioout.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/threadmgr.h>

#include "frontend/audio_gain.h"
#include "platform/timer.h"
#include "frontend/resample.h"
#include "frontend/settings.h"
#include "platform/log.h"

#ifdef RBX_AUDIO_DUMP
#include <stdio.h>
#include <stdlib.h>
#define RBX_AUDIO_DUMP_SAMPLES (48000 * 60) // 60 s (sample pairs)
static uint32_t *s_dump_buf[2];
static uint32_t s_dump_n[2];
static int s_dump_done[2];

void rbx_audio_dump(const char *path, int slot, const int16_t *samples, int frames)
{
	if (s_dump_done[slot])
		return;
	if (!s_dump_buf[slot])
		s_dump_buf[slot] = (uint32_t *)malloc(RBX_AUDIO_DUMP_SAMPLES * sizeof(uint32_t));
	const uint32_t *src = (const uint32_t *)samples;
	for (int i = 0; i < frames && s_dump_n[slot] < RBX_AUDIO_DUMP_SAMPLES; i++)
		s_dump_buf[slot][s_dump_n[slot]++] = src[i];
	if (s_dump_n[slot] >= RBX_AUDIO_DUMP_SAMPLES) {
		FILE *f = fopen(path, "wb");
		if (f) {
			fwrite(s_dump_buf[slot], sizeof(uint32_t), s_dump_n[slot], f);
			fclose(f);
		}
		s_dump_done[slot] = 1;
		RBX_LOG("audio: dump slot %d -> %s (%u samples)", slot, path, s_dump_n[slot]);
	}
}
#endif

#define GRAIN       256              // samples per sceAudioOutOutput call (multiple of 64)
#define RING_FRAMES 8192             // ring buffer size (sample pairs, power of 2, ~170ms)
#define RING_MASK   (RING_FRAMES - 1)
#define PREFILL     1600             // prefill before start (2 frames; = DRC_TARGET, the start waits for s_drc_target)
#define OUT_BUFS    3                // number of rotating output buffers

// single-producer (emu thread) / single-consumer (output thread) ring buffer. Sample pairs stored as uint32
static uint32_t s_ring[RING_FRAMES];
static volatile uint32_t s_head; // total written by producer
static volatile uint32_t s_tail; // total read by consumer

static volatile int32_t s_drc_target;   // (DRC below)
static int s_port = -1;
static SceUID s_thread = -1;
static volatile int s_running;
static volatile int s_reset; // main asks the output thread to start the ring over
static volatile uint32_t s_underruns, s_overflows;

/* (ADR-265) A gap filled from the sound just played. When the emulation falls behind (a frame slower than the display)
   the ring runs dry; the output thread then played silence for the rest of the grain: a click or a gap in the music.
   Now it continues the sound it has played instead: the last 2.7 ms are matched against the sound 4-16 ms before
   (the best normalized correlation, the mono mix), and the output goes on as a copy of what it played that period
   ago (each sample = the one played p samples before), so the pitch stays and the joint follows the waveform. Short
   crossfades at the joint and back to the real sound when it comes; after 40 ms in a row the copy fades out over
   50 ms (a long stall goes quiet, it does not buzz). After a gap the real sound waits for 2 grains in the ring
   (the copy goes on meanwhile), so the next frame's jitter does not open a new gap at once. A gap starts while the
   ring still has a few real pairs (under a grain + 64): they end the grain crossfaded into the copy. The data folder file
   "audgap" turns it off (silence as before) */
#define HIST     2048                     // the sound played (sample pairs, power of 2)
#define HMASK    (HIST - 1)
#define CW       128                      // the matched window
#define PMIN     192                      // the period searched: 4 - 16 ms
#define PMAX     768
#define XF       64                       // the crossfades
#define CMAX     (RBX_AUDIO_RATE / 25)    // 40 ms of copy at full level
#define CFADE    (RBX_AUDIO_RATE / 20)    // then 50 ms down to nothing
static uint32_t s_hist[HIST];
static uint32_t s_hn;            // pairs played (the history's end)
static int s_gap_on = 1;
static volatile uint32_t s_gaps, s_gap_pairs;   // (stats: grains with a gap, pairs made)
static inline uint32_t pair_mix(uint32_t a, uint32_t b, int w)   // (a to b, w of 256 b's)
{
	const int32_t l = ((int32_t)(int16_t)(a & 0xffff) * (256 - w) + (int32_t)(int16_t)(b & 0xffff) * w) >> 8;
	const int32_t r = ((int32_t)(int16_t)(a >> 16) * (256 - w) + (int32_t)(int16_t)(b >> 16) * w) >> 8;
	return (uint16_t)l | (uint32_t)(uint16_t)r << 16;
}
static inline uint32_t pair_scale(uint32_t a, int g)   // (g of 256)
{
	const int32_t l = ((int32_t)(int16_t)(a & 0xffff) * g) >> 8, r = ((int32_t)(int16_t)(a >> 16) * g) >> 8;
	return (uint16_t)l | (uint32_t)(uint16_t)r << 16;
}
static inline float pair_mono(uint32_t a) { return (float)((int16_t)(a & 0xffff) + (int16_t)(a >> 16)); }
// the period p (PMIN-PMAX) whose sound before best matches the last CW pairs played
static int gap_period(void)
{
	if (s_hn < PMAX + CW)
		return PMIN;
	static float m[PMAX + CW];
	const uint32_t base = s_hn - PMAX - CW;
	for (int k = 0; k < PMAX + CW; k++)
		m[k] = pair_mono(s_hist[(base + (uint32_t)k) & HMASK]);
	const float *const t = m + PMAX;   // (the last CW)
	float et = 0.0f;
	for (int k = 0; k < CW; k++)
		et += t[k] * t[k];
	if (et < (float)CW * 64.0f)   // (near silence: any period)
		return PMIN;
	float best = -2.0f;
	int bp = PMIN;
	for (int p = PMIN; p <= PMAX; p += 2) {
		const float *const q = t - p;
		float c = 0.0f, e = 0.0f;
		for (int k = 0; k < CW; k++) {
			c += t[k] * q[k];
			e += q[k] * q[k];
		}
		const float sc = c / sqrtf(e * et + 1.0f);
		if (sc > best) {
			best = sc;
			bp = p;
		}
	}
	return bp;
}

// (ADR-305) the staging queue: the frames' samples (int16 pairs) and a chunk a push {where, how many, step}; the
// emulation thread writes (s_sw, s_cw), the output thread reads (s_sr, s_cr)
#define STAGE_PAIRS  8192
#define STAGE_MASK   (STAGE_PAIRS - 1)
#define STAGE_CHUNKS 32
struct stage_chunk { uint32_t at, n, step; };
static int16_t s_stage[STAGE_PAIRS * 2] __attribute__((aligned(16)));
static struct stage_chunk s_chunk[STAGE_CHUNKS];
static volatile uint32_t s_sw, s_sr, s_cw, s_cr;
static int s_stage_on = 1;
static void stage_drain(void);

static int audio_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	// sceAudioOutOutput may return before the hardware has read the whole buffer. Overwriting a single buffer right away
	// corrupts the tail of each grain (256 samples), producing a 187.5Hz tone -> rotate 3 buffers
	static uint32_t bufs[OUT_BUFS][GRAIN] __attribute__((aligned(64)));
	int cur = 0;
	int started = 0;
	int gp = 0;              // (a gap: its period; 0 none)
	uint32_t grun = 0;       // (pairs of copy in a row)
	int fade_in = 0;         // (pairs of crossfade back to the real sound left)

	while (s_running) {
		if (__atomic_load_n(&s_reset, __ATOMIC_ACQUIRE)) { // (a new game: empty ring, prefill again)
			s_sr = s_sw;   // (ADR-305: the samples not made yet dropped too)
			s_cr = s_cw;
			started = 0;
			gp = 0;
			grun = 0;
			fade_in = 0;
			__atomic_store_n(&s_reset, 0, __ATOMIC_RELEASE);
		}
		stage_drain();   // (ADR-305: the frames pushed since, made here)
		uint32_t head = __atomic_load_n(&s_head, __ATOMIC_ACQUIRE);
		uint32_t tail = s_tail;
		uint32_t avail = head - tail;

		if (!started) {
			if (avail < (uint32_t)s_drc_target) {   // (PREFILL, and the frame buffer's frame: the DRC target, ADR-195)
				sceKernelDelayThread(1000);
				continue;
			}
			started = 1;
		}

		uint32_t *buf = bufs[cur];
		cur = (cur + 1) % OUT_BUFS;
		uint32_t n = avail < GRAIN ? avail : GRAIN;
		if (!s_gap_on) {
			for (uint32_t i = 0; i < n; i++)
				buf[i] = s_ring[(tail + i) & RING_MASK];
			if (n < GRAIN) {
				memset(buf + n, 0, (GRAIN - n) * sizeof(uint32_t));
				s_underruns++;
			}
			__atomic_store_n(&s_tail, tail + n, __ATOMIC_RELEASE);
		} else {
			int start = 0;
			if (gp && avail < 2 * GRAIN)   // (in a gap: the real sound back once 2 grains are there)
				n = 0;
			else if (!gp && avail < GRAIN + XF) {   // (a gap from this grain: its last real pairs crossfaded into the
				start = 1;                         // copy; the ring's rest waits for the end of the gap)
				if (n > GRAIN - XF)
					n = GRAIN - XF;
			}
			// the real sound (after a gap: crossfaded in from the copy)
			for (uint32_t i = 0; i < n; i++) {
				uint32_t v = s_ring[(tail + i) & RING_MASK];
				if (fade_in) {
					const uint32_t g = pair_scale(s_hist[(s_hn - (uint32_t)gp) & HMASK], grun >= CMAX + CFADE ? 0 :
						grun > CMAX ? (int)(256 - (grun - CMAX) * 256 / CFADE) : 256);
					v = pair_mix(g, v, 256 - fade_in * 256 / XF);
					fade_in--;
				}
				buf[i] = v;
				s_hist[s_hn++ & HMASK] = v;
			}
			if (n < GRAIN) {   // (a gap: the copy of the sound one period before)
				if (start) {
					gp = gap_period();
					grun = 0;
					s_underruns++;
					s_gaps++;
					const uint32_t xf = n < XF ? n : XF;   // (the last real pairs crossfaded into the copy)
					for (uint32_t j = 0; j < xf; j++) {
						const uint32_t at = s_hn - xf + j;
						const uint32_t v = pair_mix(s_hist[at & HMASK], s_hist[(at - (uint32_t)gp) & HMASK],
							(int)((j + 1) * 256 / (xf + 1)));
						s_hist[at & HMASK] = v;
						buf[n - xf + j] = v;
					}
				}
				for (uint32_t i = n; i < GRAIN; i++, grun++) {
					const int g = grun >= CMAX + CFADE ? 0 : grun > CMAX ? (int)(256 - (grun - CMAX) * 256 / CFADE) : 256;
					const uint32_t v = pair_scale(s_hist[(s_hn - (uint32_t)gp) & HMASK], g);
					buf[i] = v;
					s_hist[s_hn++ & HMASK] = v;
				}
				s_gap_pairs += GRAIN - n;
				fade_in = XF;
			} else if (gp && !fade_in) {
				gp = 0;
				grun = 0;
			}
			__atomic_store_n(&s_tail, tail + n, __ATOMIC_RELEASE);
		}

#ifdef RBX_AUDIO_DUMP
		if (started)
			rbx_audio_dump("ux0:data/rebox/dump_out.raw", 1, (const int16_t *)buf, GRAIN);
#endif
		sceAudioOutOutput(s_port, buf); // blocks until the hardware consumes it
	}
	return 0;
}

static int32_t s_drc_err;
static int32_t s_drc_bias;  // clock correction in ppm * 256
static int s_block = 1;   // (ADR-180: 0 = the gain a pair at a time as before, "feaudold")
static volatile int32_t s_drc_ppm;
// The output port and thread live as long as the app (in-app game switching): each game only starts the ring over.
// (Opening a port per game leaked ports: a port still in sceAudioOutOutput is not released, and after 8 games the
// open failed, 0x80260005)
static void ring_restart(void)
{
	if (s_thread >= 0) { // the output thread drops its prefilled state (waits at most one grain)
		__atomic_store_n(&s_reset, 1, __ATOMIC_RELEASE);
		for (int i = 0; i < 200 && __atomic_load_n(&s_reset, __ATOMIC_ACQUIRE); i++)
			sceKernelDelayThread(500);
	}
	s_tail = s_head;
	s_drc_err = 0;
	s_drc_bias = 0;
	s_drc_ppm = 0;
	s_underruns = s_overflows = 0;
	rbx_resample_init();
}

void rbx_audio_set_gap(int on)
{
	SceIoStat st;
	s_gap_on = on && sceIoGetstat(RBX_DATA_DIR "audgap", &st) < 0;
}

int rbx_audio_init(void)
{
	SceIoStat st;
	s_gap_on = 0;   // (ADR-460: rbx_audio_set_gap turns it on for the Cave boards)
	s_stage_on = sceIoGetstat(RBX_DATA_DIR "audsync", &st) < 0;
	if (s_port >= 0) {
		ring_restart();
		return 0;
	}
	s_head = s_tail = 0;
	ring_restart();
	s_port = sceAudioOutOpenPort(SCE_AUDIO_OUT_PORT_TYPE_MAIN, GRAIN, RBX_AUDIO_RATE,
		SCE_AUDIO_OUT_MODE_STEREO);
	if (s_port < 0) {
		RBX_LOG("audio: open port failed 0x%08x", s_port);
		return -1;
	}

	s_running = 1;
	// highest user priority. Core affinity decided in M3
	// (ADR-305: CPU1, the mostly idle core: it now makes the ring too, and on CPU0 it would take the emulation thread's time)
	s_thread = sceKernelCreateThread("rbx_audio", audio_thread, 64, 0x4000, 0, SCE_KERNEL_CPU_MASK_USER_1, NULL);
	if (s_thread < 0) {
		RBX_LOG("audio: thread create failed 0x%08x", s_thread);
		sceAudioOutReleasePort(s_port);
		s_port = -1;
		return -1;
	}
	sceKernelStartThread(s_thread, 0, NULL);
	rbx_sampler_watch(s_thread);
	RBX_LOG("audio: %d Hz, grain %d, ring %d, rounding %s, %s, %s", RBX_AUDIO_RATE, GRAIN, RING_FRAMES,
		rbx_resample_fast_rint() ? "vcvtr" : "lrintf", rbx_resample_neon() && s_block ? "NEON block" : "as before",
		s_stage_on ? "made on the output thread" : "made in the push");
	return 0;
}

void rbx_audio_fini(void)
{
	if (s_gaps)
		RBX_LOG("audio: %u gaps filled, %.1f ms made", (unsigned)s_gaps, s_gap_pairs * 1000.0 / RBX_AUDIO_RATE);
	s_gaps = s_gap_pairs = 0;
	ring_restart(); // (game end: what is left in the ring is not played; the port stays for the next game)
	gain_reset();
}

void rbx_audio_shutdown(void)
{
	if (s_thread >= 0) {
		s_running = 0;
		sceKernelWaitThreadEnd(s_thread, NULL, NULL); // (the thread ends itself; it is not deleted while running)
		s_thread = -1;
	}
	if (s_port >= 0) {
		const int r = sceAudioOutReleasePort(s_port);
		if (r < 0)
			RBX_LOG("audio: release port failed 0x%08x", r);
		s_port = -1;
	}
}

// --- dynamic rate control (DRC, docs/RULES.md section 3) ---
// The Vita display is 59.94Hz, so 800 samples per frame falls slightly short of 48kHz consumption. Input is stretched or
// shrunk within ±0.5% (16-tap resampling, resample.c) to keep the ring buffer fill at the target (2 frames).
#define DRC_TARGET   1600                  // target fill (sample pairs); also the gain's scale (ppm per pair of error)
#define DRC_MAX_PPM  5000                  // max adjustment 0.5%
// (ADR-195) the frame buffer shows each picture a frame later: the ring holds a frame more (800 pairs) so the sound
// comes as much later and stays with the picture. The gain stays that of DRC_TARGET
static volatile int32_t s_drc_target = DRC_TARGET;   // (declared above for the prefill)
void rbx_audio_set_extra_frames(int frames)
{
	s_drc_target = DRC_TARGET + (frames > 0 ? frames : 0) * (RBX_AUDIO_RATE / 60);
}
static int16_t s_drc_out[(RBX_RESAMPLE_MAX_IN + RBX_RESAMPLE_MAX_IN / 64 + 4) * 2] __attribute__((aligned(16)));
void rbx_audio_set_level(int normalize, int volume)
{
	gain_set_level(normalize, (volume * 256 + 50) / 100);
}
void rbx_audio_set_old(int old)
{
	s_block = !old;
	rbx_resample_set_neon(!old);
}
// s_drc_err: low-passed fill error (sample pairs * 256); s_drc_ppm: current adjustment (stats). Both above rbx_audio_init

static void ring_put(uint32_t *head, uint32_t tail, int16_t l, int16_t r)
{
	if (*head - tail >= RING_FRAMES) {
		s_overflows++;
		return;
	}
	s_ring[*head & RING_MASK] = (uint16_t)l | ((uint32_t)(uint16_t)r << 16);
	(*head)++;
}

#ifdef RBX_ENABLE_LOG
uint32_t g_audio_push_us[2];   // (the resample, the gain: us summed, main.c logs them)
#endif
// the resample and the gain of a frame's samples into the ring (the emulation thread, or the output thread: ADR-305)
static void push_mix(const int16_t *samples, int frames, uint32_t step)
{
	uint32_t head = s_head;
	uint32_t tail = __atomic_load_n(&s_tail, __ATOMIC_ACQUIRE);
#ifdef RBX_ENABLE_LOG
	const uint64_t tr0 = rbx_time_us();
#endif
	int n = rbx_resample(samples, frames, step, s_drc_out);
#ifdef RBX_ENABLE_LOG
	const uint64_t tr1 = rbx_time_us();
	g_audio_push_us[0] += (uint32_t)(tr1 - tr0);
#endif
	if (s_block) {   // (ADR-180: the gain over the block in registers; the ring's room taken once, tail as read above)
		const uint32_t used = head - tail;
		const int room = used >= RING_FRAMES ? 0 : (int)(RING_FRAMES - used), nw = n < room ? n : room;
		gain_block(s_drc_out, n, s_ring, head, RING_MASK, nw);
#ifdef RBX_ENABLE_LOG
		g_audio_push_us[1] += (uint32_t)(rbx_time_us() - tr1);
#endif
		s_overflows += (uint32_t)(n - nw);
		__atomic_store_n(&s_head, head + (uint32_t)nw, __ATOMIC_RELEASE);
		return;
	}
	for (int i = 0; i < n; i++) {
		const int32_t l = dc_block(0, s_drc_out[i * 2]), r = dc_block(1, s_drc_out[i * 2 + 1]);
		gain_track(l, r);
		ring_put(&head, tail, out_gain(l), out_gain(r));
	}
	__atomic_store_n(&s_head, head, __ATOMIC_RELEASE);
}

// (ADR-305) the output thread makes the ring: the emulation thread's push only stores the frame's samples and its
// step (the DRC as before, the fill counting the samples not made yet) in the staging queue; the output thread takes
// them in order before each grain (push_mix, the same calls in the same order: the same samples). On the emulation
// thread the resample took ~0.4-0.6 ms a frame (its NEON loop's chains wait on each other, ~250 cycles a pair).
// The data folder file "audsync": in the push as before
static void stage_drain(void)
{
	static int16_t tmp[RBX_RESAMPLE_MAX_IN * 2] __attribute__((aligned(16)));
	uint32_t r = s_cr;
	const uint32_t w = __atomic_load_n(&s_cw, __ATOMIC_ACQUIRE);
	while (r != w) {
		const struct stage_chunk *ch = &s_chunk[r & (STAGE_CHUNKS - 1)];
		const uint32_t n = ch->n, at = ch->at & STAGE_MASK;
		const uint32_t n0 = STAGE_PAIRS - at < n ? STAGE_PAIRS - at : n;   // (then round to the start)
		memcpy(tmp, s_stage + at * 2, n0 * 4);
		memcpy(tmp + n0 * 2, s_stage, (n - n0) * 4);
		push_mix(tmp, (int)n, ch->step);
		__atomic_store_n(&s_sr, ch->at + n, __ATOMIC_RELEASE);
		r++;
		__atomic_store_n(&s_cr, r, __ATOMIC_RELEASE);
	}
}

void rbx_audio_push(const int16_t *samples, int frames)
{
	const int staged = s_stage_on && s_block && s_thread >= 0;
	uint32_t tail = __atomic_load_n(&s_tail, __ATOMIC_ACQUIRE);
	int32_t fill = (int32_t)(__atomic_load_n(&s_head, __ATOMIC_ACQUIRE) - tail);
	if (staged)   // (the samples waiting to be made: about as many pairs out)
		fill += (int32_t)(s_sw - __atomic_load_n(&s_sr, __ATOMIC_ACQUIRE));

	// Track jitter slowly (1/16 low-pass). Integrate the clock mismatch so a steady
	// rate difference does not permanently consume the buffer's safety margin.
	s_drc_err += (((fill - s_drc_target) * 256) - s_drc_err) >> 4;
	const int32_t proportional = (int32_t)((int64_t)(s_drc_err >> 8) * DRC_MAX_PPM / DRC_TARGET);
	int32_t bias = s_drc_bias + (s_drc_err >> 8);  // 1/256 ppm per pair per push
	if (bias > DRC_MAX_PPM * 256) bias = DRC_MAX_PPM * 256;
	if (bias < -DRC_MAX_PPM * 256) bias = -DRC_MAX_PPM * 256;
	const int32_t proposed = proportional + (bias >> 8);
	// Stop winding up at the rate limit; allow error in the other direction to unwind it.
	if ((proposed >= -DRC_MAX_PPM && proposed <= DRC_MAX_PPM) ||
	    (proposed > DRC_MAX_PPM && s_drc_err < 0) ||
	    (proposed < -DRC_MAX_PPM && s_drc_err > 0))
		s_drc_bias = bias;
	int32_t ppm = proportional + (s_drc_bias >> 8);
	if (ppm > DRC_MAX_PPM) ppm = DRC_MAX_PPM;
	if (ppm < -DRC_MAX_PPM) ppm = -DRC_MAX_PPM;
	s_drc_ppm = ppm;
	// input advance per output sample. With a high fill (ppm>0) advance faster, producing less output
	uint32_t step = (uint32_t)(65536 + (int64_t)65536 * ppm / 1000000);

	if (!staged) {
		push_mix(samples, frames, step);
		return;
	}
	if (frames > RBX_RESAMPLE_MAX_IN)
		frames = RBX_RESAMPLE_MAX_IN;
	if (frames <= 0)
		return;
	const uint32_t sw = s_sw, cw = s_cw;
	if (sw - __atomic_load_n(&s_sr, __ATOMIC_ACQUIRE) + (uint32_t)frames > STAGE_PAIRS ||
	    cw - __atomic_load_n(&s_cr, __ATOMIC_ACQUIRE) >= STAGE_CHUNKS) {
		s_overflows += (uint32_t)frames;   // (the output thread far behind: the frame dropped)
		return;
	}
	const uint32_t at = sw & STAGE_MASK, n0 = STAGE_PAIRS - at < (uint32_t)frames ? STAGE_PAIRS - at : (uint32_t)frames;
	memcpy(s_stage + at * 2, samples, n0 * 4);
	memcpy(s_stage, samples + n0 * 2, ((uint32_t)frames - n0) * 4);
	struct stage_chunk *ch = &s_chunk[cw & (STAGE_CHUNKS - 1)];
	ch->at = sw;
	ch->n = (uint32_t)frames;
	ch->step = step;
	s_sw = sw + (uint32_t)frames;
	__atomic_store_n(&s_cw, cw + 1, __ATOMIC_RELEASE);
}

void rbx_audio_get_stats(rbx_audio_stats *out)
{
	out->underruns = s_underruns;
	out->overflows = s_overflows;
	out->fill = (int)(s_head - s_tail);
	out->drc_ppm = s_drc_ppm;
}
