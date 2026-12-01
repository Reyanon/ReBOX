// The game list's music (bgm.h): a PCM WAV (16-bit, mono or stereo, 8 to 48 kHz) read whole into memory and played
// in a loop on a thread of its own through a main audio port (the BGM port is the preview videos'), at its 48 kHz (the
// file's rate followed by linear steps). Faded in and out over 0.3 s. GPL-2.0-or-later.
#include "frontend/bgm.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <psp2/audioout.h>
#include <psp2/kernel/threadmgr.h>

#include "platform/log.h"
#include "rbx_games.h"

#define GRAIN 512
#define MAX_BYTES (32 * 1024 * 1024)   // (~3 min of 44.1 kHz stereo; 8 MB cut Midnight's 1:15 music at 47 s, user 12-02)

static SceUID s_thread = -1;
static volatile int s_run, s_hold, s_vol;   // (the thread's: going on, held silent, volume 0..32768)
static int16_t *s_pcm;                      // (the thread's while it runs)
static uint32_t s_frames;
static int s_ch, s_rate;
static char s_path[160];

static uint32_t rd32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

// the file's samples (malloc'd), its channels and rate; NULL when it is not a WAV we play, or the music was stopped while
// it was read (on the music's thread: a 6 MB file took 1.6 s, and much longer while the card was busy, user 12-01)
static int16_t *load_wav(const char *path, uint32_t *frames, int *ch, int *rate, volatile int *go)
{
	FILE *f = fopen(path, "rb");
	if (!f)
		return NULL;
	setvbuf(f, NULL, _IONBF, 0);   // (the 256 KB pieces in one read each, not newlib's 1 KB)
	uint8_t h[12];
	int16_t *pcm = NULL;
	int fmt_ok = 0;
	if (fread(h, 1, 12, f) != 12 || memcmp(h, "RIFF", 4) || memcmp(h + 8, "WAVE", 4))
		goto out;
	for (;;) {
		uint8_t c[8];
		if (fread(c, 1, 8, f) != 8)
			break;
		const uint32_t len = rd32(c + 4);
		if (!memcmp(c, "fmt ", 4) && len >= 16 && len < 64) {
			uint8_t fm[64];
			if (fread(fm, 1, len, f) != len)
				break;
			*ch = rd16(fm + 2);
			*rate = (int)rd32(fm + 4);
			fmt_ok = rd16(fm) == 1 && rd16(fm + 14) == 16 && (*ch == 1 || *ch == 2) && *rate >= 8000 && *rate <= 48000;
			if (len & 1)
				fseek(f, 1, SEEK_CUR);
		} else if (!memcmp(c, "data", 4) && fmt_ok) {
			const uint32_t n = len > MAX_BYTES ? MAX_BYTES : len;
			if (len > MAX_BYTES)
				RBX_LOG("bgm: %s: %u bytes of samples, the first %u played", path, (unsigned)len, (unsigned)MAX_BYTES);
			pcm = (int16_t *)malloc(n ? n : 2);
			uint32_t got = 0;
			while (pcm && got < n && *go) {   // (in pieces: a stop does not wait for the whole file)
				const uint32_t k = n - got < 256 * 1024 ? n - got : 256 * 1024;
				if (fread((uint8_t *)pcm + got, 1, k, f) != k)
					break;
				got += k;
			}
			if (pcm && got == n)
				*frames = n / (2u * (uint32_t)*ch);
			else {
				free(pcm);
				pcm = NULL;
			}
			break;
		} else if (fseek(f, (long)(len + (len & 1)), SEEK_CUR))
			break;
	}
out:
	fclose(f);
	if (!pcm && *go)
		RBX_LOG("bgm: %s: not a 16-bit PCM WAV (mono / stereo, 8-48 kHz)", path);
	return pcm;
}

static int bgm_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	rbx_games_check_pause(1);   // (the ROM folders' check behind the list waits: the card is ours a moment)
	s_pcm = load_wav(s_path, &s_frames, &s_ch, &s_rate, &s_run);
	rbx_games_check_pause(0);
	if (!s_pcm || !s_frames) {
		s_run = 0;
		return 0;
	}
	RBX_LOG("bgm: %s, %u frames, %d ch, %d Hz", s_path, (unsigned)s_frames, s_ch, s_rate);
	// (the main port plays 48 kHz only: 0x80260008 for the file's 22050)
	const int port = sceAudioOutOpenPort(SCE_AUDIO_OUT_PORT_TYPE_MAIN, GRAIN, 48000, SCE_AUDIO_OUT_MODE_STEREO);
	if (port < 0) {
		RBX_LOG("bgm: audio port %08x", (unsigned)port);
		s_run = 0;
		return 0;
	}
	// (three buffers in turn: sceAudioOutOutput returns before the hardware has read all of one, and writing it again at
	// once broke its end, a crackle; audio.c's port does the same)
	static int16_t bufs[3][GRAIN * 2] __attribute__((aligned(64)));
	int cur = 0;
	uint32_t pos = 0, frac = 0;   // (the file's frame, and the step's part past it in 1/65536)
	const uint32_t inc = (uint32_t)(((uint64_t)s_rate << 16) / 48000);
	int gain = 0;   // (the fade: 0..4096 towards the target)
	const int step = 4096 * GRAIN / (48000 * 3 / 10);
	while (s_run || gain > 0) {
		int16_t *const buf = bufs[cur];
		cur = (cur + 1) % 3;
		const int target = s_run && !s_hold ? 4096 : 0;
		for (int i = 0; i < GRAIN; i++) {
			const uint32_t nx = pos + 1 < s_frames ? pos + 1 : 0;
			for (int c = 0; c < 2; c++) {
				const int cc = s_ch == 2 ? c : 0;
				const int a = s_pcm[pos * s_ch + cc], b = s_pcm[nx * s_ch + cc];
				const int v = a + (int)(((int64_t)(b - a) * frac) >> 16);
				buf[i * 2 + c] = (int16_t)(v * gain >> 12);
			}
			frac += inc;
			pos += frac >> 16;
			frac &= 0xFFFF;
			while (pos >= s_frames)
				pos -= s_frames;
		}
		gain = gain < target ? (gain + step > target ? target : gain + step) : (gain - step < target ? target : gain - step);
		int vol[2] = { s_vol, s_vol };
		sceAudioOutSetVolume(port, SCE_AUDIO_VOLUME_FLAG_L_CH | SCE_AUDIO_VOLUME_FLAG_R_CH, vol);
		sceAudioOutOutput(port, buf);
	}
	sceAudioOutOutput(port, NULL);   // (what was queued played out)
	sceAudioOutReleasePort(port);
	return 0;
}

void rbx_bgm_stop(void)
{
	if (s_thread >= 0) {
		s_run = 0;
		sceKernelWaitThreadEnd(s_thread, NULL, NULL);
		sceKernelDeleteThread(s_thread);
		s_thread = -1;
	}
	free(s_pcm);
	s_pcm = NULL;
	s_path[0] = 0;
}

void rbx_bgm_set(const char *path, int volume, int hold)
{
	if (!path || !path[0]) {
		if (s_path[0] || s_thread >= 0)
			rbx_bgm_stop();
		return;
	}
	s_hold = hold;
	s_vol = SCE_AUDIO_VOLUME_0DB * (volume < 0 ? 0 : volume > 100 ? 100 : volume) / 100;
	if (!strcmp(path, s_path))
		return;
	rbx_bgm_stop();
	snprintf(s_path, sizeof(s_path), "%s", path);   // (kept when it cannot play: not read again each frame)
	s_frames = 0;
	s_run = 1;   // (the file is read by the thread: the list goes on meanwhile)
	s_thread = sceKernelCreateThread("rbx_bgm", bgm_thread, 0x40, 0x4000, 0, 0, NULL);
	if (s_thread < 0 || sceKernelStartThread(s_thread, 0, NULL) < 0) {
		RBX_LOG("bgm: thread %08x", (unsigned)s_thread);
		s_run = 0;
		if (s_thread >= 0)
			sceKernelDeleteThread(s_thread);
		s_thread = -1;
		return;
	}
}

// ---- the list's sounds (UI theme "sounds"): a short WAV played once on a port of its own (rbx_sfx_*) ----
static SceUID s_sfx_thread = -1, s_sfx_sema = -1;
static int16_t *s_sfx_pcm;
static uint32_t s_sfx_frames;
static int s_sfx_ch, s_sfx_rate;
static volatile int s_sfx_vol, s_sfx_go;
static char s_sfx_path[200];
static int sfx_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	const int port = sceAudioOutOpenPort(SCE_AUDIO_OUT_PORT_TYPE_MAIN, GRAIN, 48000, SCE_AUDIO_OUT_MODE_STEREO);
	if (port < 0) {
		RBX_LOG("sfx: audio port %08x", (unsigned)port);
		return 0;
	}
	static int16_t bufs[3][GRAIN * 2] __attribute__((aligned(64)));   // (three in turn, as the music's)
	int cur = 0;
	for (;;) {
		sceKernelWaitSema(s_sfx_sema, 1, NULL);
		if (s_sfx_go < 0)
			break;
		s_sfx_go = 0;
		const int16_t *pcm = s_sfx_pcm;
		const uint32_t frames = s_sfx_frames, inc = (uint32_t)(((uint64_t)s_sfx_rate << 16) / 48000);
		uint32_t pos = 0, frac = 0;
		int vol[2] = { s_sfx_vol, s_sfx_vol };
		sceAudioOutSetVolume(port, SCE_AUDIO_VOLUME_FLAG_L_CH | SCE_AUDIO_VOLUME_FLAG_R_CH, vol);
		while (pcm && pos < frames && !s_sfx_go) {   // (a new press starts it again)
			int16_t *const buf = bufs[cur];
			cur = (cur + 1) % 3;
			for (int i = 0; i < GRAIN; i++) {
				for (int c = 0; c < 2; c++) {
					const int cc = s_sfx_ch == 2 ? c : 0;
					buf[i * 2 + c] = pos < frames ? pcm[pos * s_sfx_ch + cc] : 0;
				}
				frac += inc;
				pos += frac >> 16;
				frac &= 0xFFFF;
			}
			sceAudioOutOutput(port, buf);
		}
	}
	sceAudioOutReleasePort(port);
	return 0;
}
void rbx_sfx_set(const char *path, int volume)
{
	s_sfx_vol = SCE_AUDIO_VOLUME_0DB * (volume < 0 ? 0 : volume > 100 ? 100 : volume) / 100;
	if (!strcmp(path ? path : "", s_sfx_path))
		return;
	snprintf(s_sfx_path, sizeof(s_sfx_path), "%s", path ? path : "");
	int16_t *old = s_sfx_pcm;
	s_sfx_pcm = NULL;
	s_sfx_frames = 0;
	if (old) {
		sceKernelDelayThread(30000);   // (the thread done with the last one: a press plays 45 ms)
		free(old);
	}
	if (!path || !path[0])
		return;
	uint32_t frames = 0;
	int ch = 1, rate = 22050;
	static volatile int always = 1;
	int16_t *pcm = load_wav(path, &frames, &ch, &rate, &always);
	if (!pcm)
		return;
	s_sfx_ch = ch;
	s_sfx_rate = rate;
	s_sfx_frames = frames > 48000 ? 48000 : frames;   // (a second at most)
	s_sfx_pcm = pcm;
	if (s_sfx_thread < 0) {
		s_sfx_sema = sceKernelCreateSema("rbx_sfx", 0, 0, 4, NULL);
		s_sfx_thread = sceKernelCreateThread("rbx_sfx", sfx_thread, 0x40, 0x4000, 0, 0, NULL);
		if (s_sfx_thread >= 0)
			sceKernelStartThread(s_sfx_thread, 0, NULL);
	}
}
void rbx_sfx_play(void)
{
	if (s_sfx_thread < 0 || !s_sfx_pcm || !s_sfx_vol)
		return;
	s_sfx_go = 1;
	sceKernelSignalSema(s_sfx_sema, 1);
}
