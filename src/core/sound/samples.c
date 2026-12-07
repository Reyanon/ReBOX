/*  MAME sample sets (samples.h). Moved here from taito/boards/si8080_a.c to be shared.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "samples.h"
#include "../rbx.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int16_t *rbx_wav_decode(const uint8_t *b, uint32_t n, uint32_t out_rate, uint32_t *len)
{
	if (n < 12 || memcmp(b, "RIFF", 4) || memcmp(b + 8, "WAVE", 4))
		return NULL;
	int fmt = 0, chans = 0, bits = 0;
	uint32_t rate = 0;
	const uint8_t *data = NULL;
	uint32_t dlen = 0;
	for (uint32_t p = 12; p + 8 <= n;) {
		uint32_t cl = (uint32_t)(b[p + 4] | b[p + 5] << 8 | b[p + 6] << 16 | (uint32_t)b[p + 7] << 24);
		const uint8_t *c = b + p + 8;
		if (!memcmp(b + p, "fmt ", 4) && cl >= 16 && p + 8 + 16 <= n) {
			fmt = c[0] | c[1] << 8;
			chans = c[2] | c[3] << 8;
			rate = (uint32_t)(c[4] | c[5] << 8 | c[6] << 16 | (uint32_t)c[7] << 24);
			bits = c[14] | c[15] << 8;
		} else if (!memcmp(b + p, "data", 4)) {
			data = c;
			dlen = cl <= n - (p + 8) ? cl : n - (p + 8);
		}
		p += 8 + cl + (cl & 1);
	}
	if (fmt != 1 || !data || !rate || chans < 1 || (bits != 8 && bits != 16))
		return NULL;
	uint32_t frame = (uint32_t)(chans * bits / 8), in = dlen / frame;
	uint32_t out = (uint32_t)((uint64_t)in * out_rate / rate);
	int16_t *d = (int16_t *)malloc((out ? out : 1) * 2);
	if (!d)
		return NULL;
	for (uint32_t i = 0; i < out; i++) {
		// linear interpolation to the output rate, first channel
		double sp = (double)i * rate / out_rate;
		uint32_t k = (uint32_t)sp;
		double fr = sp - k;
		int v[2];
		for (int j = 0; j < 2; j++) {
			uint32_t kk = k + (uint32_t)j < in ? k + (uint32_t)j : in - 1;
			const uint8_t *s = data + kk * frame;
			v[j] = bits == 8 ? ((int)s[0] - 128) << 8 : (int16_t)(s[0] | s[1] << 8);
		}
		d[i] = (int16_t)(v[0] + (v[1] - v[0]) * fr);
	}
	*len = out;
	return d;
}

rbx_zip *rbx_samples_open(const char *name)
{
	char path[600];
	for (int i = 0; rbx_rom_dir(i); i++) {
		const char *dir = rbx_rom_dir(i);
		// "samples" next to the ROM folder (dir ends with a separator), then inside it
		size_t l = strlen(dir);
		while (l > 0 && (dir[l - 1] == '/' || dir[l - 1] == '\\'))
			l--;
		size_t cut = l;
		while (cut > 0 && dir[cut - 1] != '/' && dir[cut - 1] != '\\')
			cut--;
		snprintf(path, sizeof(path), "%.*ssamples/%s.zip", (int)cut, dir, name);
		rbx_zip *z = rbx_zip_open(path);
		if (z)
			return z;
		snprintf(path, sizeof(path), "%.*s/samples/%s.zip", (int)l, dir, name);
		z = rbx_zip_open(path);
		if (z)
			return z;
	}
	return NULL;
}

int16_t *rbx_sample_load(rbx_zip *z, const char *name, uint32_t out_rate, uint32_t *len)
{
	if (!z)
		return NULL;
	char fn[64];
	snprintf(fn, sizeof(fn), "%s.wav", name);
	int e = rbx_zip_find(z, fn, 0, 0);
	if (e < 0)
		return NULL;
	uint32_t n = rbx_zip_entry_size(z, e);
	uint8_t *buf = (uint8_t *)malloc(n ? n : 1);
	int16_t *d = NULL;
	if (buf && !rbx_zip_read(z, e, buf))
		d = rbx_wav_decode(buf, n, out_rate, len);
	free(buf);
	return d;
}

uint32_t rbx_sample_rate(rbx_zip *z, const char *name)
{
	if (!z)
		return 0;
	char fn[64];
	snprintf(fn, sizeof(fn), "%s.wav", name);
	int e = rbx_zip_find(z, fn, 0, 0);
	if (e < 0)
		return 0;
	uint32_t n = rbx_zip_entry_size(z, e), rate = 0;
	uint8_t *b = (uint8_t *)malloc(n ? n : 1);
	if (b && !rbx_zip_read(z, e, b) && n >= 12 && !memcmp(b, "RIFF", 4) && !memcmp(b + 8, "WAVE", 4))
		for (uint32_t p = 12; p + 8 + 16 <= n;) {
			const uint32_t cl = (uint32_t)(b[p + 4] | b[p + 5] << 8 | b[p + 6] << 16 | (uint32_t)b[p + 7] << 24);
			if (!memcmp(b + p, "fmt ", 4) && cl >= 16) {
				const uint8_t *c = b + p + 8;
				rate = (uint32_t)(c[4] | c[5] << 8 | c[6] << 16 | (uint32_t)c[7] << 24);
				break;
			}
			p += 8 + cl + (cl & 1);
		}
	free(b);
	return rate;
}
