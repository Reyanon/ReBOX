/*  Gaelco CG-1V / GAE1 sound. Ported from MAME src/devices/sound/gaelco.cpp (BSD-3-Clause, copyright-holders:
    Manuel Abadia).
    Registers per channel (8 words): 1 / 5 volumes, type, bank; 2 / 6 sample end position; 3 / 7 bytes left. The
    samples play from (end + length) down to end; a channel with both chunks set loops between them.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "gaelcosnd.h"

#include <string.h>

static int16_t s_vol[16][256];
static int s_vol_ready;

void gaelcosnd_init(gaelcosnd_t *s, const uint8_t *rom, uint32_t size, const uint32_t banks[4])
{
	memset(s, 0, sizeof(*s));
	s->rom = rom;
	s->rom_size = size;
	memcpy(s->banks, banks, sizeof(s->banks));
	if (!s_vol_ready) {   // (a constant table: the same every time)
		for (int vol = 0; vol < 16; vol++)
			for (int j = -128; j <= 127; j++)
				s_vol[vol][(j ^ 0x80) & 0xff] = (int16_t)((vol * j * 256) / 15);
		s_vol_ready = 1;
	}
}

void gaelcosnd_reset(gaelcosnd_t *s)
{
	memset(s->regs, 0, sizeof(s->regs));
	memset(s->active, 0, sizeof(s->active));
	memset(s->loop, 0, sizeof(s->loop));
	memset(s->chunk, 0, sizeof(s->chunk));
}

static inline int rd(const gaelcosnd_t *s, uint32_t a) { return a < s->rom_size ? s->rom[a] : 0; }

void gaelcosnd_sample(gaelcosnd_t *s, int32_t *outl, int32_t *outr)
{
	int out_l = 0, out_r = 0;
	for (int ch = 0; ch < GAELCOSND_CH; ch++) {
		if (!s->active[ch])
			continue;
		const int chunk = s->loop[ch] ? s->chunk[ch] : 0;
		uint16_t *r = &s->regs[ch * 8 + chunk * 4];
		const int type = (r[1] >> 4) & 0x0f;
		const uint32_t bank = s->banks[r[1] & 0x03];
		const int vol_l = (r[1] >> 12) & 0x0f, vol_r = (r[1] >> 8) & 0x0f;
		const uint32_t end_pos = ((uint32_t)r[2] << 8) - 1;
		if (type == 0x08) {   // PCM 8 bits mono
			const int d = rd(s, bank + end_pos + r[3]);
			out_l += s_vol[vol_l][d];
			out_r += s_vol[vol_r][d];
			r[3]--;
		} else if (type == 0x0c) {   // PCM 8 bits stereo
			out_l += s_vol[vol_l][rd(s, bank + end_pos + r[3])];
			r[3]--;
			if (r[3] > 0) {
				out_r += s_vol[vol_r][rd(s, bank + end_pos + r[3])];
				r[3]--;
			}
		} else
			r[3]--;
		if (r[3] == 0) {
			if (!s->loop[ch])
				s->active[ch] = 0;
			else {
				s->chunk[ch] = (uint8_t)((s->chunk[ch] + 1) & 1);
				if (s->regs[ch * 8 + s->chunk[ch] * 4 + 3] == 0)
					s->active[ch] = 0;
			}
		}
	}
	*outl = out_l > 32767 ? 32767 : out_l < -32768 ? -32768 : out_l;
	*outr = out_r > 32767 ? 32767 : out_r < -32768 ? -32768 : out_r;
}

uint16_t gaelcosnd_r(gaelcosnd_t *s, int offset) { return s->regs[offset]; }

void gaelcosnd_w(gaelcosnd_t *s, int offset, uint16_t data, uint16_t mask)
{
	const int ch = offset >> 3;
	s->regs[offset] = (uint16_t)((s->regs[offset] & ~mask) | (data & mask));
	switch (offset & 7) {
	case 3:
		if (s->regs[offset - 1] != 0 && data != 0) {
			s->loop[ch] = 1;
			if (!s->active[ch])
				s->chunk[ch] = 0;
			s->active[ch] = 1;
		} else
			s->active[ch] = 0;
		break;
	case 7:
		if (s->regs[offset - 1] != 0 && data != 0) {
			s->loop[ch] = 1;
			if (!s->active[ch])
				s->chunk[ch] = 1;
			s->active[ch] = 1;
		} else
			s->loop[ch] = 0;
		break;
	}
}
