/*  A POKEY on a board whose CPU runs at the POKEY's clock (src/devices/sound/pokey.cpp, BSD-3-Clause,
    copyright-holders: Brad Oliver, Eric Smith, Juergen Buchmueller): the chip runs to the CPU's time at each access
    and at the frame's end; its samples are queued and handed on per frame.
    (MAME 0.289 runs the POKEY as its own scheduled device, so a read sees the chip as of the last scheduler event
    (the previous POKEY access, a timer, a vector generator slice): RANDOM and the pot counter can differ from MAME's
    by that lag, which this does not model.)
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_POKEYQ_H
#define RBX_POKEYQ_H

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../../rbx.h"
#include "../../sound/pokey.h"

typedef struct {
	pokey_t chip;
	int64_t done;     // (saved) the CPU cycle the chip has run to
	int64_t out;      // (saved) the CPU cycle the samples handed on reach
	int16_t *tmp;
	int16_t *q;
	int n, cap;
} pokeyq_t;

static inline int pokeyq_init(pokeyq_t *k, uint32_t clock)
{
	pokey_init(&k->chip, clock);
	k->cap = (int)(pokey_rate(&k->chip) / 8) + 512;
	k->tmp = calloc((size_t)k->cap, sizeof(int16_t));
	k->q = calloc((size_t)k->cap, sizeof(int16_t));
	k->n = 0;
	k->done = k->out = 0;
	return k->tmp && k->q ? 0 : -1;
}
static inline void pokeyq_exit(pokeyq_t *k)
{
	free(k->tmp);
	free(k->q);
	k->tmp = k->q = NULL;
}
static inline void pokeyq_reset(pokeyq_t *k)
{
	pokey_reset(&k->chip);
	k->done = k->out = 0;
	k->n = 0;
}
static inline void pokeyq_run(pokeyq_t *k, int64_t t)
{
	if (t <= k->done)
		return;
	const int got = pokey_advance(&k->chip, (uint32_t)(t - k->done), k->tmp, k->cap - k->n);
	memcpy(k->q + k->n, k->tmp, (size_t)got * sizeof(int16_t));
	k->n += got;
	k->done = t;
}
static inline uint8_t pokeyq_read(pokeyq_t *k, int64_t now, int offset)
{
	pokeyq_run(k, now);
	return pokey_read(&k->chip, (uint8_t)offset);
}
static inline void pokeyq_write(pokeyq_t *k, int64_t now, int offset, uint8_t v)
{
	pokeyq_run(k, now);
	pokey_write(&k->chip, (uint8_t)offset, v);
}
// the frame's end at CPU cycle end: the chip run to it, its samples since the last frame into dst (their count)
static inline int pokeyq_frame(pokeyq_t *k, int64_t end, int16_t *dst, int max)
{
	pokeyq_run(k, end);
	const int64_t target = end;
	if (target <= k->out)
		return 0;
	int cnt = (int)(target / 28 - k->out / 28);   // (POKEY_DIVIDER clocks a sample)
	k->out = target;
	if (cnt > max)
		cnt = max;
	const int have = cnt < k->n ? cnt : k->n;
	memcpy(dst, k->q, (size_t)have * sizeof(int16_t));
	for (int i = have; i < cnt; i++)
		dst[i] = have ? dst[have - 1] : 0;
	memmove(k->q, k->q + have, (size_t)(k->n - have) * sizeof(int16_t));
	k->n -= have;
	return cnt;
}
static inline int pokeyq_state(pokeyq_t *k, void *ctx, int load, const char *tag)
{
	char t[32];
	int rc = pokey_state(&k->chip, ctx, load, tag);
	snprintf(t, sizeof(t), "%s_q", tag);
	int64_t tm[2] = { k->done, k->out };
	rc |= rbx_state_io(ctx, t, tm, sizeof(tm));
	snprintf(t, sizeof(t), "%s_qd", tag);
	uint32_t sz = (uint32_t)k->n * sizeof(int16_t);
	void *p = rbx_state_var(ctx, t, &sz, load);
	if (p) {
		if (load) {
			if (sz <= (uint32_t)k->cap * sizeof(int16_t)) {
				memcpy(k->q, p, sz);
				k->n = (int)(sz / sizeof(int16_t));
			} else
				rc = -1;
		} else
			memcpy(p, k->q, sz);
	} else if (load)
		rc = -1;
	if (!rc && load) {
		k->done = tm[0];
		k->out = tm[1];
	}
	return rc;
}

#endif
