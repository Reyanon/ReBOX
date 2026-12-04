/*  TI TMS36XX "Organ" sound chip (MM6221AA, TMS3615, TMS3617), ported to C from MAME 0.289
    src/devices/sound/tms36xx.cpp, tms36xx.h (BSD-3-Clause, copyright-holders: Juergen Buchmueller).
    MAME's stream runs at clock x 64; tms36xx_render makes samples at that rate (tms36xx_rate), as MAME's
    put_int(sum, 32768 * voices) in 16-bit units (sum / voices).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_TMS36XX_H
#define RBX_TMS36XX_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	// state (saved as a block, up to state_end)
	int octave, tune_counter, note_counter, voices, shift;
	int vol[12], vol_counter[12], counter[12], frequency[12];
	int output, enable, tune_num, tune_ofs, tune_max;
	int state_end;
	// configuration
	int samplerate, basefreq, speed;
	int decay[12];
} tms36xx_t;

#define TMS36XX_STATE_SIZE ((uint32_t)offsetof(tms36xx_t, state_end))

// decays: the six harmonics' decay times in seconds (0 = off); speed: set_tune_speed (0 = not set, as MAME)
void tms36xx_init(tms36xx_t *t, uint32_t clock, const double decays[6], double speed);
uint32_t tms36xx_rate(const tms36xx_t *t);
void tms36xx_mm6221aa_tune_w(tms36xx_t *t, int tune);
void tms36xx_note_w(tms36xx_t *t, int octave, int note);
void tms3617_enable_w(tms36xx_t *t, int enable);
void tms36xx_render(tms36xx_t *t, int16_t *out, int n);

#ifdef __cplusplus
}
#endif

#endif
