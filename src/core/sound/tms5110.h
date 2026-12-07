/*  TI TMS5110A LPC speech synthesizer and the PROM-driven VSM interface of Bagman (tmsprom), ported to C from
    MAME 0.289 src/devices/sound/tms5110.cpp, tms5110.h (BSD-3-Clause, copyright-holders: Frank Palazzolo, Jarek
    Burczynski, Aaron Giles, Jonathan Gevaryahu, Couriersud) and the coefficient table from tms5110r.hxx
    (BSD-3-Clause, copyright-holders: Frank Palazzolo, Couriersud, Jonathan Gevaryahu).
    This file is part of ReBOX. GPL-2.0-or-later.

    One output sample is 80 chip clocks (MAME's stream at clock / 80); tms5110_process makes n samples as MAME's
    put_int(.., 32768) in 16-bit units. The caller keeps the order of pin writes and samples (MAME brings the
    stream up to date before every ctl_w / pdc_w).
    Left out: the other variants' tables (TMC0281D, CD2801 ...), the M58817 status. The TMS5100 (T0280B / T0281A table) for Century CVS.
*/
#ifndef RBX_TMS5110_H
#define RBX_TMS5110_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct tms5110_t {
	// state (saved as a block, up to state_end)
	uint8_t PDC, CTL_pins, SPEN, TALK, TALKD, state;
	uint32_t address;
	uint8_t next_is_address, schedule_dummy_read, addr_bit, CTL_buffer;
	uint8_t OLDE, OLDP, new_frame_energy_idx, new_frame_pitch_idx, new_frame_k_idx[10];
	int16_t current_energy, current_pitch, current_k[10];
	uint16_t previous_energy;
	uint8_t subcycle, subc_reload, PC, IP, inhibit, uv_zpar, zpar, pitch_zero;
	uint16_t pitch_count;
	int32_t u[11], x[10];
	uint16_t RNG;
	int16_t excitation_data;
	uint8_t digital_select;
	int state_end;
	// connections: M0 (the VSM's address clock) and the data bit read
	void *user;
	void (*m0)(void *user, int state);
	int (*data)(void *user);
	const void *coeff;   // (the variant's tables: TMS5110A unless tms5110_set_tms5100)
} tms5110_t;

#define TMS5110_STATE_SIZE ((uint32_t)offsetof(tms5110_t, state_end))

void tms5110_init(tms5110_t *t);   // (device_start + device_reset; set the callbacks after)
void tms5110_reset(tms5110_t *t);
// the TMS5100 (TMC0281) instead: MAME's T0280B_0281A_coeff tables (after tms5110_init)
void tms5110_set_tms5100(tms5110_t *t);
uint8_t tms5110_ctl_r(const tms5110_t *t);   // (MAME ctl_r; bring the samples up to date first)
void tms5110_ctl_w(tms5110_t *t, uint8_t data);
void tms5110_pdc_w(tms5110_t *t, int state);
void tms5110_process(tms5110_t *t, int16_t *out, int n);

// tmsprom: a PROM stepping the CTL / PDC lines at its clock, two speech ROMs read a bit at a time
typedef struct tmsprom_t {
	uint32_t address, base_address;
	uint8_t bit, enable, m0, pad;
	int prom_cnt;
	int state_end;
	const uint8_t *rom, *prom;
	uint32_t rom_size;
	uint8_t pdc_bit, ctl1_bit, ctl2_bit, ctl4_bit, ctl8_bit, reset_bit, stop_bit;
	tms5110_t *tms;
} tmsprom_t;

#define TMSPROM_STATE_SIZE ((uint32_t)offsetof(tmsprom_t, state_end))

void tmsprom_init(tmsprom_t *p, tms5110_t *tms, const uint8_t *prom, const uint8_t *rom, uint32_t rom_size);
void tmsprom_romclk(tmsprom_t *p);   // one tick of the ROM clock (MAME update_romclk)
void tmsprom_m0_w(tmsprom_t *p, int state);
int tmsprom_data_r(tmsprom_t *p);
void tmsprom_rom_csq_w(tmsprom_t *p, int offset, int data);
void tmsprom_bit_w(tmsprom_t *p, uint8_t data);
void tmsprom_enable_w(tmsprom_t *p, int state);

#ifdef __cplusplus
}
#endif

#endif
