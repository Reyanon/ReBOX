/*  The ZN boards' devices on the PS1's SIO0 port: the CAT702 security chips and the ZN MCU (the DIP switches, the
    analog and trackball inputs).
    From MAME 0.289 src/devices/machine/cat702.cpp (BSD-3-Clause, copyright-holders: smf; the transform as MAME's,
    checked against MAME 0.289's SIO0 traffic: out/py/cat702.py, ADR-465) and src/mame/sony/znmcu.cpp (BSD-3-Clause,
    copyright-holders: smf).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SONY_ZNSEC_H
#define RBX_SONY_ZNSEC_H

#include <stdint.h>

// ---- CAT702: an 8-bit state, a transform from the chip's 8 bytes ----
typedef struct {
	uint8_t transform[8];
	int select, clock, datain, bit, dataout;
	uint8_t state;
} cat702_t;

void cat702_init(cat702_t *c, const uint8_t *transform);   // (transform NULL: no chip, the output stays high)
void cat702_select(cat702_t *c, int state);
void cat702_clock(cat702_t *c, int state);
static inline void cat702_datain(cat702_t *c, int state) { c->datain = state; }

// ---- ZN MCU (NEC uPD78081): answers the select with a byte of the DIP switches and 6 or 8 more ----
typedef struct {
	int sck, select, bit, byte, databytes, analog_read, trackball_read;
	int dsr, txd;
	uint8_t send[9];
	uint16_t trackball[4];
	// the timer (MAME mcu_timer): fires at the board's time, with its param
	int timer_on, timer_param;
	uint32_t timer_at;      // (the board's time: the main CPU's cycle counter)
} znmcu_t;

typedef struct {
	uint8_t (*dsw)(void);
	uint8_t (*analog)(int i);       // (0..7)
	uint16_t (*trackball)(int i);   // (0..3)
	void (*dsr)(int state);         // the SIO0's DSR line
	void (*timer)(void);            // the timer was set or stopped (the board schedules its event)
	uint32_t (*now)(void);
	uint32_t usec;                  // main CPU cycles in a microsecond
} znmcu_if;

void znmcu_init(znmcu_t *m, const znmcu_if *io);
void znmcu_select(znmcu_t *m, int state);
void znmcu_sck(znmcu_t *m, int state);
static inline void znmcu_analog_read(znmcu_t *m, int state) { m->analog_read = state; }
static inline void znmcu_trackball_read(znmcu_t *m, int state) { m->trackball_read = state; }
void znmcu_tick(znmcu_t *m);   // the timer's time came

#endif
