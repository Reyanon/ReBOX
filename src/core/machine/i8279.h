/*  Intel 8279 keyboard / display controller. Ported from MAME src/devices/machine/i8279.cpp (BSD-3-Clause,
    copyright-holders: Robbbert): the display RAM and its scan outputs, the keyboard / sensor / strobed scan of the
    RL lines, the FIFO. Its scan timer counts in the owner's CPU cycles (16.16 fixed point).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_I8279_H
#define RBX_I8279_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
	// configuration (not saved)
	void *user;
	uint8_t (*in_rl)(void *user);              // NULL: not connected
	void (*out_sl)(void *user, uint8_t v);     // NULL: none
	void (*out_disp)(void *user, uint8_t v);
	uint32_t clock, cpu_hz;                    // the device clock, the owner CPU's clock
	// state (saved: from here)
	uint8_t d_ram[16], s_ram[8], fifo[8], cmd[8];
	uint8_t d_ram_ptr, s_ram_ptr, status, scanner;
	uint8_t autoinc, read_flag, ctrl_key, se_mode, key_down, debounce;
	uint32_t scanclock;                        // the scan clock in use (clock / divider)
	uint32_t period;                           // timer period in owner cycles, 16.16
	unsigned long next;                        // the next timer tick (owner cycles) ...
	uint32_t next_frac;                        // ... and its fraction (16 bits)
} i8279_t;

#define I8279_STATE_OFFSET offsetof(i8279_t, d_ram)
#define I8279_STATE_SIZE (sizeof(i8279_t) - offsetof(i8279_t, d_ram))

void i8279_reset(i8279_t *k, unsigned long now);
void i8279_run_to(i8279_t *k, unsigned long now);   // the scan ticks up to now
uint8_t i8279_read(i8279_t *k, int offset, unsigned long now);
void i8279_write(i8279_t *k, int offset, uint8_t data, unsigned long now);

#endif
