/*  Sega Universal Sound Board (G-80), ROM version (SEGAUSBROM). Ported from MAME 0.289 src/mame/sega/segausb.cpp
    (BSD-3-Clause, copyright-holders: Aaron Giles): its non-netlist path (ENABLE_SEGAUSB_NETLIST 0, MAME's default).
    An I8035 at 6 MHz (400 000 machine cycles a second) with its program in ROM, 4 x 256 bytes of work RAM whose low
    32 bytes drive three 8253 groups (two square-wave channels and a one-shot gate each) and their envelope DACs, an
    MM5837 noise source; the sound made at 2 MHz as MAME does, averaged to USB_RATE.
    Time unit: "ticks" of the 2 MHz clock (one I8035 machine cycle = 5 ticks).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_SEGAUSB_H
#define RBX_SEGAUSB_H

#include <stddef.h>
#include <stdint.h>

#include "../../cpu/mcs48/mcs48.h"

#define USB_TICK_HZ 2000000
#define USB_DECIM 40
#define USB_RATE (USB_TICK_HZ / USB_DECIM)   // (50 kHz out)

typedef struct {
	uint8_t holding, latchmode, latchtoggle, clockmode, bcdmode, output, lastgate, gate;
	uint16_t count, remain;
	int32_t subcount;
} usb_chan;

typedef struct {
	usb_chan chan[3];
	float env[3];
	float chan_cap[2];
	float gate1_cap, gate2_cap;
	uint8_t config;
} usb_group;

typedef struct {
	mcs48 cpu;   // (its configuration is set by usb_init; saved from MCS48_STATE_OFFSET)
	const uint8_t *rom;
	void (*put)(int32_t);   // the samples out, at USB_RATE
	// ---- state (plain data from here) ----
	uint8_t state_begin;
	uint8_t in_latch, out_latch, last_p2, work_bank, t1_clock, t1_mask, in_reset;
	uint8_t work_ram[4 * 256];
	usb_group grp[3];
	uint32_t noise_shift;
	uint8_t noise_state;
	int32_t noise_subcount;
	float noise_cap[3], noise_cr, final_cap;
	int64_t cpu_tick;    // the I8035's time
	int64_t snd_tick;    // the sound made up to here
	int64_t t1_next;     // the next T1 counter clock (every 256 ticks)
	int64_t slice_tick;  // (while the CPU runs: the slice's start, for the time of a work RAM write)
	int slice_req;
	float acc;
	int acc_n;
} usb_t;

#define USB_STATE_OFFSET offsetof(usb_t, state_begin)
#define USB_STATE_SIZE (sizeof(usb_t) - offsetof(usb_t, state_begin))

// rom: the "usbcpu" region (0x1000 bytes); put: where the samples go (USB_RATE), called while the board runs
void usb_init(usb_t *u, const uint8_t *rom, void (*put)(int32_t));
void usb_reset(usb_t *u);
// the host side (MAME status_r / data_w); `tick` = the host's time, the board caught up to it first
uint8_t usb_status_r(usb_t *u, int64_t tick);
void usb_data_w(usb_t *u, int64_t tick, uint8_t data);
// run the board (CPU and sound) up to `tick`
void usb_run_to(usb_t *u, int64_t tick);
// after a state load: the CPU's configuration back
void usb_restore(usb_t *u);
// a new frame's time base: every tick moved back by `ticks` (keeps the counters small)
void usb_rebase(usb_t *u, int64_t ticks);

#endif
