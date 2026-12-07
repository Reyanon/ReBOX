/*  Cinematronics CPU (CCPU), ported to C from MAME 0.289 src/devices/cpu/ccpu/ccpu.cpp, ccpu.h (BSD-3-Clause,
    copyright-holders: Aaron Giles; thanks to Zonn Moore for his documentation).
    The same instruction semantics, flags and cycle counts as MAME's. The program space (15-bit address, 8-bit bus) is
    a flat 32 KB array the board fills from its ROM map; the data space is 256 words of RAM (a board's bank pointer);
    the I/O ports, the external input line (JMI / joystick), and the vector output (the DV instruction) are callbacks.
    Run as MAME's execute_run: ccpu_run executes until icount <= 0 (an instruction may overshoot it); a board's
    callback ends the run after the current instruction with c->stop = 1 (MAME's abort_timeslice: icount kept).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_CCPU_H
#define RBX_CCPU_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ccpu_s ccpu_t;
struct ccpu_s {
	// state (saved as a block, up to prog)
	uint16_t PC, A, B, J, X, Y, T;
	uint8_t I, P;
	uint8_t accb;               // the accumulator in use: 0 = A, 1 = B (MAME m_acc)
	uint8_t waiting, watchdog, extinput;
	uint16_t a0flag, ncflag, cmpacc, cmpval;
	uint16_t miflag, nextmiflag, nextnextmiflag, drflag;
	int32_t icount;
	uint8_t stop, pad_[3];
	// configuration (not saved)
	const uint8_t *prog;        // 32 KB: the program space (the board's map applied)
	uint16_t *ram;              // 256 words of data RAM (MAME's data space 0x00-0xff)
	uint8_t (*io_r)(void *user, int port);              // ports 0x00-0x17 (bit 0 used)
	void (*io_w)(void *user, int port, int data);       // ports 0-7, one bit
	uint8_t (*ext_r)(void *user);                       // the external input (NULL: the JMI jumper, read_jmi)
	void (*vec)(void *user, int16_t sx, int16_t sy, int16_t ex, int16_t ey, uint8_t shift);
	void *user;
};
#define CCPU_STATE_SIZE offsetof(ccpu_t, prog)

void ccpu_reset(ccpu_t *c);
// run for that many cycles (MAME's icount); returns the cycles run (may be more than asked)
int ccpu_run(ccpu_t *c, int cycles);
// MAME wdt_trigger (the screen's vblank): wakes a FRM wait, a third one without CST resets the CPU
void ccpu_wdt_trigger(ccpu_t *c);
uint8_t ccpu_read_jmi(const ccpu_t *c);

#ifdef __cplusplus
}
#endif

#endif
