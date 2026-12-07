/*  Signetics 2650 CPU, ported to C from MAME 0.289 src/devices/cpu/s2650/s2650.cpp, s2650.h (BSD-3-Clause,
    copyright-holders: Juergen Buchmueller).
    The same instruction semantics, flags and clock counts as MAME's (clocks, not machine cycles): an instruction's
    clocks are counted before its operand accesses, as MAME takes them from its icount first. The IRQ line is looked
    at where MAME does: at the start of each s2650_run call (MAME's execute_run, once per timeslice), after RETE and
    after CPSU.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_S2650_H
#define RBX_S2650_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct s2650_s s2650_t;
struct s2650_s {
	// state (saved as a block, up to rpage)
	uint16_t ppc, page, iar, ea;
	uint8_t psl, psu, r, ir, halt, irq_state;
	uint8_t reg[7];
	uint8_t pad_;
	uint16_t ras[8];
	int64_t cycles;           // clocks run since reset
	// bus: 256-byte pages of the 32 KB program space read directly when set, else through the callbacks
	const uint8_t *rpage[128];
	int64_t target;           // (s2650_run's; a handler ends the run after its instruction by setting it to cycles)
	uint8_t (*read)(void *ctx, uint16_t a);
	void (*write)(void *ctx, uint16_t a, uint8_t v);
	uint8_t (*data_r)(void *ctx, int port);            // REDC / REDD (port 0 = control, 1 = data)
	void (*data_w)(void *ctx, int port, uint8_t v);    // WRTC / WRTD
	uint8_t (*io_r)(void *ctx, uint8_t port);          // REDE
	void (*io_w)(void *ctx, uint8_t port, uint8_t v);  // WRTE
	int (*sense)(void *ctx);                           // NULL: the SI bit as set
	void (*flag)(void *ctx, int state);                // FO changes
	uint8_t (*intack)(void *ctx);                      // the interrupt vector
	void *ctx;
};

#define S2650_STATE_SIZE ((uint32_t)offsetof(s2650_t, rpage))

void s2650_init(s2650_t *c);     // clears everything (set the bus after)
void s2650_reset(s2650_t *c);    // (device_reset; the clock count kept)
// run until c->cycles >= target (MAME's execute_run: the IRQ line checked first)
void s2650_run(s2650_t *c, int64_t target);
void s2650_set_irq(s2650_t *c, int state);
int s2650_get_flag(const s2650_t *c);

#ifdef __cplusplus
}
#endif

#endif
