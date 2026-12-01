/*  Fujitsu MB88xx series 4-bit MCUs (MB88201 / MB88202 / MB8841 / MB8842 / MB8843 / MB8844), ported to C99
    from MAME src/devices/cpu/mb88xx/mb88xx.cpp and mb88xx.h (license: BSD-3-Clause, copyright-holders: Ernesto Corvi;
    "Core implementation for the portable Fujitsu MB88xx series MCU emulator. Written by Ernesto Corvi").
    This file is part of ReBOX. GPL-2.0-or-later.

    Time unit: mb88_execute() takes and returns CPU cycles, as MAME's icount. One cycle = 6 input clocks
    (MAME execute_clocks_to_cycles: (clocks + 5) / 6), so a 1.536 MHz MCU runs 256000 cycles per second.
    Most instructions take 1 cycle, the two-byte ones (JPA / EN / DIS / CALL / JPL) 2, taking an interrupt 3 more.
    The internal timer prescaler (pio bit 7) ticks TL every 32 cycles (MAME TIMER_PRESCALE, a guess there too).
    The serial port (pio bits 5-4 = 2: internal shift clock) shifts one SI bit every cycle (MAME: an emu_timer at
    clock / 6 Hz); here the ticks are stepped between instructions and at the end of mb88_execute instead of by a
    device timer.

    Memory: program ROM (rom pointer, addresses masked to the type's program width; bytes past rom_size read 0)
    and the internal data RAM (ram[], masked to the type's data width, nibbles), as MAME's internal maps.

    Save state: the struct holds no run-time pointers outside the configuration part; save the bytes
    from MB88_STATE_OFFSET for MB88_STATE_SIZE.
*/
#ifndef RBX_MB88XX_H
#define RBX_MB88XX_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

// chip types (MAME device types): program / data address width
enum {
	MB88_MB88201,   // 9 / 4   (512 B ROM, 16 nibbles RAM)
	MB88_MB88202,   // 10 / 5  (1 KB, 32)
	MB88_MB8841,    // 11 / 7  (2 KB, 128)
	MB88_MB8842,    // 11 / 7  (2 KB, 128)
	MB88_MB8843,    // 10 / 6  (1 KB, 64)
	MB88_MB8844     // 10 / 6  (1 KB, 64)
};

// input clocks per CPU cycle (MAME execute_clocks_to_cycles)
#define MB88_CLOCK_DIVIDER 6

// MAME input lines (MB88XX_IRQ_LINE / MB88XX_TC_LINE); also the 'line' passed to irq_ack: 0 external, 1 timer,
// 2 serial (MAME standard_irq_callback(0/1/2))
enum { MB88_IRQ_LINE = 0, MB88_TC_LINE = 1, MB88_SERIAL_IRQ = 2 };

typedef struct mb88 mb88;
struct mb88 {
	// ---- configuration (set after mb88_init, not part of the saved state) ----
	const uint8_t *rom;          // program ROM
	uint32_t rom_size;           // bytes in rom (set to the type's full size by mb88_init)
	void *userdata;
	uint8_t (*read_k)(void *user);                         // K3-K0 input (MAME read_k); NULL = 0
	void (*write_o)(void *user, uint8_t v, uint8_t mask);  // O7-O0 through the PLA (MAME write_o, mem_mask); NULL = none
	void (*write_p)(void *user, uint8_t v);                // P3-P0 output (MAME write_p)
	uint8_t (*read_r)(void *user, int port);               // R port 0-3 input (MAME read_r<N>); NULL = 0
	void (*write_r)(void *user, int port, uint8_t v);      // R port 0-3 output (MAME write_r<N>)
	int (*read_si)(void *user);                            // serial input line (MAME read_si); NULL = 0
	void (*irq_ack)(void *user, int line);                 // MAME standard_irq_callback (0 ext, 1 timer, 2 serial); NULL = none
	const uint8_t *pla_data;     // MAME set_pla_data (used when pla_bits == 4); NULL = output the index
	uint8_t pla_bits;            // MAME set_pla_bits: 8 (default) or 4
	int type;
	uint16_t prog_mask;          // from the type
	uint8_t data_mask;           // from the type

	// ---- state (from here to the end: plain data, memcpy-able) ----
	uint8_t state_begin;
	uint8_t PC;                  // 6 bits
	uint8_t PA;                  // page address
	uint16_t SP[4];              // 4 x 10-bit return addresses; bits 15-13 hold C / Z / ST during an interrupt
	uint8_t SI;                  // stack index
	uint8_t A, X, Y;
	uint8_t st, zf, cf, vf, sf, iflag;
	uint8_t pio;                 // peripheral enable bits
	uint8_t TH, TL, TP;          // timer high / low / prescaler
	uint8_t ctr;                 // current TC pin level
	uint8_t SB;                  // serial buffer
	uint16_t SBcount;            // bits received
	uint8_t o_output;
	uint8_t pending_irq;
	uint8_t in_irq;
	uint8_t serial_on;           // MAME m_serial timer armed (period: 1 cycle)
	int32_t serial_due;          // serial ticks elapsed but not yet run
	int icount;

	uint8_t ram[128];            // data RAM (low nibbles)
};

#define MB88_STATE_OFFSET offsetof(mb88, state_begin)
#define MB88_STATE_SIZE (sizeof(mb88) - offsetof(mb88, state_begin))

// clears the struct (configuration and RAM included, MAME device_start: IF / TC level / O latch = 0) and sets the
// chip type; then set rom / callbacks and call mb88_reset
void mb88_init(mb88 *c, int type);
// MAME device_reset (RAM, the IRQ / TC pin levels and the O latch are kept)
void mb88_reset(mb88 *c);
// runs while the cycle budget is > 0 (as MAME execute_run; nothing if cycles <= 0); returns the cycles used
int mb88_execute(mb88 *c, int cycles);
// _IRQ pin, logical level (1 = asserted): an interrupt on the rising edge when enabled (pio bit 2)
void mb88_set_irq(mb88 *c, int state);
// _TC pin (external timer clock): the timer counts on a falling edge when enabled (pio bit 6)
void mb88_set_tc(mb88 *c, int state);
// MAME execute_set_input (MB88_IRQ_LINE / MB88_TC_LINE)
void mb88_set_input(mb88 *c, int line, int state);
// current 11-bit program address (PA << 6 | PC)
static inline int mb88_pc(const mb88 *c) { return ((int)c->PA << 6) + c->PC; }

#ifdef __cplusplus
}
#endif

#endif
