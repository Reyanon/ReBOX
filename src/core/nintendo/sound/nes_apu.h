/*  The RP2A03 APU (NES / VS. System). Ported from MAME src/devices/sound/nes_apu.cpp, nes_defs.h (GPL-2.0+,
    copyright-holders: Matthew Conte): two squares, triangle, noise (the RP2A03's long-mode-only LFSR: apu2a03_device),
    DPCM (its fetches through the board's read callback), the frame IRQ (4-step mode, every 29830 clocks) and MAME's
    non-linear mixer. One output sample every 4 CPU clocks (MAME's stream rate clock / 4), averaged by the board.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NES_APU_H
#define RBX_NES_APU_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
	uint8_t regs[4];
	int32_t vbl_length, freq;
	int32_t phaseacc, env_phase, sweep_phase;   // (MAME's floats: whole numbers well inside a float's 24 bits, so the
	uint8_t adder, env_vol, enabled, output;    //  same sums as integers; saved as floats, nesapu_state_floats)
} nesapu_square_t;
typedef struct {
	uint8_t regs[4];
	int32_t linear_length;
	uint8_t linear_reload;
	int32_t vbl_length, write_latency;
	int32_t phaseacc;
	uint8_t adder, counter_started, enabled, output;
} nesapu_triangle_t;
typedef struct {
	uint8_t regs[4];
	uint16_t lfsr;
	int32_t vbl_length;
	int32_t phaseacc, env_phase;
	uint8_t env_vol, enabled, output;
} nesapu_noise_t;
typedef struct {
	uint8_t regs[4];
	uint32_t address, length;
	int32_t bits_left;
	int32_t phaseacc;
	uint8_t cur_byte, enabled, irq_occurred;
	int16_t vol;
	uint8_t output;
} nesapu_dpcm_t;

typedef struct {
	// ---- state (saved: from squ) ----
	nesapu_square_t squ[2];
	nesapu_triangle_t tri;
	nesapu_noise_t noi;
	nesapu_dpcm_t dpcm;
	uint8_t step_mode, frame_irq_enabled, frame_irq_occurred, irq_line;
	int64_t cyc;                 // the CPU clock the APU has reached
	int64_t frame_next;          // the frame IRQ timer's next expiry (-1 = off)
	uint32_t sub;                // clocks toward the next sample (0..3)
	float acc;                   // the board's averaging: samples summed, their count
	int32_t acc_n;
	// ---- configuration (from here: set by nesapu_init) ----
	int32_t samps_per_sync, frame_clocks;
	int32_t vbl_times[32], sync_times1[32], sync_times2[128];
	uint8_t (*mem_read)(void *ctx, uint16_t a);
	void (*irq)(void *ctx, int state);
	void *ctx;
	int32_t divider;             // APU samples averaged into one output sample
	int32_t gain;                // output = mixer (0 .. 1) x gain
	int32_t *out;                // the board's buffer (the samples are stored), its size, the count so far
	int32_t out_cap, out_n;
	int short_noise;             // the noise's short mode ($400E bit 7: MAME's NES_APU of the RP2A03G), set after init
} nesapu_t;
#define NESAPU_STATE_OFFSET offsetof(nesapu_t, squ)
#define NESAPU_STATE_SIZE (offsetof(nesapu_t, samps_per_sync) - offsetof(nesapu_t, squ))

void nesapu_init(nesapu_t *a, int divider, int gain);
void nesapu_reset(nesapu_t *a, int64_t cyc);   // (device_reset at CPU clock cyc)
void nesapu_run(nesapu_t *a, int64_t cyc);     // the samples up to CPU clock cyc (into a->out), the frame IRQ
void nesapu_write(nesapu_t *a, int64_t cyc, int offset, uint8_t v);   // ($4000-$4017 offset 0x00-0x17)
uint8_t nesapu_status_r(nesapu_t *a, int64_t cyc);
uint32_t nesapu_rate(int64_t cpu_clock, int divider);
// the phase counters as floats in the state (to_float = 1, before saving or loading it) and back (0, after): the saved
// layout of the float version
void nesapu_state_floats(nesapu_t *a, int to_float);

#endif
