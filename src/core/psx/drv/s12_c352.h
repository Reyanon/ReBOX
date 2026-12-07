// ReSys12: Namco C352 PCM sound chip (port of MAME src/devices/sound/c352.cpp, BSD-3-Clause, R. Belmont / superctr).
// This file is part of ReBOX. GPL-2.0-or-later.
// (ReBOX: the System 12 sound path's own C352, voice-major with the batch flag snapshots s12_sound.c needs; the other
// Namco boards use src/core/sound/c352.c. The names below keep the two apart in one link, ADR-404)
#ifndef RS12_C352_H
#define RS12_C352_H

#include <stdint.h>

#define c352_wave_wait s12c352_wave_wait
#define c352_init s12c352_init
#define c352_reset s12c352_reset
#define c352_sample_rate s12c352_sample_rate
#define c352_read s12c352_read
#define c352_write s12c352_write
#define c352_render s12c352_render
#define c352_render_half s12c352_render_half
#define c352_state_size s12c352_state_size
#define c352_state_save s12c352_state_save
#define c352_state_load s12c352_state_load

#ifdef __cplusplus
extern "C" {
#endif

// rom: wave ROM (8-bit samples / mu-law per voice flags), size in bytes.
// clock: chip clock in Hz (System 12: 25401600), divider: clock divider (System 12: 288) -> sample rate clock/divider.
extern void (*c352_wave_wait)(uint32_t addr, uint32_t len); // ReSys12 (s12_sub.c), NULL = not called
void c352_init(const uint8_t *rom, uint32_t rom_size, uint32_t clock, int divider);
void c352_reset(void);
uint32_t c352_sample_rate(void); // clock / divider (88200 on System 12)

// 16-bit register interface as the H8 sees it: offset = (address - 0x280000) / 2 (word index)
uint16_t c352_read(uint32_t offset);
void c352_write(uint32_t offset, uint16_t data);

// Render n stereo frames at c352_sample_rate() into out (interleaved L,R, int16). Only the front pair is mixed
// (System 12 routes outputs 0 and 1).
void c352_render(int16_t *out, int n);
// ReSys12: same chip-rate stepping, output at half the rate; returns the frames written ((phase + n) / 2)
int c352_render_half(int16_t *out, int n);

// Save state helpers (size in bytes, then copy out / in)
uint32_t c352_state_size(void);
void c352_state_save(void *dst);
void c352_state_load(const void *src);

#ifdef __cplusplus
}
#endif

#endif
