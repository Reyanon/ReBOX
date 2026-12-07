/*  Jaleco driving games (cischeat.c): what the board and its sound side (cischeat_snd.c, the sound 68000 on the
    second Musashi instance, run by a worker a slice behind the main CPU) share. Ported from MAME 0.289
    src/mame/jaleco/cischeat.cpp (BSD-3-Clause, copyright-holders: Luca Elia).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_JALECO_CISCHEAT_H
#define RBX_JALECO_CISCHEAT_H

#include <stdint.h>

enum { K_BIGRUN, K_CISCHEAT, K_F1GPSTAR, K_F1GPSTR2 };
enum { C_MAIN, C_ROAD1, C_ROAD2, C_SOUND, C_IO };

#define LINES 256
#define FPS_MHZ 60000
#define SLICES 2
#define SND_CLOCK 6000000

struct cischeat_state {   // (on the heap, ADR-040; the state file's "cischeat" block up to state_end)
	uint16_t ram[0x10000 / 2];
	uint16_t link[0x800 / 2];
	uint16_t share[2][0x8000 / 2];      // with the road CPUs (road1, road2)
	uint16_t scrollram[3][0x8000 / 2];
	uint16_t pal[0x8000 / 2];
	uint16_t roadram[2][0x800 / 2];
	uint16_t rram[2][0x4000 / 2];       // the road CPUs' RAM
	uint16_t sram[0x20000 / 2];         // the sound CPU's RAM
	uint16_t ioshare[0x1000 / 2], ioram[0x4000 / 2];
	uint16_t scrollx[3], scrolly[3], scroll_flag[3];
	uint16_t latch[2];                  // to the sound CPU, from it
	int32_t ip_select;
	uint16_t ioready;
	uint8_t io_value, motor;
	uint8_t held[5];                    // the CPU's reset line asserted
	uint8_t okibank[2];
	uint16_t ga_hs_ram[8];
	uint8_t ga_hs;
	uint32_t fnum, runs;                // MAME's frame number (counted at the vblank's end), frames run
	uint64_t frac[5], out_frac, ym_frac;
	uint32_t oki_acc[2];
	int32_t oki_hold[2];
	uint8_t state_end;
};
// (the sound side owns sram, latch[1], held[C_SOUND], okibank, ga_hs_ram, ga_hs, frac[C_SOUND], ym_frac, oki_acc and
// oki_hold while the frame runs: the board reads them only after cis_snd_sync)
extern struct cischeat_state *cis_bp;
extern int cis_kind, cis_ga, cis_ncpu;
extern uint8_t *cis_srom;
extern uint32_t cis_srom_size;

// the sound side (cischeat_snd.c)
int cis_snd_init(uint8_t *const oki_rom[2], const uint32_t oki_size[2]);   // 0 = ok (OKIs, YM2151, audio, job)
void cis_snd_map(void);           // the sound CPU's core and map (after the ROM is swapped and decoded)
void cis_snd_exit(void);
void cis_snd_reset(void);         // after m68k_multi_reset (the CPU's context taken from its slot there)
// what the main CPU does to the sound side, in the slice it runs (applied before the sound CPU's part of that slice)
enum { CIS_EV_LATCH, CIS_EV_IRQ4, CIS_EV_RESET };
void cis_snd_event(int ev, uint16_t v);
void cis_snd_slice_done(int sl);  // the main side of a slice done (sl: 0 / 1 in the line)
void cis_snd_sync(void);          // the sound side up to the slices done (before reading what it owns)
void cis_snd_answer_read(void);   // cis_snd_sync for the main CPU reading the answer latch (counted for the log)
void cis_snd_frame_end(void);     // the frame's sound (all slices done) into rbx_audio
// state: before m68k_multi_state (a save: the CPU's context into its slot), the chips' blocks after the board's,
// then after a load (the CPU's context from its slot)
void cis_snd_state_pre(int load);
int cis_snd_state_chips(void *ctx, int load);
void cis_snd_state_post(void);

#endif
