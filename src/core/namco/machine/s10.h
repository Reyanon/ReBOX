/*  Namco System 10 board on the ReSys12 PS1 core (ADR-415): the main board's I/O (the inputs, the I2C bus, the EXIO
    identification, the interrupt register and its 100 Hz I/O interrupt on IRQ10, the 1 MB RAM at 0x1f500000), the
    MEM(M) board (the Intel 28F640J5 program flash, its banks, the data ROMs) and the MEM(N) board (the Samsung
    K9F2808U0B NANDs, their DMA on channel 5), the program ROMs' bit order and the decrypters (ns10crypt.c), the BIOS
    copied out of the flash / the first NAND, the EXIO I/O board (its shared RAM, control registers, inputs, light
    guns and its TMP95C061, cpu/tlcs900), the MEM(P3) board (MEM(N) with a TMP95C061, its 8 MB RAM and the LC82310
    MP3 decoder, sound/lc82310.c). The sound is the PS1 SPU (psx/shim/rs12_spu.c) and on MEM(P3) the MP3 decoder's.
    From MAME 0.289 src/mame/namco/namcos10.cpp, namcos10_exio.cpp (BSD-3-Clause, copyright-holders: smf, windyfairy),
    src/devices/machine/nandflash.cpp and intelfsh.cpp (BSD-3-Clause).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_NAMCO_S10_H
#define RBX_NAMCO_S10_H

#include <stdint.h>
#include "s12_bus.h"

enum { S10_MEM_MEMM, S10_MEM_MEMN, S10_MEM_MEMP3, S10_MEM_MEMIO };
enum { S10_IO_NONE, S10_IO_EXIO, S10_IO_MGEXIO, S10_IO_EXFINALIO };

// a MAME ns10_* machine configuration (gen/ns10_machines.inc, tools/gen_ns10.py)
typedef struct {
	const char *machine;
	int mem, nand_count, nand_type, io;
	uint8_t swap[16];                  // m_unscrambler: bitswap<16>(data, swap[0] .. swap[15])
	int crypt;                         // 0 none, 1 type 1 (mrdrilr2), 2 type 2, 3 type 2 with the nonlinear table
	const uint64_t *emask, *dmask;
	uint16_t xmask;
	uint16_t (*nonlinear)(uint64_t prev_cipher, uint64_t prev_plain);
	uint16_t (*nonlinear_bit)(uint16_t bit);
	const uint64_t *iv;                // the IV table (NULL: the type-2 S-box)
} s10_machine_t;

// the machine configuration of a MAME machine name (NULL: none)
const s10_machine_t *s10_machine(const char *name);

typedef struct {
	const char *set;
	const s10_machine_t *m;
	uint8_t *main; uint32_t main_size;     // "maincpu:rom" (the BIOS copied out of the program ROM)
	uint8_t *nand; uint32_t nand_size;     // MEM(M): "nand" (the flash's contents), MEM(N): "nand0".."nandN" in a row
	uint8_t *data; uint32_t data_size;     // MEM(M): "data"
	uint8_t *nands[16]; uint32_t nands_size[16];
	uint8_t nand_file[16];                 // (ADR-436) 1: "nandI" a file region (nands[i] NULL), read with rbx_region_read
	int port_system, port_in1;
	int port_exio_in1, port_exio_in2;      // the EXIO's (-1: none)
	int port_exio_an[8];                   // EXIO_ANALOG1..8 (-1: none)
	const uint8_t *nl; uint32_t nl_size;   // "decrypter:nonlinear_table" (the type-2 decrypter's bit table; NULL: none)
	int port_memp3_dipsw;                  // MEM(P3): MEMP3_DIPSW (-1: none)
} S10Config;

// the EXIO's light guns (MAME EXIO_LIGHTGUN1..4: P1 X, P1 Y, P2 X, P2 Y), set by the driver from the frontend's input
void s10_set_gun(int i, uint16_t v);
// MEM(P3): the TMP95C061's AN0..AN3 (MAME P3_ANALOG1..4), set by the driver from the frontend's input
void s10_set_p3_analog(int i, uint16_t v);
// MEM(P3): the MP3 decoder's n stereo pairs at rate Hz added into mix (0: not MEM(P3))
int s10_mp3_render(int32_t *mix, int n, uint32_t rate);
// (ADR-437) the file NANDs' cache: its blocks and reads ahead; 0 = no file NAND
int s10_nb_conf(unsigned *slots, unsigned *ahead);

// the board's saved flash / NAND part (<set>.nv) and its change flag
extern uint8_t *s10_nv;
extern uint32_t s10_nv_size;
extern int *s10_nv_dirty;

// profile counters (ADR-417; counted when s10_prof_on): the NAND / flash words read (all, by the DMA), the words
// decrypted, the DMA transfers and their time, the SPU's time; the frame's line by namcos10.c (RBX_S10_PROF)
typedef struct {
	uint32_t nand_words, dma_words, dec_words, dma_n, memm_words, nb_reads;   // (nb_reads: file NAND blocks read)
	uint64_t dma_ns, clr_ns, spu_ns, spu_n;
	uint32_t mcu_sync, mcu_exec, mcu_cyc;   // the TMP95C061 (EXIO, MEM(P3)): syncs, runs, cycles run (and its time)
	uint64_t mcu_ns, mp3_ns;                // (and the MP3 decoder's time)
	// (ADR-437) the file NANDs' cache: the emulation thread's own reads (time, the longest), the reads ahead queued and
	// what became of them (done by the worker / taken back unread / waited for, and the wait), the LC82310 routine's
	// native runs (whole calls / step by step), the TMP95C061's accesses through the board's callbacks (not its RAM
	// window), the frame's time
	uint64_t nb_read_ns, nb_read_max_ns, nb_wait_ns;
	uint32_t nb_ahead, nb_hit, nb_taken, nb_late;
	// (ADR-454) the other blocks looked up: cached before / read ahead (first use), the longest wait for one
	uint32_t nb_look_hit, nb_look_ahead;
	uint64_t nb_wait_max_ns;
	uint32_t lc_whole, lc_step, p3_cb;
	uint32_t fd_run, fd_byte;   // (ADR-440) the feed loop's native runs and the MP3 bytes written in them
	uint64_t frame_ns;
	uint32_t p3_w, p3_held;   // the PS1's writes to the TMP95C061's RAM, of them held back
	uint32_t nand_run;        // (the NAND words read a page's run at a time)
} s10_prof_t;
// the sampled profile's marks (rbx_prof.h; named by namcos10.c): the PS1 (its code and the board's handlers), the
// TMP95C061, the PS1's writes to its RAM, the NAND DMA and the recompiler's invalidation after it, the MP3 decoder,
// the SPU (the GPU DMA: PSX_PA_GPU)
enum { S10_PA_PS1 = 32, S10_PA_MCU, S10_PA_P3W, S10_PA_NAND, S10_PA_CLEAR, S10_PA_MP3, S10_PA_SPU, S10_PA_END };
extern s10_prof_t s10_prof;
extern int s10_prof_on;
uint64_t s10_prof_ns(void);

// the board for a set (before psxInit; the BIOS copied into cfg->main): -1 out of memory
int s10_attach(const S10Config *cfg);
void s10_detach(void);
extern const psx_board_t s10_board;

#endif
