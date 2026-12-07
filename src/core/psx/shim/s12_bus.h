/* ReBOX: from pcsx_rearmed c8816799 as changed by ReSys12 (src/psx/shim/s12_bus.h); the notice below is the original's. This file is part of ReBOX. GPL-2.0-or-later. */
// ReSys12: hooks from the pcsx_rearmed core into the System 12 board (src/s12). GPL-2.0-or-later.
#ifndef S12_BUS_H
#define S12_BUS_H

#include <stdint.h>

// 0x1f000000-0x1fffffff in kuseg/kseg0/kseg1 that the core does not handle itself (RAM, scratchpad, 0x1f801000 hw regs)
#define S12_IS_BOARD(a) ((((a) & 0x1f000000u) == 0x1f000000u) && (((a) >> 29) == 0 || ((a) >> 29) == 4 || ((a) >> 29) == 5))

// ReBOX: the board the core runs on (System 12: s12.c s12_board; System 11: s11.c s11_board), set by the driver before
// psxInit. The core reaches the board's bus, resets, ROM DMA (channel 5), sub CPU event (PSXINT_S12) and VBLANK edges
// through it. bank_lo / bank_size: the read window the board maps again at its bank switches (the recompiler finds
// what is mapped there when a load from a constant address in it runs, not when it is compiled)
typedef struct {
	uint8_t (*read8)(uint32_t phys);
	uint16_t (*read16)(uint32_t phys);
	uint32_t (*read32)(uint32_t phys);
	void (*write8)(uint32_t phys, uint32_t v);
	void (*write16)(uint32_t phys, uint32_t v);
	void (*write32)(uint32_t phys, uint32_t v);
	void (*mem_reset)(void);
	void (*cpu_reset)(void);
	void (*dma5)(uint32_t madr, uint32_t bcr, uint32_t chcr);
	void (*dma5_done)(void);
	void (*event)(void);
	void (*vblank)(int state);
	uint32_t bank_lo, bank_size;
	// ReBOX (ZN, ADR-465): the SIO0 port when the board has devices on it (NULL: nothing attached, the stubs below).
	// sio_event runs at the core's PSXINT_SIO event (the board schedules it)
	void (*sio_write)(uint8_t v);
	uint8_t (*sio_read)(void);
	void (*sio_mode)(uint16_t v);
	void (*sio_ctrl)(uint16_t v);
	void (*sio_reset)(void);
	void (*sio_event)(void);
} psx_board_t;
extern psx_board_t psx_board;          // (rs12_psx_glue.c)
extern const psx_board_t s12_board;    // (namco/machine/s12.c)

// phys = address & 0x1fffffff
uint8_t s12_read8(uint32_t phys);
uint16_t s12_read16(uint32_t phys);
uint32_t s12_read32(uint32_t phys);
void s12_write8(uint32_t phys, uint32_t v);
void s12_write16(uint32_t phys, uint32_t v);
void s12_write32(uint32_t phys, uint32_t v);

// called from psxMemReset: copy the program flash into psxR, map the ROM bank window
void s12_mem_reset(void);
// called from psxReset after the CPU reset: boot hack etc.
void s12_cpu_reset(void);
// DMA channel 5 (System 12 ROM DMA) and its completion event (PSXINT_S12DMA)
void psxDma5(uint32_t madr, uint32_t bcr, uint32_t chcr); // (rs12_psx_glue.c: psx_board.dma5)
void s12_dma5(uint32_t madr, uint32_t bcr, uint32_t chcr);
void s12_dma5_done(void);
// ---- sub CPU side (src/s12/s12_sub.c) ----
// scheduled event (PSXINT_S12): runs the sub CPU up to the main CPU time and reschedules itself
void s12_event(void);
// screen VBLANK edge from the root counters (1 = start, 0 = end): H8 IRQ1 + port B bit 7 (MAME namcos12_sub_irq)
void s12_vblank(int state);
// reset the sub CPU side; called from s12_cpu_reset
void s12_sub_reset(void);

#endif
