/*  Zilog Z180 / Hitachi HD647180X. Ported from MAME 0.289 src/devices/cpu/z180/z180.cpp, z180.h, z180ops.h,
    z180tbl.h, z180*.hxx, hd647180x.cpp (BSD-3-Clause, copyright-holders: Juergen Buchmueller, AJR).
    The opcode file is made by tools/conv_z180.py.
    This file is part of ReBOX. GPL-2.0-or-later.

    One CPU at a time (the state is global). Time is in CPU cycles (the input clock / 2).
    Memory: read / write get the 20-bit physical address (after the MMU). With an internal ROM (HD647180X) the
    first 16 KB read from it, and the 512 bytes of internal RAM sit at the end of the 64 KB block set by RMCR.
    I/O: in / out get the 16-bit port; the internal registers (0x00..0x7f of block IOCR) never reach them.
    The ASCI and CSI/O serial channels are not emulated (their registers read 0xff).
*/
#ifndef RBX_Z180_H
#define RBX_Z180_H

#include <stdint.h>

enum { Z180_IRQ0 = 0, Z180_IRQ1 = 1, Z180_IRQ2 = 2 };

typedef struct {
	uint8_t (*read)(uint32_t a);
	void (*write)(uint32_t a, uint8_t v);
	uint8_t (*in)(uint16_t port);
	void (*out)(uint16_t port, uint8_t v);
	uint8_t (*port_in)(int port);   // HD647180X parallel port A..G (0..6), NULL: 0xff
	void (*port_out)(int port, uint8_t data, uint8_t ddr);
} z180_bus;

extern z180_bus z180_cb;

// rom: the HD647180X's internal ROM (NULL: a plain Z80180)
void z180_init(const uint8_t *rom, uint32_t rom_size);
void z180_exit(void);
void z180_reset(void);
// runs until the cycle counter reaches target (it may pass it by one instruction)
void z180_run(int64_t target);
int64_t z180_cycles(void);
uint16_t z180_pc(void);
void z180_set_cycles(int64_t c);
void z180_set_irq(int line, int state);
void z180_set_nmi(int state);
// the whole state (registers, internal I/O, internal RAM, the cycle counter)
uint32_t z180_state_size(void);
void *z180_state_ptr(void);

#endif
