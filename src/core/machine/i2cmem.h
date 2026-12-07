/*  I2C memory (24Cxx serial EEPROMs on SDA / SCL), ported to C from MAME 0.289 src/devices/machine/i2cmem.cpp and
    i2cmem.h (BSD-3-Clause, copyright-holders: smf). The bit-level state machine (start / stop, device select,
    address, page writes committed at the stop, sequential reads) follows MAME one to one; the slave address is
    0xa0 with E0-E2 low, WC low. NVRAM: i2cmem_nv_load / i2cmem_nv_save (<nvram dir>/<set>.nv, the raw bytes).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_I2CMEM_H
#define RBX_I2CMEM_H

#include <stdint.h>

#define I2CMEM_MAX 0x800

typedef struct {
	/* ---- saved ---- */
	uint8_t data[I2CMEM_MAX];
	uint8_t page[16];
	int32_t scl, sdaw, sdar, state, bits, shift, devsel, addresshigh, byteaddr, page_offset, page_written_size;
	/* ---- configuration ---- */
	int read_page_size, write_page_size, data_size;
	int dirty;
	char nv_path[512];
} i2cmem_t;

// MAME's types: I2C_24C16 = (0, 16, 0x800), I2C_24C02 = (0, 8, 0x100) ...
void i2cmem_init(i2cmem_t *m, int read_page_size, int write_page_size, int data_size);
// MAME nvram_default: all 0xff, or the given bytes (a region of the data's size)
void i2cmem_default(i2cmem_t *m, const uint8_t *region, uint32_t size);
void i2cmem_reset(i2cmem_t *m);   // (the bus lines idle; the contents kept)
void i2cmem_write_sda(i2cmem_t *m, int state);
void i2cmem_write_scl(i2cmem_t *m, int state);
int i2cmem_read_sda(const i2cmem_t *m);
void i2cmem_nv_load(i2cmem_t *m, const char *set);
void i2cmem_nv_save(i2cmem_t *m);
int i2cmem_state(i2cmem_t *m, void *ctx, const char *tag);

#endif
