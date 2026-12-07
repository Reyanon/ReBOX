/*  ER2055 EAROM (64 bytes), after MAME src/devices/machine/er2055.cpp (BSD-3-Clause, copyright-holders: Aaron Giles),
    as the Atari vector boards wire it: earom_write (address and data latched), earom_control_w (CK = DB0, C1 = /DB2,
    C2 = DB1, CS1 = DB3, /CS2 = GND), earom_read (the data latch). The struct is plain state (saved by the board).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ER2055_H
#define RBX_ER2055_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct {
	uint8_t rom[64];
	uint8_t addr, data, ctrl, pad_;
} er2055_t;

enum { ER_CK = 1, ER_C1 = 2, ER_C2 = 4, ER_CS1 = 8, ER_CS2 = 16 };

static inline void er2055_update(er2055_t *e)
{
	switch (e->ctrl & (ER_C1 | ER_C2)) {
	case 0: e->rom[e->addr] &= e->data; break;   // write
	case ER_C2: e->rom[e->addr] = 0xff; break;    // erase
	}
}
static inline void er2055_set_control(er2055_t *e, int cs1, int cs2, int c1, int c2)
{
	const uint8_t old = e->ctrl;
	e->ctrl = (uint8_t)((old & ER_CK) | (c1 ? ER_C1 : 0) | (c2 ? ER_C2 : 0) | (cs1 ? ER_CS1 : 0) | (cs2 ? ER_CS2 : 0));
	if ((e->ctrl & (ER_CS1 | ER_CS2)) != (ER_CS1 | ER_CS2) || e->ctrl == old)
		return;
	er2055_update(e);
}
static inline void er2055_set_clk(er2055_t *e, int state)
{
	const uint8_t old = e->ctrl;
	e->ctrl = state ? (uint8_t)(e->ctrl | ER_CK) : (uint8_t)(e->ctrl & ~ER_CK);
	if ((e->ctrl & (ER_CS1 | ER_CS2)) == (ER_CS1 | ER_CS2) && e->ctrl != old && !state) {
		if (e->ctrl & ER_C1)
			e->data = e->rom[e->addr];
		er2055_update(e);
	}
}
static inline void er2055_write(er2055_t *e, uint32_t offset, uint8_t v)   // (earom_write)
{
	e->addr = (uint8_t)(offset & 0x3f);
	e->data = v;
}
static inline void er2055_control_w(er2055_t *e, uint8_t v)   // (earom_control_w)
{
	er2055_set_control(e, (v >> 3) & 1, 1, !((v >> 2) & 1), (v >> 1) & 1);
	er2055_set_clk(e, v & 1);
}

// the EAROM's contents kept in <nvram dir><set>.nv (path empty: none): loaded at init over fill, saved at exit
const char *rbx_nvram_dir(void);
static inline void er2055_load(er2055_t *e, char *path, size_t n, const char *set, uint8_t fill)
{
	memset(e->rom, fill, sizeof(e->rom));
	path[0] = 0;
	const char *dir = rbx_nvram_dir();
	if (!dir)
		return;
	snprintf(path, n, "%s%s.nv", dir, set);
	FILE *f = fopen(path, "rb");
	if (f) {
		if (fread(e->rom, 1, sizeof(e->rom), f) != sizeof(e->rom))
			memset(e->rom, fill, sizeof(e->rom));
		fclose(f);
	}
}
static inline void er2055_save(const er2055_t *e, char *path)
{
	if (!path[0])
		return;
	FILE *f = fopen(path, "wb");
	if (f) {
		fwrite(e->rom, 1, sizeof(e->rom), f);
		fclose(f);
	}
	path[0] = 0;
}

#endif
