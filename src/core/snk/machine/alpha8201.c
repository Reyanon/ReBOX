/*  Alpha Denshi ALPHA-8201 family protection, ported from MAME 0.289 src/mame/alpha/alpha8201.cpp
    (BSD-3-Clause, copyright-holders: hap). See alpha8201.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "alpha8201.h"

#include <string.h>

#define A (a->st)

static void mcu_writeram(alpha8201_t *a)
{
	// RAM WR is level-triggered
	if (A.bus && (A.mcu_d & 0xc) == 0xc)
		A.ram[A.mcu_address] = (uint8_t)(A.mcu_r[0] << 4 | A.mcu_r[1]);
}

static void mcu_update_address(alpha8201_t *a)
{
	A.mcu_address = (uint16_t)((A.mcu_d << 8 & 0x300) | A.mcu_r[2] << 4 | A.mcu_r[3]);
	mcu_writeram(a);
}

static uint8_t mcu_read_r(void *user, int index)
{
	alpha8201_t *a = (alpha8201_t *)user;
	if (index > 1)
		return 0xf;   // (R2 / R3 inputs not connected: the CMOS idle level)
	uint8_t ret = 0;
	if (A.bus && (~A.mcu_d & 4))
		ret = A.ram[A.mcu_address];
	if (index == 0)
		ret >>= 4;
	return ret & 0xf;
}

static void mcu_write_r(void *user, int index, uint8_t data)
{
	alpha8201_t *a = (alpha8201_t *)user;
	if (index > 3)
		return;
	// R0,R1: RAM data, R2,R3: RAM A0-A7
	A.mcu_r[index] = data & 0xf;
	mcu_update_address(a);
}

static void mcu_write_d(void *user, uint16_t data)
{
	alpha8201_t *a = (alpha8201_t *)user;
	// D0,D1: RAM A8,A9, D2: _RD, D3: WR
	A.mcu_d = data;
	mcu_update_address(a);
}

static void setup(alpha8201_t *a, const uint8_t *rom, uint32_t size)
{
	hmcs40_init(&a->mcu, HMCS40_FAMILY_44, 1, rom, size);   // HD44801 (CMOS)
	a->mcu.read_r = mcu_read_r;
	a->mcu.write_r = mcu_write_r;
	a->mcu.write_d = mcu_write_d;
	a->mcu.user = a;
}

int alpha8201_init(alpha8201_t *a, const uint8_t *rom, uint32_t size)
{
	memset(a, 0, sizeof(*a));
	if (!rom || size < 0x2000)
		return -1;
	setup(a, rom, 0x2000);
	return 0;
}

void alpha8201_reset(alpha8201_t *a)
{
	const uint8_t *rom = a->mcu.rom;
	const uint32_t size = a->mcu.rom_words * 2;
	memset(&a->st, 0, sizeof(a->st));
	setup(a, rom, size);   // (the MCU as at power on: MAME's device_start zerofill)
	// device_reset: the bus to the host, INT0 low; then the MCU's (its ports to input: the callbacks above)
	A.bus = 0;
	hmcs40_set_input(&a->mcu, HMCS40_INPUT_INT0, 0);
	hmcs40_reset(&a->mcu);
}

void alpha8201_bus_dir_w(alpha8201_t *a, int state)
{
	// RAM bus direction 0: external, 1: MCU side
	A.bus = state ? 1 : 0;
	mcu_writeram(a);
}

void alpha8201_mcu_start_w(alpha8201_t *a, int state)
{
	hmcs40_set_input(&a->mcu, HMCS40_INPUT_INT0, state);   // (MCU INT0)
}
