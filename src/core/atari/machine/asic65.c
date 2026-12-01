/*  The Atari ASIC65. Ported from MAME src/mame/atari/asic65.cpp, asic65.h (BSD-3-Clause, copyright-holders: Aaron
    Giles).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "asic65.h"

#include "../../rbx.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define DSP_CLOCK 5000000          // 20 MHz, a cycle 4 clocks

enum { OP_UNKNOWN, OP_REFLECT, OP_CHECKSUM, OP_VERSION, OP_RAMTEST, OP_RESET, OP_SIN, OP_COS, OP_ATAN, OP_TMATRIXMULT,
       OP_MATRIXMULT, OP_TRANSFORM, OP_YORIGIN, OP_INITBANKS, OP_SETBANK, OP_VERIFYBANK };
#define MAX_COMMANDS 0x2b

static const uint8_t command_map[3][MAX_COMMANDS] = {
	{   // standard version
		OP_UNKNOWN, OP_REFLECT, OP_CHECKSUM, OP_VERSION, OP_RAMTEST, OP_UNKNOWN, OP_UNKNOWN, OP_RESET,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_TMATRIXMULT, OP_UNKNOWN,
		OP_MATRIXMULT, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_SIN, OP_COS, OP_YORIGIN, OP_TRANSFORM,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN
	},
	{   // Steel Talons version
		OP_UNKNOWN, OP_REFLECT, OP_CHECKSUM, OP_VERSION, OP_RAMTEST, OP_UNKNOWN, OP_UNKNOWN, OP_RESET,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_TMATRIXMULT, OP_UNKNOWN, OP_MATRIXMULT, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_SIN, OP_COS,
		OP_ATAN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN
	},
	{   // Guardians version
		OP_UNKNOWN, OP_REFLECT, OP_CHECKSUM, OP_VERSION, OP_RAMTEST, OP_UNKNOWN, OP_UNKNOWN, OP_RESET,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_INITBANKS, OP_SETBANK,
		OP_VERIFYBANK, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN,
		OP_UNKNOWN, OP_UNKNOWN, OP_UNKNOWN
	}
};

// ---- the TMS32015's I/O (asic65_io_map: port 0 the 68000's data, port 1 the status; mirror 6) ----
static uint16_t dsp_in(void *user, int port)
{
	asic65_t *a = (asic65_t *)user;
	if (!(port & 1)) {   // m68k_r
		a->tfull = 0;
		return a->tdata;
	}
	// stat_r: 68FULL, TFULL, CMD, the jumper
	return (uint16_t)((a->f68full << 15) | (a->tfull << 14) | (a->cmd << 13) | 0x1000);
}

static void dsp_out(void *user, int port, uint16_t data)
{
	asic65_t *a = (asic65_t *)user;
	if (!(port & 1)) {   // m68k_w
		a->f68full = 1;
		a->f68data = data;
	} else   // stat_w
		a->xflg = data & 1;
}

static int dsp_bio(void *user)
{
	const asic65_t *a = (const asic65_t *)user;
	return !a->tfull;   // (get_bio: ASSERT while the 68000's word is not there)
}

int asic65_init(asic65_t *a, int type, const uint8_t *rom, uint32_t rom_size)
{
	memset(a, 0, sizeof(*a));
	a->type = type;
	a->yorigin = 0x1800;
	if (type == ASIC65_ROMBASED) {
		a->rom = (uint16_t *)calloc(0x1000, sizeof(uint16_t));
		if (!a->rom)
			return -1;
		for (uint32_t i = 0; i < 0x1000 && rom && 2 * i + 1 < rom_size; i++)
			a->rom[i] = (uint16_t)(rom[2 * i] << 8 | rom[2 * i + 1]);
		tms320c1x_init(&a->cpu);
		a->cpu.rom = a->rom;
		a->cpu.rom_mask = 0xfff;
		a->cpu.ram_mask = 0xff;
		a->cpu.in = dsp_in;
		a->cpu.out = dsp_out;
		a->cpu.bio = dsp_bio;
		a->cpu.user = a;
	}
	return 0;
}

void asic65_exit(asic65_t *a)
{
	free(a->rom);
	a->rom = NULL;
}

void asic65_reset(asic65_t *a)
{
	a->command = 0;
	memset(a->param, 0, sizeof(a->param));
	a->yorigin = 0x1800;
	a->param_index = a->result_index = a->reset_state = a->last_bank = 0;
	a->tfull = a->f68full = a->cmd = a->xflg = 0;
	a->f68data = a->tdata = 0;
	a->cpu_reset = 0;
	a->pend = 0;
	a->dsp_debt = 0;
	if (a->type == ASIC65_ROMBASED)
		tms320c1x_reset(&a->cpu);
}

void asic65_reset_line(asic65_t *a, int state)
{
	if (a->type == ASIC65_ROMBASED) {   // rom-based means reset and clear states
		if (a->cpu_reset && !state)
			tms320c1x_reset(&a->cpu);   // (the line released: the device reset)
		a->cpu_reset = (uint8_t)(state != 0);
		return;
	}
	if (state && !a->reset_state)   // if reset is being signalled, clear everything
		a->command = -1;
	else if (!state && a->reset_state) {   // if reset is going high, latch the command
		if (a->command != -1)
			asic65_data_w(a, 1, (uint16_t)a->command);
	}
	a->reset_state = (uint8_t)(state != 0);
}

void asic65_data_w(asic65_t *a, int offset, uint16_t data)
{
	if (a->type == ASIC65_ROMBASED) {   // a deferred write (synced_write)
		a->tfull = 1;
		a->cmd = (uint8_t)(offset & 1);
		a->tdata = data;
		tms320c1x_set_irq(&a->cpu, 1);
		return;
	}
	if (!(offset & 1)) {   // parameters go to offset 0
		a->param[a->param_index++] = data;
		if (a->param_index >= 32)
			a->param_index = 32;
	} else {   // commands go to offset 2
		a->command = data;
		a->result_index = a->param_index = 0;
	}
}

uint16_t asic65_read(asic65_t *a)
{
	int64_t element, result64 = 0;
	uint16_t result = 0;
	if (a->type == ASIC65_ROMBASED) {   // rom-based just returns latched data
		a->f68full = 0;
		return a->f68data;
	}
	const int command = (a->command >= 0 && a->command < MAX_COMMANDS) ? command_map[a->type][a->command] : OP_UNKNOWN;
	const uint16_t *p = a->param;
	switch (command) {
	case OP_REFLECT:
		if (a->param_index >= 1)
			result = p[--a->param_index];
		break;
	case OP_CHECKSUM: result = 0x0027; break;
	case OP_VERSION: result = 0x0013; break;
	case OP_RAMTEST: result = 0; break;
	case OP_RESET: a->result_index = a->param_index = 0; break;
	case OP_SIN:
		if (a->param_index >= 1)
			result = (uint16_t)(int)(16384. * sin(3.14159265358979323846 * (double)(int16_t)p[0] / 32768.));
		break;
	case OP_COS:
		if (a->param_index >= 1)
			result = (uint16_t)(int)(16384. * cos(3.14159265358979323846 * (double)(int16_t)p[0] / 32768.));
		break;
	case OP_ATAN:
		if (a->param_index >= 4) {
			const int32_t xint = (int32_t)((uint32_t)p[0] << 16 | p[1]);
			const int32_t yint = (int32_t)((uint32_t)p[2] << 16 | p[3]);
			const double ang = atan2((double)yint, (double)xint);
			result = (uint16_t)(int16_t)(ang * 32768. / 3.14159265358979323846);
		}
		break;
	case OP_TMATRIXMULT: case OP_MATRIXMULT:
		if (a->param_index >= 9 + 6) {
			const int32_t v0 = (int32_t)((uint32_t)p[9] << 16 | p[10]);
			const int32_t v1 = (int32_t)((uint32_t)p[11] << 16 | p[12]);
			const int32_t v2 = (int32_t)((uint32_t)p[13] << 16 | p[14]);
			const int k = a->result_index / 2;
			if (k < 3) {
				const int t = command == OP_TMATRIXMULT;
				result64 = (int64_t)v0 * (int16_t)p[t ? k : 3 * k] + (int64_t)v1 * (int16_t)p[t ? 3 + k : 3 * k + 1] +
				           (int64_t)v2 * (int16_t)p[t ? 6 + k : 3 * k + 2];
			}
			result64 >>= 14;
			result = (a->result_index & 1) ? (uint16_t)(result64 & 0xffff) : (uint16_t)((result64 >> 16) & 0xffff);
			a->result_index++;
		}
		break;
	case OP_YORIGIN:
		if (a->param_index >= 1)
			a->yorigin = p[a->param_index - 1];
		break;
	case OP_TRANSFORM:
		if (a->param_index >= 2) {
			element = (int16_t)p[0];
			if (a->param_index == 2) {
				result64 = (element * (int16_t)p[1]) >> 8;
				result64 -= 1;
				if (result64 > 0x3fff) result64 = 0;
			} else if (a->param_index == 3) {
				result64 = (element * (int16_t)p[2]) >> 15;
				result64 += 0xa8;
			} else if (a->param_index == 4) {
				result64 = (int16_t)((element * (int16_t)p[3]) >> 10);
				result64 = (int16_t)a->yorigin - result64 - (result64 << 1);
			}
			result = (uint16_t)(result64 & 0xffff);
		}
		break;
	case OP_INITBANKS: a->last_bank = 0; break;
	case OP_SETBANK: {
		static const uint8_t banklist[] = { 1,4,0,4,4,3,4,2, 4,4,4,4,4,4,4,4, 3,3,4,4,1,1,0,0, 4,4,4,4,2,2,4,4, 4,4 };
		static const uint16_t bankaddr[][8] = {
			{ 0x77c0,0x77ce,0x77c2,0x77cc,0x77c4,0x77ca,0x77c6,0x77c8 },
			{ 0x77d0,0x77de,0x77d2,0x77dc,0x77d4,0x77da,0x77d6,0x77d8 },
			{ 0x77e0,0x77ee,0x77e2,0x77ec,0x77e4,0x77ea,0x77e6,0x77e8 },
			{ 0x77f0,0x77fe,0x77f2,0x77fc,0x77f4,0x77fa,0x77f6,0x77f8 },
			{ 0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000,0x0000 },
		};
		if (a->param_index >= 1) {
			if (a->param_index < sizeof(banklist) && p[0] < sizeof(banklist) && banklist[p[0]] < 4)
				a->last_bank = banklist[p[0]];
			result = bankaddr[a->last_bank][(a->result_index < 8) ? a->result_index : 7];
			a->result_index++;
		}
		break;
	}
	case OP_VERIFYBANK: {
		static const uint16_t bankverify[] = { 0x0eb2, 0x1000, 0x171b, 0x3d28 };
		result = bankverify[a->last_bank & 3];
		break;
	}
	default: break;   // (unknown: bogus data)
	}
	return result;
}

uint16_t asic65_io_r(asic65_t *a)
{
	if (a->type == ASIC65_ROMBASED)   // TFULL, 68FULL, XFLG, the jumper
		return (uint16_t)((a->tfull << 15) | (a->f68full << 14) | (a->xflg << 13));
	return 0x4000;   // (always ready to accept data and to send)
}

void asic65_run(asic65_t *a, int main_clocks, uint32_t main_hz)
{
	if (a->type != ASIC65_ROMBASED)
		return;
	a->dsp_debt += (int64_t)main_clocks * DSP_CLOCK;
	const int64_t cyc = a->dsp_debt / main_hz;
	if (cyc <= 0)
		return;
	if (a->cpu_reset) {   // (held in reset: its time passes)
		a->dsp_debt -= cyc * main_hz;
		return;
	}
	const int ran = tms320c1x_execute(&a->cpu, (int)cyc);
	a->dsp_debt -= (int64_t)ran * main_hz;
}

int asic65_state(asic65_t *a, void *ctx, int load)
{
	(void)load;
	int rc = rbx_state_io(ctx, "asic65", a, (uint32_t)ASIC65_STATE_SIZE);
	if (a->type == ASIC65_ROMBASED)
		rc |= rbx_state_io(ctx, "asic65_cpu", &a->cpu, TMS320C1X_STATE_SIZE);
	return rc;
}
