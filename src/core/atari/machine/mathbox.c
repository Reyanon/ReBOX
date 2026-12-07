/*  Atari Math Box (mathbox.h), ported from MAME 0.289 src/mame/atari/mathbox.cpp (BSD-3-Clause,
    copyright-holders: Eric Smith).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "mathbox.h"

#include <string.h>

#define REG0 m->reg[0x00]
#define REG1 m->reg[0x01]
#define REG2 m->reg[0x02]
#define REG3 m->reg[0x03]
#define REG4 m->reg[0x04]
#define REG5 m->reg[0x05]
#define REG6 m->reg[0x06]
#define REG7 m->reg[0x07]
#define REG8 m->reg[0x08]
#define REG9 m->reg[0x09]
#define REGa m->reg[0x0a]
#define REGb m->reg[0x0b]
#define REGc m->reg[0x0c]
#define REGd m->reg[0x0d]
#define REGe m->reg[0x0e]
#define REGf m->reg[0x0f]
#define S16(x) ((int16_t)(x))

void mathbox_reset(mathbox_t *m)
{
	m->result = 0;
	memset(m->reg, 0, sizeof(m->reg));
}

void mathbox_go_w(mathbox_t *m, int offset, uint8_t data)
{
	int32_t mb_temp;   // temp 32-bit multiply results
	int16_t mb_q;      // temp used in division
	int msb;

	switch (offset) {
	case 0x00: m->result = REG0 = S16((REG0 & 0xff00) | data); break;
	case 0x01: m->result = REG0 = S16((REG0 & 0x00ff) | (data << 8)); break;
	case 0x02: m->result = REG1 = S16((REG1 & 0xff00) | data); break;
	case 0x03: m->result = REG1 = S16((REG1 & 0x00ff) | (data << 8)); break;
	case 0x04: m->result = REG2 = S16((REG2 & 0xff00) | data); break;
	case 0x05: m->result = REG2 = S16((REG2 & 0x00ff) | (data << 8)); break;
	case 0x06: m->result = REG3 = S16((REG3 & 0xff00) | data); break;
	case 0x07: m->result = REG3 = S16((REG3 & 0x00ff) | (data << 8)); break;
	case 0x08: m->result = REG4 = S16((REG4 & 0xff00) | data); break;
	case 0x09: m->result = REG4 = S16((REG4 & 0x00ff) | (data << 8)); break;
	case 0x0a: m->result = REG5 = S16((REG5 & 0xff00) | data); break;
	// (no function loads the low part of REG5 without a computation)
	case 0x0c: m->result = REG6 = data; break;
	// (no function loads the high part of REG6)
	case 0x15: m->result = REG7 = S16((REG7 & 0xff00) | data); break;
	case 0x16: m->result = REG7 = S16((REG7 & 0x00ff) | (data << 8)); break;
	case 0x1a: m->result = REG8 = S16((REG8 & 0xff00) | data); break;
	case 0x1b: m->result = REG8 = S16((REG8 & 0x00ff) | (data << 8)); break;
	case 0x0d: m->result = REGa = S16((REGa & 0xff00) | data); break;
	case 0x0e: m->result = REGa = S16((REGa & 0x00ff) | (data << 8)); break;
	case 0x0f: m->result = REGb = S16((REGb & 0xff00) | data); break;
	case 0x10: m->result = REGb = S16((REGb & 0x00ff) | (data << 8)); break;
	case 0x17: m->result = REG7; break;
	case 0x19: m->result = REG8; break;
	case 0x18: m->result = REG9; break;

	case 0x0b:
		REG5 = S16((REG5 & 0x00ff) | (data << 8));
		REGf = S16(0xffff);
		REG4 = S16(REG4 - REG2);
		REG5 = S16(REG5 - REG3);
	step_048:
		mb_temp = (int32_t)REG0 * (int32_t)REG4;
		REGc = S16(mb_temp >> 16);
		REGe = S16(mb_temp & 0xffff);
		mb_temp = (int32_t)(-REG1) * (int32_t)REG5;
		REG7 = S16(mb_temp >> 16);
		mb_q = S16(mb_temp & 0xffff);
		REG7 = S16(REG7 + REGc);
		// rounding
		REGe = S16((REGe >> 1) & 0x7fff);
		REGc = S16((mb_q >> 1) & 0x7fff);
		mb_q = S16(REGc + REGe);
		if (mb_q < 0)
			REG7++;
		m->result = REG7;
		if (REGf < 0)
			break;
		REG7 = S16(REG7 + REG2);
		// fall into command 12
		/* fallthrough */
	case 0x12:
		mb_temp = (int32_t)REG1 * (int32_t)REG4;
		REGc = S16(mb_temp >> 16);
		REG9 = S16(mb_temp & 0xffff);
		mb_temp = (int32_t)REG0 * (int32_t)REG5;
		REG8 = S16(mb_temp >> 16);
		mb_q = S16(mb_temp & 0xffff);
		REG8 = S16(REG8 + REGc);
		// rounding
		REG9 = S16((REG9 >> 1) & 0x7fff);
		REGc = S16((mb_q >> 1) & 0x7fff);
		REG9 = S16(REG9 + REGc);
		if (REG9 < 0)
			REG8++;
		REG9 = S16(REG9 << 1);
		m->result = REG8;
		if (REGf < 0)
			break;
		REG8 = S16(REG8 + REG3);
		REG9 = S16(REG9 & 0xff00);
		// fall into command 13
		/* fallthrough */
	case 0x13:
		REGc = REG9;
		mb_q = REG8;
		goto step_0bf;

	case 0x14:
		REGc = REGa;
		mb_q = REGb;
	step_0bf:
		REGe = S16(REG7 ^ mb_q);   // (the sign of the result)
		REGd = mb_q;
		if (mb_q >= 0)
			mb_q = REGc;
		else {
			REGd = S16(-mb_q - 1);
			mb_q = S16(-REGc - 1);
			if ((mb_q < 0) && (S16(mb_q + 1) < 0))
				REGd++;
			mb_q++;
		}
		// step 0c9: REGc = abs(REG7)
		if (REG7 >= 0)
			REGc = REG7;
		else
			REGc = S16(-REG7);
		REGf = REG6;   // (the step counter)
		do {
			REGd = S16(REGd - REGc);
			msb = (mb_q & 0x8000) != 0;
			mb_q = S16(mb_q << 1);
			if (REGd >= 0)
				mb_q++;
			else
				REGd = S16(REGd + REGc);
			REGd = S16(REGd << 1);
			REGd = S16(REGd + msb);
		} while (--REGf >= 0);
		if (REGe >= 0)
			m->result = mb_q;
		else
			m->result = S16(-mb_q);
		break;

	case 0x11:
		REG5 = S16((REG5 & 0x00ff) | (data << 8));
		REGf = 0x0000;   // (everything in one step)
		goto step_048;

	case 0x1c:   // (a window test?)
		REG5 = S16((REG5 & 0x00ff) | (data << 8));
		do {
			REGe = S16((REG4 + REG7) >> 1);
			REGf = S16((REG5 + REG8) >> 1);
			if ((REGb < REGe) && (REGf < REGe) && ((REGe + REGf) >= 0)) {
				REG7 = REGe;
				REG8 = REGf;
			} else {
				REG4 = REGe;
				REG5 = REGf;
			}
		} while (--REG6 >= 0);
		m->result = REG8;
		break;

	case 0x1d:
		REG3 = S16((REG3 & 0x00ff) | (data << 8));
		REG2 = S16(REG2 - REG0);
		if (REG2 < 0)
			REG2 = S16(-REG2);
		REG3 = S16(REG3 - REG1);
		if (REG3 < 0)
			REG3 = S16(-REG3);
		// fall into command 1e
		/* fallthrough */
	case 0x1e:
		// result = max(REG2, REG3) + 3/8 * min(REG2, REG3)
		if (REG3 >= REG2) {
			REGc = REG2;
			REGd = REG3;
		} else {
			REGd = REG2;
			REGc = REG3;
		}
		REGc = S16(REGc >> 2);
		REGd = S16(REGd + REGc);
		REGc = S16(REGc >> 1);
		m->result = REGd = S16(REGc + REGd);
		break;

	case 0x1f:   // (MAME: not emulated, logged)
		break;
	}
}
