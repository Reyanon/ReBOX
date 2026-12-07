/*  Cinematronics CPU (CCPU), ported to C from MAME 0.289 src/devices/cpu/ccpu/ccpu.cpp (BSD-3-Clause,
    copyright-holders: Aaron Giles; thanks to Zonn Moore for his documentation). See ccpu.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "ccpu.h"

#include <string.h>

#define READOP(a)        (c->prog[(a) & 0x7fff])
#define RDMEM(a)         (c->ram[(a) & 0xff])
#define WRMEM(a, v)      (c->ram[(a) & 0xff] = (uint16_t)(v))

#define SET_A0           do { c->a0flag = c->A; } while (0)
#define SET_CMP_VAL(x)   do { c->cmpacc = *acc; c->cmpval = (uint16_t)((x) & 0xfff); } while (0)
#define SET_NC(a)        do { c->ncflag = (uint16_t)~(a); } while (0)
#define SET_MI(a)        do { c->nextnextmiflag = (uint16_t)(a); } while (0)

#define TEST_A0          (c->a0flag & 1)
#define TEST_NC          ((c->ncflag >> 12) & 1)
#define TEST_MI          ((c->miflag >> 11) & 1)
#define TEST_LT          (c->cmpval < c->cmpacc)
#define TEST_EQ          (c->cmpval == c->cmpacc)
#define TEST_DR          (c->drflag != 0)

#define NEXT_ACC_A       do { SET_MI(*acc); acc = &c->A; } while (0)
#define NEXT_ACC_B       do { SET_MI(*acc); acc = (acc == &c->A) ? &c->B : &c->A; } while (0)

#define CYCLES(x)        do { c->icount -= (x); } while (0)

#define ASR(x)           (((x) >> 1) | ((x) & 0x800))

#define STANDARD_ACC_OP(resexp, cmpv) \
	do { \
		uint16_t result = (uint16_t)(resexp); \
		SET_A0; \
		SET_CMP_VAL(cmpv); \
		SET_NC(result); \
		*acc = result & 0xfff; \
	} while (0)

#define JUMP_IF(cond) do { if (cond) { c->PC = (uint16_t)(((c->PC - 1) & 0xf000) + c->J); CYCLES(2); } } while (0)

static inline int16_t sext12(uint16_t v) { return (int16_t)((int16_t)(v << 4) >> 4); }

uint8_t ccpu_read_jmi(const ccpu_t *c)
{
	return (uint8_t)TEST_MI;
}

void ccpu_reset(ccpu_t *c)
{
	c->PC = 0;
	c->A = c->B = 0;
	c->I = 0;
	c->J = 0;
	c->P = 0;
	c->X = c->Y = 0;
	c->T = 0;
	c->accb = 0;
	c->a0flag = 0;
	c->ncflag = 0;
	c->cmpacc = 0;
	c->cmpval = 1;
	c->miflag = c->nextmiflag = c->nextnextmiflag = 0;
	c->drflag = 0;
	c->waiting = 0;
	c->watchdog = 0;
}

void ccpu_wdt_trigger(ccpu_t *c)
{
	c->waiting = 0;
	c->watchdog++;
	if (c->watchdog >= 3)
		ccpu_reset(c);
}

int ccpu_run(ccpu_t *c, int cycles)
{
	c->icount = cycles;
	c->stop = 0;
	if (c->waiting) {
		c->icount = 0;
		return cycles;
	}
	uint16_t *acc = c->accb ? &c->B : &c->A;
	do {
		uint16_t tempval;

		// update the delayed MI flag
		c->miflag = c->nextmiflag;
		c->nextmiflag = c->nextnextmiflag;

		// fetch the opcode
		const uint8_t opcode = READOP(c->PC);
		if (opcode == 0x51 || opcode == 0x59) {
			c->accb = acc == &c->B;
			c->extinput = c->ext_r ? c->ext_r(c->user) : (uint8_t)TEST_MI;
		}
		c->PC++;

		switch (opcode) {
		case 0x00: case 0x01: case 0x02: case 0x03: case 0x04: case 0x05: case 0x06: case 0x07:
		case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c: case 0x0d: case 0x0e: case 0x0f:   // LDAI
			tempval = (uint16_t)((opcode & 0x0f) << 8);
			STANDARD_ACC_OP(tempval, tempval);
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0x10: case 0x11: case 0x12: case 0x13: case 0x14: case 0x15: case 0x16: case 0x17:
		case 0x18: case 0x19: case 0x1a: case 0x1b: case 0x1c: case 0x1d: case 0x1e: case 0x1f:   // INP
			c->accb = acc == &c->B;
			if (acc == &c->A)
				tempval = c->io_r(c->user, opcode & 0x0f) & 1;
			else
				tempval = c->io_r(c->user, 16 + (opcode & 0x07)) & 1;
			STANDARD_ACC_OP(tempval, tempval);
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0x20:   // A8I
			tempval = READOP(c->PC);
			c->PC++;
			STANDARD_ACC_OP(*acc + tempval, tempval);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0x21: case 0x22: case 0x23: case 0x24: case 0x25: case 0x26: case 0x27:
		case 0x28: case 0x29: case 0x2a: case 0x2b: case 0x2c: case 0x2d: case 0x2e: case 0x2f:   // A4I
			tempval = opcode & 0x0f;
			STANDARD_ACC_OP(*acc + tempval, tempval);
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0x30:   // S8I
			tempval = READOP(c->PC);
			c->PC++;
			STANDARD_ACC_OP(*acc + (tempval ^ 0xfff) + 1, tempval);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0x31: case 0x32: case 0x33: case 0x34: case 0x35: case 0x36: case 0x37:
		case 0x38: case 0x39: case 0x3a: case 0x3b: case 0x3c: case 0x3d: case 0x3e: case 0x3f:   // S4I
			tempval = opcode & 0x0f;
			STANDARD_ACC_OP(*acc + (tempval ^ 0xfff) + 1, tempval);
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
		case 0x48: case 0x49: case 0x4a: case 0x4b: case 0x4c: case 0x4d: case 0x4e: case 0x4f:   // LPAI
			tempval = READOP(c->PC);
			c->PC++;
			c->J = (uint16_t)((opcode & 0x0f) + (tempval & 0xf0) + ((tempval & 0x0f) << 8));
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0x50:   // T4K
			c->PC = (uint16_t)((c->P << 12) + c->J);
			NEXT_ACC_B; CYCLES(4);
			break;
		case 0x51: JUMP_IF(c->extinput); NEXT_ACC_B; CYCLES(2); break;   // JMIB/JEHB
		case 0x52: JUMP_IF(TEST_DR); NEXT_ACC_B; CYCLES(2); break;       // JVNB
		case 0x53: JUMP_IF(TEST_LT); NEXT_ACC_B; CYCLES(2); break;       // JLTB
		case 0x54: JUMP_IF(TEST_EQ); NEXT_ACC_B; CYCLES(2); break;       // JEQB
		case 0x55: JUMP_IF(TEST_NC); NEXT_ACC_B; CYCLES(2); break;       // JCZB
		case 0x56: JUMP_IF(TEST_A0); NEXT_ACC_B; CYCLES(2); break;       // JOSB
		case 0x57: NEXT_ACC_B; CYCLES(2); break;                         // SSA
		case 0x58:   // JMP
			c->PC = (uint16_t)(((c->PC - 1) & 0xf000) + c->J);
			NEXT_ACC_A; CYCLES(4);
			break;
		case 0x59: JUMP_IF(c->extinput); NEXT_ACC_A; CYCLES(2); break;   // JMI/JEH
		case 0x5a: JUMP_IF(TEST_DR); NEXT_ACC_A; CYCLES(2); break;       // JVN
		case 0x5b: JUMP_IF(TEST_LT); NEXT_ACC_A; CYCLES(2); break;       // JLT
		case 0x5c: JUMP_IF(TEST_EQ); NEXT_ACC_A; CYCLES(2); break;       // JEQ
		case 0x5d: JUMP_IF(TEST_NC); NEXT_ACC_A; CYCLES(2); break;       // JCZ
		case 0x5e: JUMP_IF(TEST_A0); NEXT_ACC_A; CYCLES(2); break;       // JOS
		case 0x5f: NEXT_ACC_A; CYCLES(2); break;                         // NOP

		case 0x60: case 0x61: case 0x62: case 0x63: case 0x64: case 0x65: case 0x66: case 0x67:
		case 0x68: case 0x69: case 0x6a: case 0x6b: case 0x6c: case 0x6d: case 0x6e: case 0x6f:   // ADD
			c->I = (uint8_t)((c->P << 4) + (opcode & 0x0f));
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(*acc + tempval, tempval);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0x70: case 0x71: case 0x72: case 0x73: case 0x74: case 0x75: case 0x76: case 0x77:
		case 0x78: case 0x79: case 0x7a: case 0x7b: case 0x7c: case 0x7d: case 0x7e: case 0x7f:   // SUB
			c->I = (uint8_t)((c->P << 4) + (opcode & 0x0f));
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(*acc + (tempval ^ 0xfff) + 1, tempval);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0x80: case 0x81: case 0x82: case 0x83: case 0x84: case 0x85: case 0x86: case 0x87:
		case 0x88: case 0x89: case 0x8a: case 0x8b: case 0x8c: case 0x8d: case 0x8e: case 0x8f:   // SETP
			c->P = opcode & 0x0f;
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97:
		case 0x98: case 0x99: case 0x9a: case 0x9b: case 0x9c: case 0x9d: case 0x9e: case 0x9f:   // OUT
			if (acc == &c->A) {
				c->accb = 0;
				c->io_w(c->user, opcode & 0x07, ~*acc & 1);
			}
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xa0: case 0xa1: case 0xa2: case 0xa3: case 0xa4: case 0xa5: case 0xa6: case 0xa7:
		case 0xa8: case 0xa9: case 0xaa: case 0xab: case 0xac: case 0xad: case 0xae: case 0xaf:   // LDA
			c->I = (uint8_t)((c->P << 4) + (opcode & 0x0f));
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(tempval, tempval);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xb0: case 0xb1: case 0xb2: case 0xb3: case 0xb4: case 0xb5: case 0xb6: case 0xb7:
		case 0xb8: case 0xb9: case 0xba: case 0xbb: case 0xbc: case 0xbd: case 0xbe: case 0xbf:   // TST
			c->I = (uint8_t)((c->P << 4) + (opcode & 0x0f));
			tempval = RDMEM(c->I);
			{
				const uint16_t result = (uint16_t)(*acc + (tempval ^ 0xfff) + 1);
				SET_A0;
				SET_CMP_VAL(tempval);
				SET_NC(result);
				SET_MI(result);
			}
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xc0: case 0xc1: case 0xc2: case 0xc3: case 0xc4: case 0xc5: case 0xc6: case 0xc7:
		case 0xc8: case 0xc9: case 0xca: case 0xcb: case 0xcc: case 0xcd: case 0xce: case 0xcf:   // WS
			c->I = (uint8_t)((c->P << 4) + (opcode & 0x0f));
			c->I = (uint8_t)(RDMEM(c->I) & 0xff);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xd0: case 0xd1: case 0xd2: case 0xd3: case 0xd4: case 0xd5: case 0xd6: case 0xd7:
		case 0xd8: case 0xd9: case 0xda: case 0xdb: case 0xdc: case 0xdd: case 0xde: case 0xdf:   // STA
			c->I = (uint8_t)((c->P << 4) + (opcode & 0x0f));
			WRMEM(c->I, *acc);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xe0: {   // DV
			int16_t stopX = sext12(c->A);
			int16_t stopY = sext12(c->B);
			stopX = (int16_t)(((int16_t)(stopX - c->X) >> c->T) + c->X);
			stopY = (int16_t)(((int16_t)(stopY - c->Y) >> c->T) + c->Y);
			c->accb = acc == &c->B;
			c->vec(c->user, (int16_t)c->X, (int16_t)c->Y, stopX, stopY, (uint8_t)c->T);
			// (MAME's hack to make QB3 display semi-correctly during explosions)
			c->A = c->X & 0xfff;
			c->B = c->Y & 0xfff;
			NEXT_ACC_A; CYCLES(1);
			break;
		}

		case 0xe1:   // LPAP
			c->J = RDMEM(c->I);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xf1:   // WSP
			c->I = (uint8_t)(RDMEM(c->I) & 0xff);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xe2: case 0xf2:   // LKP
			tempval = READOP(((c->PC - 1) & 0xf000) + *acc);
			STANDARD_ACC_OP(tempval, tempval);
			NEXT_ACC_A; CYCLES(7);
			c->PC++;
			break;

		case 0xe3: case 0xf3:   // MUL
			tempval = RDMEM(c->I);
			SET_A0;
			c->cmpval = tempval & 0xfff;
			if (acc == &c->A) {
				if (c->A & 1) {
					c->cmpacc = c->B;
					c->A = (uint16_t)((c->A >> 1) | ((c->B << 11) & 0x800));
					c->B = (uint16_t)ASR(c->B);
					const uint16_t result = (uint16_t)(c->B + tempval);
					SET_NC(result);
					SET_MI(result);
					c->B = result & 0xfff;
				} else {
					c->cmpacc = c->A;
					const uint16_t result = (uint16_t)(c->A + tempval);
					c->A = (uint16_t)((c->A >> 1) | ((c->B << 11) & 0x800));
					c->B = (uint16_t)ASR(c->B);
					SET_NC(result);
					SET_MI(result);
				}
			} else {
				c->cmpacc = c->B;
				c->B = (uint16_t)ASR(c->B);
				const uint16_t result = (uint16_t)(c->B + tempval);
				SET_NC(result);
				SET_MI(result);
				if (c->A & 1)
					c->B = result & 0xfff;
			}
			NEXT_ACC_A; CYCLES(2);
			break;

		case 0xe4: case 0xf4:   // NV
			c->T = 0;
			while (((c->A & 0xa00) == 0x000 || (c->A & 0xa00) == 0xa00) &&
			       ((c->B & 0xa00) == 0x000 || (c->B & 0xa00) == 0xa00) && c->T < 16) {
				c->A = (c->A << 1) & 0xfff;
				c->B = (c->B << 1) & 0xfff;
				c->T++;
				CYCLES(1);
			}
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xe5: case 0xf5:   // FRM
			c->waiting = 1;
			NEXT_ACC_A;
			c->icount = -1;
			// (some games repeat the FRM opcode twice; it does not cause a second wait)
			if (READOP(c->PC) == opcode)
				c->PC++;
			break;

		case 0xe6: case 0xf6:   // STAP
			WRMEM(c->I, *acc);
			NEXT_ACC_A; CYCLES(2);
			break;

		case 0xf7:   // CST
			c->watchdog = 0;
			// fall through
		case 0xe7:   // ADDP
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(*acc + tempval, tempval);
			NEXT_ACC_A; CYCLES(2);
			break;

		case 0xe8: case 0xf8:   // SUBP
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(*acc + (tempval ^ 0xfff) + 1, tempval);
			NEXT_ACC_A; CYCLES(3);
			break;

		case 0xe9: case 0xf9:   // ANDP
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(*acc & tempval, tempval);
			NEXT_ACC_A; CYCLES(2);
			break;

		case 0xea: case 0xfa:   // LDAP
			tempval = RDMEM(c->I);
			STANDARD_ACC_OP(tempval, tempval);
			NEXT_ACC_A; CYCLES(2);
			break;

		case 0xeb: case 0xfb:   // SHR
			tempval = (uint16_t)((acc == &c->A) ? (c->A >> 1) : ASR(c->B));
			tempval |= (*acc + (0xb0b | (opcode & 0xf0))) & 0x1000;
			STANDARD_ACC_OP(tempval, 0xb0b | (opcode & 0xf0));
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xec: case 0xfc:   // SHL
			tempval = (uint16_t)((*acc << 1) & 0xfff);
			tempval |= (*acc + (0xc0c | (opcode & 0xf0))) & 0x1000;
			STANDARD_ACC_OP(tempval, 0xc0c | (opcode & 0xf0));
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xed: case 0xfd:   // ASR
			tempval = (uint16_t)ASR(*acc);
			STANDARD_ACC_OP(tempval, 0xd0d | (opcode & 0xf0));
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xee: case 0xfe:   // SHRB
			if (acc == &c->A) {
				tempval = (uint16_t)((c->A >> 1) | ((c->B << 11) & 0x800));
				c->B = (uint16_t)ASR(c->B);
			} else
				tempval = (uint16_t)ASR(c->B);
			tempval |= (*acc + (0xe0e | (opcode & 0xf0))) & 0x1000;
			STANDARD_ACC_OP(tempval, 0xe0e | (opcode & 0xf0));
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xef: case 0xff:   // SHLB
			if (acc == &c->A) {
				tempval = (uint16_t)((c->A << 1) & 0xfff);
				c->B = (c->B << 1) & 0xfff;
			} else
				tempval = (uint16_t)((c->B << 1) & 0xfff);
			tempval |= (*acc + (0xf0f | (opcode & 0xf0))) & 0x1000;
			STANDARD_ACC_OP(tempval, 0xf0f | (opcode & 0xf0));
			NEXT_ACC_A; CYCLES(1);
			break;

		case 0xf0:   // IV
			c->X = (uint16_t)sext12(c->A);
			c->Y = (uint16_t)sext12(c->B);
			NEXT_ACC_A; CYCLES(1);
			break;
		}
	} while (c->icount > 0 && !c->stop);
	c->accb = acc == &c->B;
	return cycles - c->icount;
}
