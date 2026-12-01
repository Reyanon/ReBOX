/*  Fujitsu MB88xx series 4-bit MCUs, ported to C99 from MAME src/devices/cpu/mb88xx/mb88xx.cpp
    (license: BSD-3-Clause, copyright-holders: Ernesto Corvi; "Written by Ernesto Corvi").
    This file is part of ReBOX. GPL-2.0-or-later.

    Differences in mechanism only (not in behaviour):
    - the serial emu_timer (clock / 6 Hz = one tick per cycle) is stepped in cycles: the ticks of an instruction
      run before the next instruction and at the end of mb88_execute (MAME fires them between timeslices);
    - pio_enable with serial bits 5-4 = 1 or 3 is a fatalerror in MAME; here the serial timer is left as it was.
*/
#include "mb88xx.h"
#include <string.h>

#define SERIAL_DISABLE_THRESH   1000    // at this value, we give up driving the serial port
#define TIMER_PRESCALE          32      // MAME: guess

#define INT_CAUSE_SERIAL        0x01
#define INT_CAUSE_TIMER         0x02
#define INT_CAUSE_EXTERNAL      0x04

#define TEST_ST()           (c->st & 1)
#define TEST_ZF()           (c->zf & 1)
#define TEST_CF()           (c->cf & 1)

#define UPDATE_ST_C(v)      c->st = ((v) & 0x10) ? 0 : 1
#define UPDATE_ST_Z(v)      c->st = ((v) == 0) ? 0 : 1
#define UPDATE_CF(v)        c->cf = (((v) & 0x10) == 0) ? 0 : 1
#define UPDATE_ZF(v)        c->zf = ((v) != 0) ? 0 : 1

#define GETPC()             (((int)c->PA << 6) + c->PC)
#define GETEA()             ((c->X << 4) + c->Y)

#define INCPC()             do { c->PC++; if (c->PC >= 0x40) { c->PC = 0; c->PA++; } } while (0)

static inline uint8_t readop(const mb88 *c, int a)
{
	a &= c->prog_mask;
	return (c->rom && (uint32_t)a < c->rom_size) ? c->rom[a] : 0;
}

#define READOP(a)       readop(c, (a))
#define RDMEM(a)        (c->ram[(a) & c->data_mask] & 0x0f)
#define WRMEM(a, v)     (c->ram[(a) & c->data_mask] = (uint8_t)((v) & 0x0f))

static inline uint8_t read_r(mb88 *c, int port) { return c->read_r ? c->read_r(c->userdata, port) : 0; }
static inline void write_r(mb88 *c, int port, uint8_t v) { if (c->write_r) c->write_r(c->userdata, port, v); }

static void serial_tick(mb88 *c)
{
	c->SBcount++;

	// if we get too many interrupts with no servicing, disable the timer until somebody does something
	if (c->SBcount >= SERIAL_DISABLE_THRESH)
	{
		c->serial_on = 0;
		c->serial_due = 0;
	}

	// only read if not full; this is needed by the Namco 52xx to ensure that
	// the program can write to S and recover the value even if serial is enabled
	if (!c->sf)
	{
		int si = c->read_si ? c->read_si(c->userdata) : 0;
		c->SB = (uint8_t)((c->SB >> 1) | (si ? 8 : 0));

		if (c->SBcount >= 4)
		{
			c->sf = 1;
			c->pending_irq |= INT_CAUSE_SERIAL;
		}
	}
}

static inline void serial_run(mb88 *c)
{
	while (c->serial_on && c->serial_due > 0)
	{
		c->serial_due--;
		serial_tick(c);
	}
}

static void serial_start(mb88 *c)
{
	c->serial_on = 1;
	c->serial_due = 0;
}

static void write_pla(mb88 *c, uint8_t index)
{
	uint8_t mask = 0xff;

	if (c->pla_bits == 8)
	{
		const uint8_t shift = (index & 0x10) ? 4 : 0;
		mask = (uint8_t)(0xf << shift);
		c->o_output = (uint8_t)((c->o_output & ~mask) | ((index << shift) & mask));
	}
	else
	{
		// if the driver hasn't supplied PLA data, just output the index
		if (c->pla_data)
			c->o_output = c->pla_data[index];
		else
			c->o_output = index;
	}

	if (c->write_o)
		c->write_o(c->userdata, c->o_output, mask);
}

static void increment_timer(mb88 *c)
{
	c->TL = (c->TL + 1) & 0x0f;
	if (c->TL == 0)
	{
		c->TH = (c->TH + 1) & 0x0f;
		if (c->TH == 0)
		{
			c->vf = 1;
			c->pending_irq |= INT_CAUSE_TIMER;
		}
	}
}

void mb88_set_input(mb88 *c, int line, int state)
{
	state = state ? 1 : 0;

	switch (line)
	{
		case MB88_IRQ_LINE:
			// On rising edge trigger interrupt.
			// Note this is a logical level, the actual pin is high-to-low voltage triggered.
			if (!c->iflag && state && (c->pio & INT_CAUSE_EXTERNAL))
				c->pending_irq |= INT_CAUSE_EXTERNAL;

			c->iflag = (uint8_t)state;
			break;

		case MB88_TC_LINE:
			// on a falling clock, increment the timer, but only if enabled
			if (c->ctr && !state && (c->pio & 0x40))
				increment_timer(c);

			c->ctr = (uint8_t)state;
			break;

		default:
			break;
	}
}

void mb88_set_irq(mb88 *c, int state) { mb88_set_input(c, MB88_IRQ_LINE, state); }
void mb88_set_tc(mb88 *c, int state) { mb88_set_input(c, MB88_TC_LINE, state); }

static void pio_enable(mb88 *c, uint8_t newpio)
{
	// if the serial state has changed, configure the timer
	if ((c->pio ^ newpio) & 0x30)
	{
		if ((newpio & 0x30) == 0)
		{
			c->serial_on = 0;
			c->serial_due = 0;
		}
		else if ((newpio & 0x30) == 0x20)
			serial_start(c);
		// else: MAME fatalerror (unsupported serial mode)
	}

	c->pio = newpio;
}

static void burn_cycles(mb88 *c, int cycles)
{
	c->icount -= cycles;
	if (c->serial_on)
		c->serial_due += cycles;

	// internal clock enable
	if (c->pio & 0x80)
	{
		c->TP = (uint8_t)(c->TP + cycles);
		while (c->TP >= TIMER_PRESCALE)
		{
			c->TP -= TIMER_PRESCALE;
			increment_timer(c);
		}
	}

	// process pending interrupts
	if (!c->in_irq && (c->pending_irq & c->pio))
	{
		uint16_t intpc;
		c->in_irq = 1;
		intpc = (uint16_t)GETPC();

		c->SP[c->SI] = intpc;
		c->SP[c->SI] |= (uint16_t)(TEST_CF() << 15);
		c->SP[c->SI] |= (uint16_t)(TEST_ZF() << 14);
		c->SP[c->SI] |= (uint16_t)(TEST_ST() << 13);
		c->SI = (c->SI + 1) & 3;

		// the datasheet doesn't mention interrupt vectors but the Arabian MCU program expects the following
		if (c->pending_irq & c->pio & INT_CAUSE_EXTERNAL)
		{
			if (c->irq_ack) c->irq_ack(c->userdata, 0);
			c->PC = 0x02;
		}
		else if (c->pending_irq & c->pio & INT_CAUSE_TIMER)
		{
			if (c->irq_ack) c->irq_ack(c->userdata, 1);
			c->PC = 0x04;
		}
		else if (c->pending_irq & c->pio & INT_CAUSE_SERIAL)
		{
			if (c->irq_ack) c->irq_ack(c->userdata, 2);
			c->PC = 0x06;
		}

		c->PA = 0x00;
		c->st = 1;
		c->pending_irq = 0;

		burn_cycles(c, 3); // ?
	}
}

int mb88_execute(mb88 *c, int cycles)
{
	c->icount = cycles;

	while (c->icount > 0)
	{
		uint8_t opcode, arg, oc;

		serial_run(c);

		// fetch the opcode
		opcode = READOP(GETPC());

		// increment the PC
		INCPC();

		// start with instruction doing 1 cycle
		oc = 1;

		switch (opcode)
		{
			case 0x00: // nop ZCS:...
				c->st = 1;
				break;

			case 0x01: // outO ZCS:...
				write_pla(c, (uint8_t)(TEST_CF() << 4 | c->A));
				c->st = 1;
				break;

			case 0x02: // outP ZCS:...
				if (c->write_p) c->write_p(c->userdata, c->A);
				c->st = 1;
				break;

			case 0x03: // outR ZCS:...
				arg = c->Y;
				write_r(c, arg & 3, c->A);
				c->st = 1;
				break;

			case 0x04: // tay ZCS:...
				c->Y = c->A;
				c->st = 1;
				break;

			case 0x05: // tath ZCS:...
				c->TH = c->A;
				c->st = 1;
				break;

			case 0x06: // tatl ZCS:...
				c->TL = c->A;
				c->st = 1;
				break;

			case 0x07: // tas ZCS:...
				c->SB = c->A;
				c->st = 1;
				break;

			case 0x08: // icy ZCS:x.x
				c->Y++;
				UPDATE_ST_C(c->Y);
				c->Y &= 0x0f;
				UPDATE_ZF(c->Y);
				break;

			case 0x09: // icm ZCS:x.x
				arg = RDMEM(GETEA());
				arg++;
				UPDATE_ST_C(arg);
				arg &= 0x0f;
				UPDATE_ZF(arg);
				WRMEM(GETEA(), arg);
				break;

			case 0x0a: // stic ZCS:x.x
				WRMEM(GETEA(), c->A);
				c->Y++;
				UPDATE_ST_C(c->Y);
				c->Y &= 0x0f;
				UPDATE_ZF(c->Y);
				break;

			case 0x0b: // x ZCS:x..
				arg = RDMEM(GETEA());
				WRMEM(GETEA(), c->A);
				c->A = arg;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x0c: // rol ZCS:xxx
				c->A = (uint8_t)(c->A << 1);
				c->A |= TEST_CF();
				UPDATE_ST_C(c->A);
				c->cf = c->st ^ 1;
				c->A &= 0x0f;
				UPDATE_ZF(c->A);
				break;

			case 0x0d: // l ZCS:x..
				c->A = RDMEM(GETEA());
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x0e: // adc ZCS:xxx
				arg = RDMEM(GETEA());
				arg += c->A;
				arg += TEST_CF();
				UPDATE_ST_C(arg);
				c->cf = c->st ^ 1;
				c->A = arg & 0x0f;
				UPDATE_ZF(c->A);
				break;

			case 0x0f: // and ZCS:x.x
				c->A &= RDMEM(GETEA());
				UPDATE_ZF(c->A);
				c->st = c->zf ^ 1;
				break;

			case 0x10: // daa ZCS:.xx
				if (TEST_CF() || c->A > 9) c->A += 6;
				UPDATE_ST_C(c->A);
				c->cf = c->st ^ 1;
				c->A &= 0x0f;
				break;

			case 0x11: // das ZCS:.xx
				if (TEST_CF() || c->A > 9) c->A += 10;
				UPDATE_ST_C(c->A);
				c->cf = c->st ^ 1;
				c->A &= 0x0f;
				break;

			case 0x12: // inK ZCS:x..
				c->A = (c->read_k ? c->read_k(c->userdata) : 0) & 0x0f;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x13: // inR ZCS:x..
				arg = c->Y;
				c->A = read_r(c, arg & 3) & 0x0f;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x14: // tya ZCS:x..
				c->A = c->Y;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x15: // ttha ZCS:x..
				c->A = c->TH;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x16: // ttla ZCS:x..
				c->A = c->TL;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x17: // tsa ZCS:x..
				c->A = c->SB;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x18: // dcy ZCS:..x
				c->Y--;
				UPDATE_ST_C(c->Y);
				c->Y &= 0x0f;
				break;

			case 0x19: // dcm ZCS:x.x
				arg = RDMEM(GETEA());
				arg--;
				UPDATE_ST_C(arg);
				arg &= 0x0f;
				UPDATE_ZF(arg);
				WRMEM(GETEA(), arg);
				break;

			case 0x1a: // stdc ZCS:x.x
				WRMEM(GETEA(), c->A);
				c->Y--;
				UPDATE_ST_C(c->Y);
				c->Y &= 0x0f;
				UPDATE_ZF(c->Y);
				break;

			case 0x1b: // xx ZCS:x..
				arg = c->X;
				c->X = c->A;
				c->A = arg;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x1c: // ror ZCS:xxx
				c->A |= (uint8_t)(TEST_CF() << 4);
				UPDATE_ST_C(c->A << 4);
				c->cf = c->st ^ 1;
				c->A >>= 1;
				c->A &= 0x0f;
				UPDATE_ZF(c->A);
				break;

			case 0x1d: // st ZCS:x..
				WRMEM(GETEA(), c->A);
				c->st = 1;
				break;

			case 0x1e: // sbc ZCS:xxx
				arg = RDMEM(GETEA());
				arg -= c->A;
				arg -= TEST_CF();
				UPDATE_ST_C(arg);
				c->cf = c->st ^ 1;
				c->A = arg & 0x0f;
				UPDATE_ZF(c->A);
				break;

			case 0x1f: // or ZCS:x.x
				c->A |= RDMEM(GETEA());
				UPDATE_ZF(c->A);
				c->st = c->zf ^ 1;
				break;

			case 0x20: // setR ZCS:...
				arg = read_r(c, c->Y >> 2) & 0x0f;
				write_r(c, c->Y >> 2, (uint8_t)(arg | (1 << (c->Y & 3))));
				c->st = 1;
				break;

			case 0x21: // setc ZCS:.xx
				c->cf = 1;
				c->st = 1;
				break;

			case 0x22: // rstR ZCS:...
				arg = read_r(c, c->Y >> 2) & 0x0f;
				write_r(c, c->Y >> 2, (uint8_t)(arg & ~(1 << (c->Y & 3))));
				c->st = 1;
				break;

			case 0x23: // rstc ZCS:.xx
				c->cf = 0;
				c->st = 1;
				break;

			case 0x24: // tstr ZCS:..x
				arg = read_r(c, c->Y >> 2) & 0x0f;
				c->st = (arg & (1 << (c->Y & 3))) ? 0 : 1;
				break;

			case 0x25: // tsti ZCS:..x
				c->st = c->iflag ^ 1;
				break;

			case 0x26: // tstv ZCS:..x
				c->st = c->vf ^ 1;
				c->vf = 0;
				break;

			case 0x27: // tsts ZCS:..x
				c->st = c->sf ^ 1;
				if (c->sf)
				{
					// re-enable the timer if we disabled it previously
					if (c->SBcount >= SERIAL_DISABLE_THRESH)
						serial_start(c);
					c->SBcount = 0;
				}
				c->sf = 0;
				break;

			case 0x28: // tstc ZCS:..x
				c->st = c->cf ^ 1;
				break;

			case 0x29: // tstz ZCS:..x
				c->st = c->zf ^ 1;
				break;

			case 0x2a: // sts ZCS:x..
				WRMEM(GETEA(), c->SB);
				UPDATE_ZF(c->SB);
				c->st = 1;
				break;

			case 0x2b: // ls ZCS:x..
				c->SB = RDMEM(GETEA());
				UPDATE_ZF(c->SB);
				c->st = 1;
				break;

			case 0x2c: // rts ZCS:...
				c->SI = (c->SI - 1) & 3;
				c->PC = c->SP[c->SI] & 0x3f;
				c->PA = (c->SP[c->SI] >> 6) & 0x1f;
				c->st = 1;
				break;

			case 0x2d: // neg ZCS: ..x
				c->A = (uint8_t)((~c->A) + 1);
				c->A &= 0x0f;
				UPDATE_ST_Z(c->A);
				break;

			case 0x2e: // c ZCS:xxx
				arg = RDMEM(GETEA());
				arg -= c->A;
				UPDATE_CF(arg);
				arg &= 0x0f;
				UPDATE_ST_Z(arg);
				c->zf = c->st ^ 1;
				break;

			case 0x2f: // eor ZCS:x.x
				c->A ^= RDMEM(GETEA());
				UPDATE_ST_Z(c->A);
				c->zf = c->st ^ 1;
				break;

			case 0x30: case 0x31: case 0x32: case 0x33: // sbit ZCS:...
				arg = RDMEM(GETEA());
				WRMEM(GETEA(), arg | (1 << (opcode & 3)));
				c->st = 1;
				break;

			case 0x34: case 0x35: case 0x36: case 0x37: // rbit ZCS:...
				arg = RDMEM(GETEA());
				WRMEM(GETEA(), arg & ~(1 << (opcode & 3)));
				c->st = 1;
				break;

			case 0x38: case 0x39: case 0x3a: case 0x3b: // tbit ZCS:...
				arg = RDMEM(GETEA());
				c->st = (arg & (1 << (opcode & 3))) ? 0 : 1;
				break;

			case 0x3c: // rti ZCS:...
				// restore address and saved state flags on the top bits of the stack
				c->in_irq = 0;
				c->SI = (c->SI - 1) & 3;
				c->PC = c->SP[c->SI] & 0x3f;
				c->PA = (c->SP[c->SI] >> 6) & 0x1f;
				c->st = (c->SP[c->SI] >> 13) & 1;
				c->zf = (c->SP[c->SI] >> 14) & 1;
				c->cf = (c->SP[c->SI] >> 15) & 1;
				break;

			case 0x3d: // jpa imm ZCS:..x
				c->PA = READOP(GETPC()) & 0x1f;
				c->PC = (uint8_t)(c->A * 4);
				oc++;
				c->st = 1;
				break;

			case 0x3e: // en imm ZCS:...
				pio_enable(c, c->pio | READOP(GETPC()));
				INCPC();
				oc++;
				c->st = 1;
				break;

			case 0x3f: // dis imm ZCS:...
				pio_enable(c, c->pio & (uint8_t)~(READOP(GETPC())));
				INCPC();
				oc++;
				c->st = 1;
				break;

			case 0x40: case 0x41: case 0x42: case 0x43: // setD ZCS:...
				arg = read_r(c, 0) & 0x0f;
				arg |= (1 << (opcode & 3));
				write_r(c, 0, arg);
				c->st = 1;
				break;

			case 0x44: case 0x45: case 0x46: case 0x47: // rstD ZCS:...
				arg = read_r(c, 0) & 0x0f;
				arg &= (uint8_t)~(1 << (opcode & 3));
				write_r(c, 0, arg);
				c->st = 1;
				break;

			case 0x48: case 0x49: case 0x4a: case 0x4b: // tstD ZCS:..x
				arg = read_r(c, 2) & 0x0f;
				c->st = (arg & (1 << (opcode & 3))) ? 0 : 1;
				break;

			case 0x4c: case 0x4d: case 0x4e: case 0x4f: // tba ZCS:..x
				c->st = (c->A & (1 << (opcode & 3))) ? 0 : 1;
				break;

			case 0x50: case 0x51: case 0x52: case 0x53: // xd ZCS:x..
				arg = RDMEM(opcode & 3);
				WRMEM((opcode & 3), c->A);
				c->A = arg;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0x54: case 0x55: case 0x56: case 0x57: // xyd ZCS:x..
				arg = RDMEM((opcode & 3) + 4);
				WRMEM((opcode & 3) + 4, c->Y);
				c->Y = arg;
				UPDATE_ZF(c->Y);
				c->st = 1;
				break;

			case 0x58: case 0x59: case 0x5a: case 0x5b:
			case 0x5c: case 0x5d: case 0x5e: case 0x5f: // lxi ZCS:x..
				c->X = opcode & 7;
				UPDATE_ZF(c->X);
				c->st = 1;
				break;

			case 0x60: case 0x61: case 0x62: case 0x63:
			case 0x64: case 0x65: case 0x66: case 0x67: // call imm ZCS:..x
				arg = READOP(GETPC());
				INCPC();
				oc++;
				if (TEST_ST())
				{
					c->SP[c->SI] = (uint16_t)GETPC();
					c->SI = (c->SI + 1) & 3;
					c->PC = arg & 0x3f;
					c->PA = (uint8_t)(((opcode & 7) << 2) | (arg >> 6));
				}
				c->st = 1;
				break;

			case 0x68: case 0x69: case 0x6a: case 0x6b:
			case 0x6c: case 0x6d: case 0x6e: case 0x6f: // jpl imm ZCS:..x
				arg = READOP(GETPC());
				INCPC();
				oc++;
				if (TEST_ST())
				{
					c->PC = arg & 0x3f;
					c->PA = (uint8_t)(((opcode & 7) << 2) | (arg >> 6));
				}
				c->st = 1;
				break;

			case 0x70: case 0x71: case 0x72: case 0x73:
			case 0x74: case 0x75: case 0x76: case 0x77:
			case 0x78: case 0x79: case 0x7a: case 0x7b:
			case 0x7c: case 0x7d: case 0x7e: case 0x7f: // ai ZCS:xxx
				arg = opcode & 0x0f;
				arg += c->A;
				UPDATE_ST_C(arg);
				c->cf = c->st ^ 1;
				c->A = arg & 0x0f;
				UPDATE_ZF(c->A);
				break;

			case 0x80: case 0x81: case 0x82: case 0x83:
			case 0x84: case 0x85: case 0x86: case 0x87:
			case 0x88: case 0x89: case 0x8a: case 0x8b:
			case 0x8c: case 0x8d: case 0x8e: case 0x8f: // lyi ZCS:x..
				c->Y = opcode & 0x0f;
				UPDATE_ZF(c->Y);
				c->st = 1;
				break;

			case 0x90: case 0x91: case 0x92: case 0x93:
			case 0x94: case 0x95: case 0x96: case 0x97:
			case 0x98: case 0x99: case 0x9a: case 0x9b:
			case 0x9c: case 0x9d: case 0x9e: case 0x9f: // li ZCS:x..
				c->A = opcode & 0x0f;
				UPDATE_ZF(c->A);
				c->st = 1;
				break;

			case 0xa0: case 0xa1: case 0xa2: case 0xa3:
			case 0xa4: case 0xa5: case 0xa6: case 0xa7:
			case 0xa8: case 0xa9: case 0xaa: case 0xab:
			case 0xac: case 0xad: case 0xae: case 0xaf: // cyi ZCS:xxx
				arg = (uint8_t)((opcode & 0x0f) - c->Y);
				UPDATE_CF(arg);
				arg &= 0x0f;
				UPDATE_ST_Z(arg);
				c->zf = c->st ^ 1;
				break;

			case 0xb0: case 0xb1: case 0xb2: case 0xb3:
			case 0xb4: case 0xb5: case 0xb6: case 0xb7:
			case 0xb8: case 0xb9: case 0xba: case 0xbb:
			case 0xbc: case 0xbd: case 0xbe: case 0xbf: // ci ZCS:xxx
				arg = (uint8_t)((opcode & 0x0f) - c->A);
				UPDATE_CF(arg);
				arg &= 0x0f;
				UPDATE_ST_Z(arg);
				c->zf = c->st ^ 1;
				break;

			default: // jmp ZCS:..x
				if (TEST_ST())
					c->PC = opcode & 0x3f;
				c->st = 1;
				break;
		}

		// update cycle count, also update interrupts, serial and timer flags
		burn_cycles(c, oc);
	}

	// MAME fires the serial timer between timeslices
	serial_run(c);

	return cycles - c->icount;
}

void mb88_reset(mb88 *c)
{
	// zero registers and flags
	c->PC = 0;
	c->PA = 0;
	c->SP[0] = c->SP[1] = c->SP[2] = c->SP[3] = 0;
	c->SI = 0;
	c->A = 0;
	c->X = 0;
	c->Y = 0;
	c->st = 1; // start off with st=1
	c->zf = 0;
	c->cf = 0;
	c->vf = 0;
	c->sf = 0;
	c->pio = 0;
	c->TH = 0;
	c->TL = 0;
	c->TP = 0;
	c->SB = 0;
	c->SBcount = 0;
	c->pending_irq = 0;
	c->in_irq = 0;
	// MAME device_reset doesn't stop m_serial; it is only armed by pio_enable / tsts, and pio is cleared here,
	// so a running timer keeps ticking until the program changes pio's serial bits
}

void mb88_init(mb88 *c, int type)
{
	static const uint8_t widths[6][2] = {
		{ 9, 4 },   // MB88201
		{ 10, 5 },  // MB88202
		{ 11, 7 },  // MB8841
		{ 11, 7 },  // MB8842
		{ 10, 6 },  // MB8843
		{ 10, 6 },  // MB8844
	};
	if (type < 0 || type > MB88_MB8844)
		type = MB88_MB8844;
	memset(c, 0, sizeof(*c));
	c->type = type;
	c->prog_mask = (uint16_t)((1u << widths[type][0]) - 1);
	c->data_mask = (uint8_t)((1u << widths[type][1]) - 1);
	c->rom_size = (uint32_t)c->prog_mask + 1;
	c->pla_bits = 8;
	mb88_reset(c);
}
