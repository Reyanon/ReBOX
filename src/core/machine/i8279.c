/*  Intel 8279 keyboard / display controller. Ported from MAME src/devices/machine/i8279.cpp (BSD-3-Clause,
    copyright-holders: Robbbert). Not done, as in MAME: right-entry autoincrement, blanking, the error mode,
    the key lockout; the IRQ and BD outputs are not wired (no board here uses them).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "i8279.h"

#include <string.h>

static void timer_adjust(i8279_t *k, unsigned long now)
{
	const uint32_t divider = k->cmd[1] >= 2 ? k->cmd[1] : 2;
	const uint32_t new_clock = k->clock / divider;
	if (k->scanclock != new_clock) {
		// (64 ticks of the scan clock, from now)
		k->period = (uint32_t)(((uint64_t)64 * k->cpu_hz << 16) / new_clock);
		k->next = now + (k->period >> 16);
		k->next_frac = k->period & 0xffff;
		k->scanclock = new_clock;
	}
}

static void clear_display(i8279_t *k)
{
	static const uint8_t patterns[4] = { 0, 0, 0x20, 0xff };
	const uint8_t data = patterns[(k->cmd[6] & 12) >> 2];
	if (k->cmd[6] & 0x11)
		for (int i = 0; i < 16; i++)
			k->d_ram[i] = data;
	k->status &= 0x7f;
	k->d_ram_ptr = 0;
	if (k->cmd[6] & 3) {
		k->status &= 0x80;
		k->s_ram_ptr = 0;
		k->debounce = 0;
	}
}

static void new_fifo(i8279_t *k, uint8_t data)
{
	if (k->status & 0x20)   // (already overrun)
		return;
	if (k->status & 0x40)   // (special error)
		return;
	if (k->status & 0x08) {   // (full: overrun)
		k->status |= 0x20;
		return;
	}
	const uint8_t fifo_size = k->status & 7;
	k->fifo[fifo_size] = data;
	if (fifo_size == 7)
		k->status |= 8;
	else
		k->status = (uint8_t)((k->status & 0xe8) + fifo_size + 1);
}

static void tick(i8279_t *k)
{
	const uint8_t scanner_mask = (k->cmd[0] & 1) ? 3 : (k->cmd[0] & 8) ? 15 : 7;
	const int decoded = k->cmd[0] & 1;
	const int kbd_type = (k->cmd[0] & 6) >> 1;
	const uint8_t shift_key = 1, ctrl_key = 1;   // (shift / control inputs not connected: 1)
	int strobe_pulse = 0;
	if (ctrl_key && !k->ctrl_key)
		strobe_pulse = 1;
	k->ctrl_key = ctrl_key;
	if (k->in_rl) {
		const uint8_t rl = (uint8_t)(k->in_rl(k->user) ^ 0xff);
		const uint8_t addr = k->scanner & 7;
		const uint8_t keys_down = rl & (uint8_t)~k->s_ram[addr];
		switch (kbd_type) {
		case 0:   // (2-key lockout: as N-key rollover without the lockout emulation)
		case 1:
			if (keys_down)
				for (int i = 0; i < 8; i++) {
					if (!((keys_down >> i) & 1))
						continue;
					if (k->debounce == 0) {
						k->key_down = (uint8_t)(addr << 3 | i);
						k->debounce = 1;
					} else if (k->key_down != (addr << 3 | i)) {
					} else if (k->debounce++ > 1) {
						new_fifo(k, (uint8_t)(ctrl_key << 7 | shift_key << 6 | k->key_down));
						k->s_ram[addr] |= (uint8_t)(1 << i);
						k->debounce = 0;
					}
				}
			if ((k->key_down >> 3) == addr && !((rl >> (k->key_down & 7)) & 1))
				k->debounce = 0;
			k->s_ram[addr] &= rl;
			break;
		case 2:
			if (keys_down && !k->se_mode)
				k->status |= 0x40;
			if (k->s_ram[addr] != rl)
				k->s_ram[addr] = rl;
			break;
		case 3:
			if (strobe_pulse)
				new_fifo(k, rl);
			k->s_ram[addr] = rl;
			break;
		}
	}
	k->scanner = (uint8_t)((k->scanner + 1) & (decoded ? 3 : 15));
	if (k->out_sl)
		k->out_sl(k->user, decoded ? (uint8_t)((1 << k->scanner) ^ 15) : k->scanner);
	if (k->out_disp)
		k->out_disp(k->user, k->d_ram[k->scanner & scanner_mask]);
}

void i8279_run_to(i8279_t *k, unsigned long now)
{
	while ((long)(now - k->next) >= 0) {
		tick(k);
		const uint32_t f = k->next_frac + (k->period & 0xffff);
		k->next += (k->period >> 16) + (f >> 16);
		k->next_frac = f & 0xffff;
	}
}

void i8279_reset(i8279_t *k, unsigned long now)
{
	memset(k->d_ram, 0, I8279_STATE_SIZE);
	k->autoinc = 1;
	k->ctrl_key = 1;
	k->cmd[0] = 8;
	k->cmd[1] = 31;
	k->scanclock = k->clock;   // (device_start)
	timer_adjust(k, now);
}

static uint8_t data_r(i8279_t *k)
{
	const int sensor_mode = (k->cmd[0] & 6) == 4;
	uint8_t data;
	if (k->read_flag) {
		data = k->d_ram[k->d_ram_ptr];
		if (k->autoinc)
			k->d_ram_ptr++;
	} else if (sensor_mode) {
		data = k->s_ram[k->s_ram_ptr];
		if (k->autoinc)
			k->s_ram_ptr++;
	} else {
		data = k->fifo[0];
		uint8_t fifo_size = k->status & 7;
		switch (k->status & 0x38) {
		case 0x00:
			if (!fifo_size)
				k->status |= 0x10;
			else {
				memmove(k->fifo, k->fifo + 1, 7);
				fifo_size--;
			}
			break;
		case 0x28:
		case 0x08:
			memmove(k->fifo, k->fifo + 1, 7);
			break;
		default:
			break;
		}
		k->status = (uint8_t)((k->status & 0xd0) | fifo_size);
	}
	k->d_ram_ptr &= 15;
	k->s_ram_ptr &= 7;
	return data;
}

uint8_t i8279_read(i8279_t *k, int offset, unsigned long now)
{
	i8279_run_to(k, now);
	return (offset & 1) ? k->status : data_r(k);
}

static void cmd_w(i8279_t *k, uint8_t data, unsigned long now)
{
	const int cmd = data >> 5;
	data &= 0x1f;
	k->cmd[cmd] = data;
	switch (cmd) {
	case 1:
		if (data > 1)
			timer_adjust(k, now);
		break;
	case 2:
		k->read_flag = 0;
		if ((k->cmd[0] & 6) == 4) {
			k->autoinc = (data >> 4) & 1;
			k->s_ram_ptr = data & 7;
		}
		break;
	case 3:
		k->read_flag = 1;
		k->d_ram_ptr = data & 15;
		k->autoinc = (data >> 4) & 1;
		break;
	case 4:
		k->d_ram_ptr = data & 15;
		k->autoinc = (data >> 4) & 1;
		break;
	case 6:
		clear_display(k);
		break;
	case 7:
		k->se_mode = (data >> 4) & 1;
		k->status &= 0xbf;
		break;
	}
}

static void data_w(i8279_t *k, uint8_t data)
{
	if ((k->cmd[0] & 0x10) && k->autoinc) {
		// (right-entry autoincrement: not done, as in MAME)
	} else {
		if (!(k->cmd[5] & 0x04))
			k->d_ram[k->d_ram_ptr] = (uint8_t)((k->d_ram[k->d_ram_ptr] & 0xf0) | (data & 0x0f));
		if (!(k->cmd[5] & 0x08))
			k->d_ram[k->d_ram_ptr] = (uint8_t)((k->d_ram[k->d_ram_ptr] & 0x0f) | (data & 0xf0));
		if (k->autoinc)
			k->d_ram_ptr++;
	}
	k->d_ram_ptr &= 15;
}

void i8279_write(i8279_t *k, int offset, uint8_t data, unsigned long now)
{
	i8279_run_to(k, now);
	if (offset & 1)
		cmd_w(k, data, now);
	else
		data_w(k, data);
}
