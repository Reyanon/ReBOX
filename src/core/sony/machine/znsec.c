/*  The ZN boards' devices on the PS1's SIO0 port: the CAT702 security chips and the ZN MCU.
    From MAME 0.289 src/devices/machine/cat702.cpp (BSD-3-Clause, copyright-holders: smf) and src/mame/sony/znmcu.cpp
    (BSD-3-Clause, copyright-holders: smf).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "znsec.h"

#include <string.h>

// ---- CAT702 ----
// the coefficients of the transform the chip applies for a 0 input bit at position sel
static uint8_t sbox_coef(const cat702_t *c, int sel, int bit)
{
	if (!sel)
		return c->transform[bit];
	uint8_t r = sbox_coef(c, (sel - 1) & 7, (bit - 1) & 7);
	r = (uint8_t)((r << 1) | (((r >> 7) ^ (r >> 6)) & 1));
	if (bit != 7)
		return r;
	return (uint8_t)(r ^ sbox_coef(c, sel, 0));
}

static void apply_bit_sbox(cat702_t *c, int sel)
{
	uint8_t r = 0;
	for (int i = 0; i < 8; i++)
		if (c->state & (1 << i))
			r ^= sbox_coef(c, sel, i);
	c->state = r;
}

static void apply_sbox(cat702_t *c, const uint8_t *sbox)
{
	uint8_t r = 0;
	for (int i = 0; i < 8; i++)
		if (c->state & (1 << i))
			r ^= sbox[i];
	c->state = r;
}

void cat702_init(cat702_t *c, const uint8_t *transform)
{
	memset(c, 0, sizeof(*c));
	if (transform)
		memcpy(c->transform, transform, 8);
	c->select = 1;
	c->clock = 1;
	c->datain = 1;
	c->dataout = 1;
	c->state = 0xfc;
}

void cat702_select(cat702_t *c, int state)
{
	if (c->select != state) {
		if (!state) {
			c->state = 0xfc;
			c->bit = 0;
		} else
			c->dataout = 1;
		c->select = state;
	}
}

void cat702_clock(cat702_t *c, int state)
{
	static const uint8_t initial_sbox[8] = { 0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe0, 0xc0, 0x7f };
	if (!state && c->clock && !c->select) {
		if (c->bit == 0)
			apply_sbox(c, initial_sbox);   // (the initial sbox)
		c->dataout = (c->state >> c->bit) & 1;   // (the output, then the state changes)
	}
	if (state && !c->clock && !c->select) {
		if (!c->datain)
			apply_bit_sbox(c, c->bit);
		c->bit = (c->bit + 1) & 7;
	}
	c->clock = state;
}

// ---- ZN MCU ----
static const znmcu_if *s_io;

static void timer_adjust(znmcu_t *m, int on, uint32_t usec, int param)
{
	m->timer_on = on;
	m->timer_param = param;
	if (on)
		m->timer_at = s_io->now() + usec * s_io->usec;
	s_io->timer();
}

static void set_dsr(znmcu_t *m, int state)
{
	m->dsr = state;
	s_io->dsr(state);
}

void znmcu_init(znmcu_t *m, const znmcu_if *io)
{
	s_io = io;
	memset(m, 0, sizeof(*m));
	m->sck = 1;
	m->select = 1;
	m->dsr = 1;
	m->txd = 1;
}

void znmcu_select(znmcu_t *m, int state)
{
	if (m->select != state) {
		if (!state) {
			m->bit = 0;
			m->byte = 0;
			timer_adjust(m, 1, 50, 0);
		} else {
			m->txd = 1;
			set_dsr(m, 1);
			timer_adjust(m, 0, 0, 0);
		}
		m->select = state;
	}
}

void znmcu_sck(znmcu_t *m, int state)
{
	if (m->sck != state) {
		if (!state && !m->select) {
			uint8_t data = 0;
			if (m->byte <= m->databytes && m->byte < (int)sizeof(m->send))
				data = m->send[m->byte];
			m->txd = (data >> m->bit) & 1;
			m->bit++;
			if (m->bit == 8) {
				if (m->byte < m->databytes)
					timer_adjust(m, 1, 50, 0);
				m->bit = 0;
				m->byte++;
			}
		}
		m->sck = state;
	}
}

void znmcu_tick(znmcu_t *m)
{
	const int param = m->timer_param;
	m->timer_on = 0;
	set_dsr(m, param);
	if (!param) {
		if (m->byte == 0) {
			m->databytes = m->analog_read ? 8 : m->trackball_read ? 6 : 1;
			m->send[0] = (uint8_t)((m->databytes << 4) | (s_io->dsw() & 0xf));
			if (m->analog_read)
				for (int i = 0; i < 8; i++)
					m->send[1 + i] = s_io->analog(i);
			else if (m->trackball_read) {
				uint16_t d[4];
				for (int i = 0; i < 4; i++) {
					const uint16_t c = s_io->trackball(i);
					d[i] = (uint16_t)(c - m->trackball[i]);
					m->trackball[i] = c;
				}
				m->send[1] = (uint8_t)d[0];
				m->send[2] = (uint8_t)(((d[0] & 0xf00) >> 8) | ((d[1] & 0xf00) >> 4));
				m->send[3] = (uint8_t)d[1];
				m->send[4] = (uint8_t)d[2];
				m->send[5] = (uint8_t)(((d[2] & 0xf00) >> 8) | ((d[3] & 0xf00) >> 4));
				m->send[6] = (uint8_t)d[3];
			}
		}
		timer_adjust(m, 1, 5, 1);
	} else
		s_io->timer();
}
