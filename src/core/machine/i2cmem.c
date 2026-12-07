/*  I2C memory (24Cxx serial EEPROMs), ported to C from MAME 0.289 src/devices/machine/i2cmem.cpp (BSD-3-Clause,
    copyright-holders: smf). See i2cmem.h.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "i2cmem.h"
#include "../rbx.h"

#include <stdio.h>
#include <stddef.h>
#include <string.h>

enum { ST_IDLE, ST_DEVSEL, ST_ADDRESSHIGH, ST_ADDRESSLOW, ST_DATAIN, ST_READSELACK, ST_DATAOUT, ST_RESET };
#define DEVSEL_RW 1
#define DEVSEL_ADDRESS 0xfe
#define SLAVE_ADDRESS 0xa0

static int address_mask(const i2cmem_t *m) { return m->data_size - 1; }
static int skip_addresshigh(const i2cmem_t *m) { return m->data_size <= 0x800; }
static int data_offset(const i2cmem_t *m) { return m->byteaddr & address_mask(m); }

static int select_device(const i2cmem_t *m)
{
	const int device = SLAVE_ADDRESS & 0xf0;   // (E0-E2 low)
	const int mask = DEVSEL_ADDRESS & ~(skip_addresshigh(m) ? address_mask(m) >> 7 : 0);
	return (m->devsel & mask) == (device & mask);
}

void i2cmem_init(i2cmem_t *m, int read_page_size, int write_page_size, int data_size)
{
	memset(m, 0, sizeof(*m));
	m->read_page_size = read_page_size;
	m->write_page_size = write_page_size;
	m->data_size = data_size;
	memset(m->data, 0xff, sizeof(m->data));
	i2cmem_reset(m);
}

void i2cmem_default(i2cmem_t *m, const uint8_t *region, uint32_t size)
{
	memset(m->data, 0xff, sizeof(m->data));
	if (region && size == (uint32_t)m->data_size)
		memcpy(m->data, region, size);
}

void i2cmem_reset(i2cmem_t *m)
{
	m->scl = m->sdaw = 0;
	m->sdar = 1;
	m->state = ST_IDLE;
	m->bits = m->shift = m->devsel = m->addresshigh = m->byteaddr = m->page_offset = m->page_written_size = 0;
}

void i2cmem_write_sda(i2cmem_t *m, int state)
{
	state &= 1;
	if (m->sdaw == state)
		return;
	m->sdaw = state;
	// ignore transitions on SDA while the device drives it low
	if (m->scl && m->sdar) {
		if (m->sdaw) {   // stop
			if (m->page_written_size > 0) {
				const int base = data_offset(m);
				const int root = base & ~(m->write_page_size - 1);
				for (int i = 0; i < m->page_written_size; i++)
					m->data[root | ((base + i) & (m->write_page_size - 1))] = m->page[i];
				m->page_written_size = 0;
				m->dirty = 1;
			}
			m->state = ST_IDLE;
		} else {   // start
			m->state = ST_DEVSEL;
			m->bits = 0;
		}
	}
}

void i2cmem_write_scl(i2cmem_t *m, int state)
{
	if (m->scl == state)
		return;
	m->scl = state;
	switch (m->state) {
	case ST_DEVSEL:
	case ST_ADDRESSHIGH:
	case ST_ADDRESSLOW:
	case ST_DATAIN:
		if (m->bits < 8) {
			if (m->scl) {
				m->shift = ((m->shift << 1) | m->sdaw) & 0xff;
				m->bits++;
			}
		} else {
			if (m->scl) {
				m->bits++;
			} else {
				if (m->bits == 8) {
					switch (m->state) {
					case ST_DEVSEL:
						m->devsel = m->shift;
						if (m->devsel == 0)
							m->state = ST_RESET;
						else if (!select_device(m))
							m->state = ST_IDLE;
						else if ((m->devsel & DEVSEL_RW) == 0)
							m->state = skip_addresshigh(m) ? ST_ADDRESSLOW : ST_ADDRESSHIGH;
						else
							m->state = ST_READSELACK;
						break;
					case ST_ADDRESSHIGH:
						m->addresshigh = m->shift;
						m->state = ST_ADDRESSLOW;
						break;
					case ST_ADDRESSLOW:
						m->byteaddr = m->shift | (skip_addresshigh(m) ? ((m->devsel & DEVSEL_ADDRESS) << 7) & address_mask(m)
						                                              : m->addresshigh << 8);
						m->page_offset = 0;
						m->page_written_size = 0;
						m->state = ST_DATAIN;
						break;
					case ST_DATAIN:
						if (m->write_page_size > 0) {
							m->page[m->page_offset] = (uint8_t)m->shift;
							m->page_offset++;
							if (m->page_offset == m->write_page_size)
								m->page_offset = 0;
							m->page_written_size++;
							if (m->page_written_size > m->write_page_size)
								m->page_written_size = m->write_page_size;
						} else {
							m->data[data_offset(m)] = (uint8_t)m->shift;
							m->byteaddr++;
							m->dirty = 1;
						}
						break;
					}
					if (m->state != ST_IDLE)
						m->sdar = 0;   // acknowledge
				} else {
					m->bits = 0;
					m->sdar = 1;
				}
			}
		}
		break;
	case ST_READSELACK:
		m->bits = 0;
		m->state = ST_DATAOUT;
		break;
	case ST_DATAOUT:
		if (m->bits < 8) {
			if (m->scl) {
				m->bits++;
			} else {
				if (m->bits == 0) {
					m->shift = m->data[data_offset(m)];
					const int rps = m->read_page_size;
					m->byteaddr = (m->byteaddr & ~(rps - 1)) | ((m->byteaddr + 1) & (rps - 1));
				}
				m->sdar = (m->shift >> 7) & 1;
				m->shift = (m->shift << 1) & 0xff;
			}
		} else {
			if (m->scl) {
				if (m->sdaw)
					m->state = ST_IDLE;
				m->bits = 0;
			} else {
				m->sdar = 1;
			}
		}
		break;
	case ST_RESET:
		if (m->scl) {
			if (m->bits > 8) {
				m->state = ST_IDLE;
				m->sdar = 1;
			}
			m->bits++;
		}
		break;
	}
}

int i2cmem_read_sda(const i2cmem_t *m)
{
	// (MAME issue 13998: the write value pulled up when the device is not driving)
	return m->state == ST_IDLE ? (m->sdaw & 1) : (m->sdar & 1);
}

void i2cmem_nv_load(i2cmem_t *m, const char *set)
{
	extern const char *rbx_nvram_dir(void);
	const char *dir = rbx_nvram_dir();
	m->nv_path[0] = 0;
	m->dirty = 0;
	if (!dir || !set)
		return;
	snprintf(m->nv_path, sizeof(m->nv_path), "%s%s.nv", dir, set);
	FILE *f = fopen(m->nv_path, "rb");
	if (!f)
		return;
	uint8_t b[I2CMEM_MAX];
	const size_t n = fread(b, 1, (size_t)m->data_size, f);
	fclose(f);
	if (n == (size_t)m->data_size)
		memcpy(m->data, b, n);
}

void i2cmem_nv_save(i2cmem_t *m)
{
	if (!m->nv_path[0] || !m->dirty)
		return;
	FILE *f = fopen(m->nv_path, "wb");
	if (!f)
		return;
	fwrite(m->data, 1, (size_t)m->data_size, f);
	fclose(f);
	m->dirty = 0;
}

int i2cmem_state(i2cmem_t *m, void *ctx, const char *tag)
{
	return rbx_state_io(ctx, tag, m, (uint32_t)offsetof(i2cmem_t, read_page_size));
}
