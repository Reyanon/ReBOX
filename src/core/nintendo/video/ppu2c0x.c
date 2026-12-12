/*  Nintendo RP2C0x PPU. Ported from MAME src/devices/video/ppu2c0x.cpp (BSD-3-Clause, copyright-holders: Nicola
    Salmoria, Brad Oliver, Ernesto Corvi). This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "ppu2c0x.h"

#include <string.h>

enum { CONTROL0, CONTROL1, STATUS, SPRITE_ADDRESS, SPRITE_DATA, SCROLL, ADDRESS, DATA };
#define C0_INC 0x04
#define C0_SPR_SELECT 0x08
#define C0_CHR_SELECT 0x10
#define C0_SPRITE_SIZE 0x20
#define C0_NMI 0x80
#define C1_MONO 0x01
#define C1_BG_L8 0x02
#define C1_SPR_L8 0x04
#define C1_BG 0x08
#define C1_SPR 0x10
#define C1_EMPHASIS 0xe0
#define ST_8SPRITES 0x20
#define ST_SPRITE0_HIT 0x40
#define ST_VBLANK 0x80
#define BOTTOM_VISIBLE 239
#define BIT(v, n) (((v) >> (n)) & 1)

void ppu_reset(ppu2c0x_t *p)
{
	memset((uint8_t *)p + PPU_STATE_OFFSET, 0, PPU_STATE_SIZE);
	p->add = 1;
	p->nmi_due = -1;
	if (p->clone)
		p->regs[CONTROL1] = (uint8_t)~(C1_EMPHASIS | C1_MONO);
}

// ---- the PPU's memory ----
static uint8_t palette_read(ppu2c0x_t *p, uint32_t offset)
{
	if (p->regs[CONTROL1] & C1_MONO)
		return p->palette_ram[offset & 0x1f] & 0x30;
	return p->palette_ram[offset & 0x1f];
}
static void palette_write(ppu2c0x_t *p, uint32_t offset, uint8_t data)
{
	data &= 0x3f;
	if (offset & 3)
		p->palette_ram[offset & 0x1f] = data;
	else {
		if (!(offset & 0xf))
			p->back_color = data;
		p->palette_ram[offset & 0xf] = p->palette_ram[(offset & 0xf) + 0x10] = data;
	}
}
uint8_t ppu_readbyte(ppu2c0x_t *p, uint32_t a)
{
	a &= 0x3fff;
	if (a < 0x2000) {
		const uint8_t *c = p->chr[a >> 10];
		return c ? c[a & 0x3ff] : 0;
	}
	if (a < 0x3f00)
		return p->ntp[0] ? p->ntp[(a >> 10) & 3][a & 0x3ff] : p->nt[a & p->nt_mask];
	return palette_read(p, a & 0xff);
}
static void writebyte(ppu2c0x_t *p, uint32_t a, uint8_t d)
{
	a &= 0x3fff;
	if (a < 0x2000) {
		if ((p->chr_ram || BIT(p->chr_wmask, a >> 10)) && p->chr[a >> 10])
			p->chr[a >> 10][a & 0x3ff] = d;
	} else if (a < 0x3f00) {
		if (p->ntp[0])
			p->ntp[(a >> 10) & 3][a & 0x3ff] = d;
		else
			p->nt[a & p->nt_mask] = d;
	}
	else
		palette_write(p, a & 0xff, d);
}

static inline uint16_t gray_emph(const ppu2c0x_t *p, uint8_t color)
{
	uint16_t v = color;
	v &= (p->regs[CONTROL1] & C1_MONO) ? 0x30 : 0x3f;
	v |= (uint16_t)((p->regs[CONTROL1] & C1_EMPHASIS) << 1);
	return v;
}

// ---- rendering (render_scanline) ----
static void draw_background(ppu2c0x_t *p, uint8_t *pri)
{
	if (p->clone && p->rline < 31)
		p->refresh_data &= ~0x0c00;
	const int scroll_x_coarse = p->refresh_data & 0x001f;
	const int scroll_y_coarse = (p->refresh_data & 0x03e0) >> 5;
	const int nametable = p->refresh_data & 0x0c00;
	const int scroll_y_fine = (p->refresh_data & 0x7000) >> 12;
	int x = scroll_x_coarse;
	int tile_index = (nametable | 0x2000) + scroll_y_coarse * 32;
	int start_x = (p->x_fine ^ 0x07) - 7;
	uint16_t *line = p->bitmap + p->rline * PPU_W;
	uint16_t pens[32];   // (gray_emph of the palette entries and the back colour: the line's registers do not change)
	for (int i = 0; i < 32; i++)
		pens[i] = gray_emph(p, p->palette_ram[i]);
	const uint16_t back_pen = gray_emph(p, p->back_color);
	for (int tilecount = 0; tilecount < 34; tilecount++) {
		const int index1 = tile_index + x;
		const int page2 = ppu_readbyte(p, (uint32_t)index1);
		const int pos = ((index1 & 0x380) >> 4) | ((index1 & 0x1f) >> 2);
		const int page = (index1 & 0x0c00) >> 10;
		const int color_byte = ppu_readbyte(p, (uint32_t)((((page * 0x400) + 0x3c0 + pos) & 0xfff) + 0x2000));
		const int color_bits = ((index1 & 0x40) >> 4) + (index1 & 0x02);
		if (p->latch)
			p->latch(p->cb_ctx, (uint32_t)((p->tile_page_hi ? 0x1000 : 0) | (page2 << 4)));
		if (start_x < PPU_W) {
			const int address = (p->tile_page_hi ? 0x1000 : 0) + page2 * 16 + scroll_y_fine;
			const int color = (color_byte >> color_bits) & 3;
			const uint32_t a0 = (uint32_t)(address & 0x1fff), a1 = (uint32_t)((address + 8) & 0x1fff);
			const uint8_t *c0 = p->chr[a0 >> 10], *c1 = p->chr[a1 >> 10];
			uint8_t pl0 = c0 ? c0[a0 & 0x3ff] : 0, pl1 = c1 ? c1[a1 & 0x3ff] : 0;
			if (start_x >= 0 && start_x + 8 <= PPU_W) {   // (the whole tile on the line)
				uint16_t *d = line + start_x;
				uint8_t *pr = pri + start_x;
				const int cb = 4 * color;
				for (int i = 0; i < 8; i++) {
					const uint8_t pix = (uint8_t)(BIT(pl0, 7) | (BIT(pl1, 7) << 1));
					pl0 <<= 1;
					pl1 <<= 1;
					if (pix) {
						d[i] = pens[(cb + pix) & 0x1f];
						pr[i] |= 0x02;
					} else
						d[i] = back_pen;
				}
				start_x += 8;
				x++;
				if (x > 31) {
					x = 0;
					tile_index ^= 0x400;
				}
				continue;
			}
			for (int i = 0; i < 8; i++) {
				const uint8_t pix = (uint8_t)(BIT(pl0, 7) | (BIT(pl1, 7) << 1));
				pl0 <<= 1;
				pl1 <<= 1;
				const int sx = start_x + i;
				if (sx >= 0 && sx < PPU_W) {
					line[sx] = pix ? pens[(4 * color + pix) & 0x1f] : back_pen;
					if (pix)
						pri[sx] |= 0x02;
				}
			}
			start_x += 8;
			x++;
			if (x > 31) {
				x = 0;
				tile_index ^= 0x400;
			}
		}
	}
	if (!(p->regs[CONTROL1] & C1_BG_L8))
		for (int i = 0; i < 8; i++) {
			line[i] = gray_emph(p, p->back_color);
			pri[i] ^= 0x02;
		}
}

static void sprite_pixel(ppu2c0x_t *p, int x, int color, uint8_t data)
{
	uint16_t *line = p->bitmap + p->rline * PPU_W;
	if (p->clone) {   // (clips at the screen edges, its own sprite colours)
		if (x < 8 || x >= PPU_W - 6)
			return;
		line[x] = (uint16_t)(p->palette_ram[((4 * color) | data) & 0x1f] | 0x40);
		return;
	}
	line[x] = gray_emph(p, p->palette_ram[((4 * color) | data) & 0x1f]);
}

static void draw_sprites(ppu2c0x_t *p, uint8_t *pri)
{
	const uint8_t *spr = p->spriteram;
	int sprite_count = 0;
	const int size = (p->regs[CONTROL0] & C0_SPRITE_SIZE) ? 16 : 8;
	const int first_pixel = (p->regs[CONTROL1] & C1_SPR_L8) ? 0 : 8;
	for (int si = 0; si < 0x100; si += 4) {
		int ypos = spr[si] + 1;
		const int xpos = spr[si + 3];
		if (si == 0 && xpos == 254) {
			ypos--;
			if (pri[xpos] & 0x02)
				p->regs[STATUS] |= ST_SPRITE0_HIT;
		}
		if (ypos + size <= p->rline || ypos > p->rline)
			continue;
		int tile = spr[si + 1];
		const int color = (spr[si + 2] & 3) + 4;
		const int lowpri = BIT(spr[si + 2], 5), flipx = BIT(spr[si + 2], 6), flipy = BIT(spr[si + 2], 7);
		if (size == 16 && (tile & 1)) {
			tile &= ~1;
			tile |= 0x100;
		}
		if (p->latch)
			p->latch(p->cb_ctx, (uint32_t)((p->sprite_page_hi ? 0x1000 : 0) | ((tile & 0xff) << 4)));
		int sline = p->rline - ypos;
		if (flipy)
			sline = (size - 1) - sline;
		if (size == 16 && sline > 7) {
			tile++;
			sline -= 8;
		}
		int index1 = tile * 16;
		if (size == 8)
			index1 += p->sprite_page_hi ? 0x1000 : 0;
		uint8_t pl0 = ppu_readbyte(p, (uint32_t)((index1 + sline) & 0x1fff)), pl1 = ppu_readbyte(p, (uint32_t)((index1 + sline + 8) & 0x1fff));
		if (sprite_count == 8) {
			p->regs[STATUS] |= ST_8SPRITES;
			break;
		}
		sprite_count++;
		if (!(p->regs[CONTROL1] & C1_SPR))
			continue;
		for (int pixel = 0; pixel < 8; pixel++) {
			uint8_t data;
			if (flipx) {
				data = (uint8_t)((pl0 & 1) | ((pl1 & 1) << 1));
				pl0 >>= 1;
				pl1 >>= 1;
			} else {
				data = (uint8_t)(BIT(pl0, 7) | (BIT(pl1, 7) << 1));
				pl0 <<= 1;
				pl1 <<= 1;
			}
			const int x = xpos + pixel;
			if (x < first_pixel)
				continue;
			if (data && x < PPU_W) {
				if (lowpri) {
					if (!pri[x])
						sprite_pixel(p, x, color, data);
					pri[x] |= 0x01;
				} else if (BIT(~pri[x], 0)) {
					sprite_pixel(p, x, color, data);
					pri[x] |= 0x01;
				}
			}
			if (si == 0 && (data & 3) && x < 255 && (pri[x] & 0x02))
				p->regs[STATUS] |= ST_SPRITE0_HIT;
		}
	}
	if (p->clone && p->rline == BOTTOM_VISIBLE) {   // (the buffer drawn this frame shown the next)
		uint8_t t[256];
		memcpy(t, p->spriteram, 256);
		memcpy(p->spriteram, p->spritebuf, 256);
		memcpy(p->spritebuf, t, 256);
		memset(p->spritebuf, 0, 256);
	}
}

static void fine_y_increment(ppu2c0x_t *p)
{
	p->refresh_data += 0x1000;
	if (p->refresh_data & 0x8000) {
		const int tmp = (p->refresh_data & 0x03e0) + 0x20;
		p->refresh_data &= 0x7c1f;
		if (tmp == 0x03c0)
			p->refresh_data ^= 0x0800;
		else
			p->refresh_data |= tmp & 0x03e0;
	}
}

void ppu_render_line(ppu2c0x_t *p, int scanline)
{
	if (scanline > BOTTOM_VISIBLE)
		return;
	p->rline = scanline;
	uint16_t *line = p->bitmap + scanline * PPU_W;
	if (p->regs[CONTROL1] & (C1_BG | C1_SPR)) {
		p->refresh_data &= ~0x041f;
		p->refresh_data |= p->refresh_latch & 0x041f;
		uint8_t pri[PPU_W];
		memset(pri, 0, sizeof(pri));
		if (p->regs[CONTROL1] & C1_BG)
			draw_background(p, pri);
		else {
			const uint16_t v = gray_emph(p, p->back_color);
			for (int i = 0; i < PPU_W; i++)
				line[i] = v;
		}
		draw_sprites(p, pri);
	} else {
		uint8_t back = p->back_color;
		if (p->videomem_addr >= 0x3f00)
			back = p->palette_ram[p->videomem_addr & 0x1f];
		const uint16_t v = gray_emph(p, back);
		for (int i = 0; i < PPU_W; i++)
			line[i] = v;
	}
	fine_y_increment(p);
}

int ppu_scanline_tick(ppu2c0x_t *p, int render)
{
	const int blanked = (p->regs[CONTROL1] & (C1_BG | C1_SPR)) == 0;
	int nmi = 0;
	if (p->scanline_cb)
		p->scanline_cb(p->cb_ctx, p->scanline, p->scanline >= p->vblank_first - 1 && p->scanline < p->lines - 1, blanked);
	if (render)
		ppu_render_line(p, p->scanline);
	p->scanline++;
	if (p->scanline == p->vblank_first) {
		p->regs[STATUS] |= ST_VBLANK;
		if (p->regs[CONTROL0] & C0_NMI)
			nmi = 1;
	}
	if (p->scanline == p->lines - 1)
		p->regs[STATUS] &= (uint8_t)~(ST_VBLANK | ST_SPRITE0_HIT | ST_8SPRITES);
	else if (p->scanline == p->lines) {
		if (!blanked)
			p->refresh_data = p->refresh_latch;
		p->scanline = 0;
	}
	return nmi;
}

// ---- the CPU's side ----
uint8_t ppu_read(ppu2c0x_t *p, int offset)
{
	offset &= 7;
	if (p->clone) {
		if (offset == STATUS) {
			if (p->scanline < 31 || p->scanline >= p->vblank_first - 1)
				return (uint8_t)~ST_SPRITE0_HIT;
			return 0xff;
		}
		if (offset == SPRITE_DATA)
			return p->spritebuf[p->regs[SPRITE_ADDRESS]];
	}
	switch (offset) {
	case STATUS:
		if (p->security)
			p->data_latch = (uint8_t)((p->regs[STATUS] & 0xc0) | p->security);
		else
			p->data_latch = (uint8_t)(p->regs[STATUS] | (p->data_latch & 0x1f));
		p->toggle = 0;
		if (p->data_latch & ST_VBLANK)
			p->regs[STATUS] &= 0x60;
		break;
	case SPRITE_DATA:
		p->data_latch = p->spriteram[p->regs[SPRITE_ADDRESS]];
		break;
	case DATA:
		if (p->latch)
			p->latch(p->cb_ctx, p->videomem_addr & 0x3fff);
		if (p->videomem_addr >= 0x3f00) {
			p->data_latch = ppu_readbyte(p, p->videomem_addr);
			p->buffered_data = ppu_readbyte(p, p->videomem_addr & 0x2fff);
		} else {
			p->data_latch = p->buffered_data;
			p->buffered_data = ppu_readbyte(p, p->videomem_addr);
		}
		p->videomem_addr += (uint32_t)p->add;
		break;
	default:
		break;
	}
	return p->data_latch;
}

void ppu_write(ppu2c0x_t *p, int offset, uint8_t data)
{
	offset &= 7;
	if (p->clone) {
		switch (offset) {
		case CONTROL0:
			data &= 0x01 | C0_INC | C0_NMI;
			data |= C0_CHR_SELECT;
			break;
		case CONTROL1:
		case SPRITE_ADDRESS:
			return;
		case SPRITE_DATA:
			p->spritebuf[p->regs[SPRITE_ADDRESS]] = data;
			p->regs[SPRITE_ADDRESS]++;
			return;
		case SCROLL:
			if (p->toggle)
				data = 0;
			break;
		case ADDRESS:
			if (p->toggle)
				p->videomem_addr = (p->videomem_addr & 0xff00) | data;
			else
				p->videomem_addr = (p->videomem_addr & 0x00ff) | ((uint32_t)data << 8);
			p->toggle = !p->toggle;
			return;
		}
	}
	if (p->security && !(offset & 6))
		offset ^= 1;
	switch (offset) {
	case CONTROL0:
		p->regs[CONTROL0] = data;
		p->refresh_latch &= 0x73ff;
		p->refresh_latch |= (data & 3) << 10;
		p->tile_page_hi = (data & C0_CHR_SELECT) != 0;
		p->sprite_page_hi = (data & C0_SPR_SELECT) != 0;
		p->add = (data & C0_INC) ? 32 : 1;
		break;
	case CONTROL1:
		p->regs[CONTROL1] = data;
		break;
	case SPRITE_ADDRESS:
		p->regs[SPRITE_ADDRESS] = data;
		break;
	case SPRITE_DATA:
		if (p->scanline > BOTTOM_VISIBLE || !(p->regs[CONTROL1] & (C1_BG | C1_SPR))) {
			p->spriteram[p->regs[SPRITE_ADDRESS]] = data;
			p->regs[SPRITE_ADDRESS]++;
		}
		break;
	case SCROLL:
		if (p->toggle) {
			p->refresh_latch &= 0x0c1f;
			p->refresh_latch |= (data & 0xf8) << 2;
			p->refresh_latch |= (data & 0x07) << 12;
		} else {
			p->refresh_latch &= 0xffe0 & 0x7fff;
			p->refresh_latch |= (data & 0xf8) >> 3;
			p->x_fine = data & 7;
		}
		p->toggle = !p->toggle;
		break;
	case ADDRESS:
		if (p->toggle) {
			p->refresh_latch &= 0xff00 & 0x7fff;
			p->refresh_latch |= data;
			p->refresh_data = p->refresh_latch;
			p->videomem_addr = (uint32_t)p->refresh_latch;
		} else {
			p->refresh_latch &= 0x00ff;
			p->refresh_latch |= (data & (0x3fff >> 8)) << 8;
		}
		p->toggle = !p->toggle;
		break;
	case DATA:
		if (p->latch)
			p->latch(p->cb_ctx, p->videomem_addr & 0x3fff);
		writebyte(p, p->videomem_addr & 0x3fff, data);
		p->videomem_addr += (uint32_t)p->add;
		break;
	default:
		break;
	}
	p->data_latch = data;
}
