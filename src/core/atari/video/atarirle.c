/*  Atari RLE motion objects. Ported from MAME src/mame/atari/atarirle.cpp, atarirle.h (BSD-3-Clause,
    copyright-holders: Aaron Giles).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "atarirle.h"

#include <stdlib.h>
#include <string.h>

static int round_to_powerof2(int value)
{
	int log = 0;
	if (value == 0)
		return 1;
	while ((value >>= 1) != 0)
		log++;
	return 1 << (log + 1);
}

static void param_set(arle_param *p, const uint16_t input[8])
{
	int word = -1;
	for (int i = 0; i < 8; i++)
		if (input[i]) {
			if (word < 0)
				word = i;
			else
				break;   // (MAME: invalid, more than one word)
		}
	if (word < 0) {
		p->word = p->shift = p->mask = 0;
		return;
	}
	p->word = (uint16_t)word;
	p->shift = 0;
	uint16_t temp = input[word];
	while (!(temp & 1)) {
		p->shift++;
		temp >>= 1;
	}
	p->mask = temp;
}

static inline int extract(const arle_t *m, const arle_param *p, int offset)
{
	return (m->ram[(offset + p->word) & 0x7ff] >> p->shift) & p->mask;
}

static void build_rle_tables(arle_t *m)
{
	m->rle_table[0] = &m->rle_table_data[0x000];
	m->rle_table[1] = &m->rle_table_data[0x100];
	m->rle_table[2] = m->rle_table[3] = &m->rle_table_data[0x200];
	m->rle_table[4] = m->rle_table[6] = &m->rle_table_data[0x300];
	m->rle_table[5] = m->rle_table[7] = &m->rle_table_data[0x400];
	m->rle_bpp[0] = 4;
	m->rle_bpp[1] = m->rle_bpp[2] = m->rle_bpp[3] = 5;
	m->rle_bpp[4] = m->rle_bpp[5] = m->rle_bpp[6] = m->rle_bpp[7] = 6;
	for (int i = 0; i < 256; i++)   // 4bpp
		m->rle_table[0][i] = (uint16_t)((((i & 0xf0) + 0x10) << 4) | (i & 0x0f));
	for (int i = 0; i < 256; i++)   // 5bpp
		m->rle_table[2][i] = (uint16_t)((((i & 0xe0) + 0x20) << 3) | (i & 0x1f));
	for (int i = 0; i < 256; i++)   // the special 5bpp
		m->rle_table[1][i] = (i & 0x0f) == 0 ? (uint16_t)((((i & 0xf0) + 0x10) << 4) | (i & 0x0f))
		                                     : (uint16_t)((((i & 0xe0) + 0x20) << 3) | (i & 0x1f));
	for (int i = 0; i < 256; i++)   // 6bpp
		m->rle_table[5][i] = (uint16_t)((((i & 0xc0) + 0x40) << 2) | (i & 0x3f));
	for (int i = 0; i < 256; i++)   // the special 6bpp
		m->rle_table[4][i] = (i & 0x0f) == 0 ? (uint16_t)((((i & 0xf0) + 0x10) << 4) | (i & 0x0f))
		                                     : (uint16_t)((((i & 0xc0) + 0x40) << 2) | (i & 0x3f));
}

static int count_objects(const arle_t *m)
{
	int lowest_address = (int)m->romwords;
	for (int objoffset = 0; objoffset < lowest_address; objoffset += 4) {
		const int offset = ((m->rom[objoffset + 2] & 0xff) << 16) | m->rom[objoffset + 3];
		if (offset > objoffset && offset < lowest_address)
			lowest_address = offset;
	}
	return lowest_address / 4;
}

static void prescan_rle(arle_t *m, int which)
{
	arle_info *info = &m->info[which];
	uint16_t *rom = (uint16_t *)m->rom;
	uint16_t *base = &rom[which * 4];
	const uint16_t *end = rom + m->romwords;
	info->xoffs = (int16_t)base[0];
	info->yoffs = (int16_t)base[1];
	const int flags = base[2];
	info->bpp = m->rle_bpp[(flags >> 8) & 7];
	const uint16_t *table = info->table = m->rle_table[(flags >> 8) & 7];
	const int offset = ((base[2] & 0xff) << 16) | base[3];
	if (offset < which * 4 || offset >= (int)m->romwords) {
		info->data = NULL;
		return;
	}
	info->data = base = &rom[offset];
	int width = 0, height;
	for (height = 0; height < 1024 && base < end; height++) {
		int tempwidth = 0;
		int entry_count = *base++;
		if (entry_count & 0x8000) {   // inverted: changed in the ROM data so as not to do it again at runtime
			entry_count ^= 0xffff;
			base[-1] ^= 0xffff;
		}
		if (entry_count == 0)
			break;
		while (entry_count-- && base < end) {
			const int word = *base++;
			tempwidth += table[word & 0xff] >> 8;
			tempwidth += table[word >> 8] >> 8;
		}
		if (tempwidth > width)
			width = tempwidth;
	}
	info->width = (int16_t)width;
	info->height = (int16_t)height;
}

int arle_init(arle_t *m, const arle_config *c, uint16_t *rom, uint32_t romwords, uint16_t *ram, int w, int h)
{
	memset(m, 0, sizeof(*m));
	m->c = *c;
	m->rom = rom;
	m->romwords = romwords;
	m->ram = ram;
	m->w = w;
	m->h = h;
	build_rle_tables(m);
	param_set(&m->codem, c->code);
	param_set(&m->colorm, c->color);
	param_set(&m->xposm, c->xpos);
	param_set(&m->yposm, c->ypos);
	param_set(&m->scalem, c->scale);
	param_set(&m->hflipm, c->hflip);
	param_set(&m->orderm, c->order);
	param_set(&m->priom, c->priority);
	param_set(&m->vramm, c->vram);
	(void)round_to_powerof2;
	m->objectcount = count_objects(m);
	m->clip_l = 0;
	m->clip_r = w - 1;
	m->clip_t = 0;
	m->clip_b = h - 1;
	if (c->rightclip != 0) {
		m->clip_l = c->leftclip;
		m->clip_r = c->rightclip;
	}
	for (uint32_t sumchunk = 0; sumchunk < romwords * 2 / 0x20000 && sumchunk < 256; sumchunk++) {
		const uint16_t *csbase = &rom[0x10000 * sumchunk];
		int cursum = 0;
		for (int word = 0; word < 0x10000; word++)
			cursum += *csbase++;
		m->checksums[sumchunk] = (uint16_t)cursum;
	}
	m->info = (arle_info *)calloc((size_t)(m->objectcount ? m->objectcount : 1), sizeof(arle_info));
	const int ntarget = m->vramm.mask ? 2 : 1;
	for (int t = 0; t < ntarget; t++)
		for (int f = 0; f < 2; f++)
			m->vram[t][f] = (uint16_t *)calloc((size_t)(w * h), sizeof(uint16_t));
	if (!m->info || !m->vram[0][0] || !m->vram[0][1] || (ntarget > 1 && (!m->vram[1][0] || !m->vram[1][1]))) {
		arle_exit(m);
		return -1;
	}
	for (int objnum = 0; objnum < m->objectcount; objnum++)
		prescan_rle(m, objnum);
	m->partial_scanline = -1;
	return 0;
}

void arle_exit(arle_t *m)
{
	free(m->info);
	m->info = NULL;
	for (int t = 0; t < 2; t++)
		for (int f = 0; f < 2; f++) {
			free(m->vram[t][f]);
			m->vram[t][f] = NULL;
		}
}

void arle_reset(arle_t *m)
{
	for (int t = 0; t < 2; t++)
		for (int f = 0; f < 2; f++)
			if (m->vram[t][f])
				memset(m->vram[t][f], 0, (size_t)(m->w * m->h) * sizeof(uint16_t));
	m->control_bits = 0;
	m->command = 0;
	m->partial_scanline = -1;
}

static void fill_rows(arle_t *m, int frame, int top, int bottom)   // the cliprect's rows [top, bottom] erased
{
	if (top < m->clip_t)
		top = m->clip_t;
	if (bottom > m->clip_b)
		bottom = m->clip_b;
	for (int t = 0; t < 2; t++) {
		uint16_t *bm = m->vram[t][frame];
		if (!bm || (t && !m->vramm.mask))
			continue;
		for (int y = top; y <= bottom; y++)
			memset(bm + y * m->w + m->clip_l, 0, (size_t)(m->clip_r - m->clip_l + 1) * sizeof(uint16_t));
	}
}

static void compute_checksum(arle_t *m)
{
	int reqsums = m->ram[0] + 1;
	if (reqsums > 256)
		reqsums = 256;
	for (int i = 0; i < reqsums; i++)
		m->ram[i] = m->checksums[i];
}

static void draw_rle_zoom(arle_t *m, uint16_t *bm, const arle_info *info, uint32_t palette, int sx, int sy, int scalex,
                          int scaley)
{
	int scaled_width = (scalex * info->width + 0x7fff) >> 16;
	int scaled_height = (scaley * info->height + 0x7fff) >> 16;
	if (scaled_width == 0) scaled_width = 1;
	if (scaled_height == 0) scaled_height = 1;
	const int dx = (info->width << 16) / scaled_width;
	const int dy = (info->height << 16) / scaled_height;
	int ex = sx + scaled_width - 1;
	int ey = sy + scaled_height - 1;
	int sourcey = dy / 2;
	int pixels_to_skip = 0, xclipped = 0;
	if (sx < m->clip_l)
		pixels_to_skip = m->clip_l - sx, xclipped = 1;
	if (sx > m->clip_r)
		return;
	if (ex > m->clip_r)
		ex = m->clip_r, xclipped = 1;
	else if (ex < m->clip_l)
		return;
	if (sy < m->clip_t) {
		sourcey += (m->clip_t - sy) * dy;
		sy = m->clip_t;
	} else if (sy > m->clip_b)
		return;
	if (ey > m->clip_b)
		ey = m->clip_b;
	else if (ey < m->clip_t)
		return;
	const uint16_t *row_start = info->data;
	const uint16_t *table = info->table;
	int current_row = 0;
	for (int y = sy; y <= ey; y++, sourcey += dy) {
		uint16_t *dest = bm + y * m->w + sx;   // (sx may be left of the clip: dest only moves there)
		int sourcex = dx / 2, rle_end = 0;
		for (; current_row != (sourcey >> 16); current_row++)
			row_start += 1 + *row_start;
		const uint16_t *base = row_start;
		const int entry_count = *base++;
		if (!xclipped) {
			for (int entry = 0; entry < entry_count; entry++) {
				const int word = *base++;
				for (int half = 0; half < 2; half++) {
					const int count = table[half ? word >> 8 : word & 0xff];
					int value = count & 0xff;
					rle_end += (count & 0xff00) << 8;
					if (value) {
						value += (int)palette;
						while (sourcex < rle_end)
							*dest++ = (uint16_t)value, sourcex += dx;
					} else {
						while (sourcex < rle_end)
							dest++, sourcex += dx;
					}
				}
			}
		} else {
			const uint16_t *end = bm + y * m->w + ex;
			int to_be_skipped = pixels_to_skip;
			for (int entry = 0; entry < entry_count && dest <= end; entry++) {
				const int word = *base++;
				for (int half = 0; half < 2; half++) {
					const int count = table[half ? word >> 8 : word & 0xff];
					int value = count & 0xff;
					rle_end += (count & 0xff00) << 8;
					if (to_be_skipped) {
						while (to_be_skipped && sourcex < rle_end)
							dest++, sourcex += dx, to_be_skipped--;
						if (to_be_skipped)
							continue;
					}
					if (value) {
						value += (int)palette;
						while (sourcex < rle_end && dest <= end)
							*dest++ = (uint16_t)value, sourcex += dx;
					} else {
						while (sourcex < rle_end)
							dest++, sourcex += dx;
					}
				}
			}
		}
	}
}

static void draw_rle_zoom_hflip(arle_t *m, uint16_t *bm, const arle_info *info, uint32_t palette, int sx, int sy,
                                int scalex, int scaley)
{
	int scaled_width = (scalex * info->width + 0x7fff) >> 16;
	int scaled_height = (scaley * info->height + 0x7fff) >> 16;
	if (scaled_width == 0) scaled_width = 1;
	if (scaled_height == 0) scaled_height = 1;
	const int dx = (info->width << 16) / scaled_width;
	const int dy = (info->height << 16) / scaled_height;
	int ex = sx + scaled_width - 1;
	int ey = sy + scaled_height - 1;
	int sourcey = dy / 2;
	int pixels_to_skip = 0, xclipped = 0;
	if (sx < m->clip_l)
		sx = m->clip_l, xclipped = 1;
	if (sx > m->clip_r)
		return;
	if (ex > m->clip_r)
		pixels_to_skip = ex - m->clip_r, xclipped = 1;
	else if (ex < m->clip_l)
		return;
	if (sy < m->clip_t) {
		sourcey += (m->clip_t - sy) * dy;
		sy = m->clip_t;
	} else if (sy > m->clip_b)
		return;
	if (ey > m->clip_b)
		ey = m->clip_b;
	else if (ey < m->clip_t)
		return;
	const uint16_t *row_start = info->data;
	const uint16_t *table = info->table;
	int current_row = 0;
	for (int y = sy; y <= ey; y++, sourcey += dy) {
		uint16_t *dest = bm + y * m->w + ex;   // (ex may be right of the clip: dest only moves there)
		int sourcex = dx / 2, rle_end = 0;
		for (; current_row != (sourcey >> 16); current_row++)
			row_start += 1 + *row_start;
		const uint16_t *base = row_start;
		const int entry_count = *base++;
		if (!xclipped) {
			for (int entry = 0; entry < entry_count; entry++) {
				const int word = *base++;
				for (int half = 0; half < 2; half++) {
					const int count = table[half ? word >> 8 : word & 0xff];
					int value = count & 0xff;
					rle_end += (count & 0xff00) << 8;
					if (value) {
						value += (int)palette;
						while (sourcex < rle_end)
							*dest-- = (uint16_t)value, sourcex += dx;
					} else {
						while (sourcex < rle_end)
							dest--, sourcex += dx;
					}
				}
			}
		} else {
			const uint16_t *start = bm + y * m->w + sx;
			int to_be_skipped = pixels_to_skip;
			for (int entry = 0; entry < entry_count && dest >= start; entry++) {
				const int word = *base++;
				for (int half = 0; half < 2; half++) {
					const int count = table[half ? word >> 8 : word & 0xff];
					int value = count & 0xff;
					rle_end += (count & 0xff00) << 8;
					if (to_be_skipped) {
						while (to_be_skipped && sourcex < rle_end)
							dest--, sourcex += dx, to_be_skipped--;
						if (to_be_skipped)
							continue;
					}
					if (value) {
						value += (int)palette;
						while (sourcex < rle_end && dest >= start)
							*dest-- = (uint16_t)value, sourcex += dx;
					} else {
						while (sourcex < rle_end)
							dest--, sourcex += dx;
					}
				}
			}
		}
	}
}

static void draw_rle(arle_t *m, uint16_t *bm, int code, int color, int hflip, int x, int y, int xscale, int yscale)
{
	const arle_info *info = &m->info[code];
	if (!info->data)
		return;
	int scaled_xoffs = (xscale * info->xoffs) >> 12;
	const int scaled_yoffs = (yscale * info->yoffs) >> 12;
	if (hflip)
		scaled_xoffs = ((xscale * info->width) >> 12) - scaled_xoffs;
	x -= scaled_xoffs;
	y -= scaled_yoffs;
	const uint32_t palettebase = (uint32_t)(m->c.palettebase + color);
	if (!hflip)
		draw_rle_zoom(m, bm, info, palettebase, x, y, xscale << 4, yscale << 4);
	else
		draw_rle_zoom_hflip(m, bm, info, palettebase, x, y, xscale << 4, yscale << 4);
}

static void sort_and_render(arle_t *m)
{
	int16_t head[256], next[256];
	for (int i = 0; i < 256; i++)
		head[i] = -1;
	for (int objnum = 0; objnum < 256; objnum++) {   // (each order's list: the later objects first)
		const int order = extract(m, &m->orderm, objnum * 8);
		next[objnum] = head[order];
		head[order] = (int16_t)objnum;
	}
	const int bitmap_index = (~m->control_bits & ARLE_CONTROL_FRAME) >> 2;
	for (int order = 1; order < 256; order++)
		for (int cur = head[order]; cur >= 0; cur = next[cur]) {
			const int entry = cur * 8;
			const int scale = extract(m, &m->scalem, entry);
			const int code = extract(m, &m->codem, entry);
			if (scale > 0 && code < m->objectcount) {
				const int hflip = extract(m, &m->hflipm, entry);
				int color = extract(m, &m->colorm, entry);
				const int priority = extract(m, &m->priom, entry);
				int x = extract(m, &m->xposm, entry);
				int y = extract(m, &m->yposm, entry);
				const int which = extract(m, &m->vramm, entry);
				if (x & ((m->xposm.mask + 1) >> 1))
					x = (int16_t)(x | ~m->xposm.mask);
				if (y & ((m->yposm.mask + 1) >> 1))
					y = (int16_t)(y | ~m->yposm.mask);
				x += m->clip_l;
				color = (color << 4) | (priority << ARLE_PRIORITY_SHIFT);
				uint16_t *bm = m->vram[which & 1][bitmap_index];
				if (bm)
					draw_rle(m, bm, code, color, hflip, x, y, scale, scale);
			}
		}
}

void arle_control_write(arle_t *m, uint8_t data, int scanline)
{
	const int oldbits = m->control_bits;
	if (oldbits == data)
		return;
	if (m->update_partial)
		m->update_partial(scanline);
	if (oldbits & ARLE_CONTROL_ERASE)   // erase the front map
		fill_rows(m, (oldbits & ARLE_CONTROL_FRAME) >> 2, m->partial_scanline + 1, scanline);
	m->control_bits = data;
	if (!(oldbits & ARLE_CONTROL_MOGO) && (data & ARLE_CONTROL_MOGO)) {   // a render on the rising edge
		if (m->command == ARLE_COMMAND_DRAW)
			sort_and_render(m);
		else if (m->command == ARLE_COMMAND_CHECKSUM)
			compute_checksum(m);
	}
	m->partial_scanline = scanline;
}

void arle_vblank(arle_t *m)
{
	if (m->control_bits & ARLE_CONTROL_ERASE)   // erase to the end of the screen
		fill_rows(m, (m->control_bits & ARLE_CONTROL_FRAME) >> 2, m->partial_scanline + 1, m->clip_b);
	m->partial_scanline = -1;
}
