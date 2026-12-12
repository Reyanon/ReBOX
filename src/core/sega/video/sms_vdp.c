/*  Sega 315-5124 (Master System VDP), mode 4. Ported from MAME src/devices/video/315_5124.cpp (BSD-3-Clause,
    copyright-holders: Sverre Andreas Lindvik, Wilbert Pol, Charles MacDonald, Enik Land).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "sms_vdp.h"

#include <string.h>

#define STATUS_VINT   0x80
#define STATUS_SPROVR 0x40
#define STATUS_SPRCOL 0x20
#define PRIORITY_BIT  0x1000
#define BIT(v, n) (((v) >> (n)) & 1)

// line_315_5124: VINT, VINT_FLAG, HINT, NMI, XSCROLL, VCOUNT_CHANGE, SPROVR, SPRCOL_BASE
// (the 315-5313's mode 4: line_315_5313_mode4)
#define VINT_FLAG_HPOS (v->md ? 26 : 24)
#define HINT_HPOS (v->md ? 27 : 26)
#define XSCROLL_HPOS (v->md ? 25 : 21)
#define VCOUNT_CHANGE_HPOS (v->md ? 28 : 23)
#define SPROVR_HPOS (v->md ? 26 : 24)
#define SPRCOL_BASEHPOS (v->md ? 37 : 59)
#define DISPLAY_DISABLED_HPOS 24
#define ACTIVE_V 192
#define BOTTOM_BORDER 24
#define MAX_ZOOM_H 4
#define NOMASK (v->md || v->a5246)   // (the 315-5246 and the 315-5313: the table addresses not masked)
#define MAX_ZOOM_V 8

// planar to chunky: byte px of s_expand[b] = bit (7 - px) of b (a tile row's 4 planes give 8 pens at once)
static uint64_t s_expand[256];
static void expand_init(void)
{
	if (s_expand[255])
		return;
	for (int b = 0; b < 256; b++) {
		uint64_t e = 0;
		for (int px = 0; px < 8; px++)
			e |= (uint64_t)BIT(b, 7 - px) << (px * 8);
		s_expand[b] = e;
	}
}
static inline uint64_t row_pens(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3)
{
	return s_expand[b0] | s_expand[b1] << 1 | s_expand[b2] << 2 | s_expand[b3] << 3;
}

static void select_display_mode(smsvdp_t *v)
{
	if (v->md) {   // (mode 5 is the Mega Drive's own: not drawn here)
		v->vdp_mode = BIT(v->reg[1], 2) ? 5 : 4;
		return;
	}
	const int M1 = BIT(v->reg[1], 4), M2 = BIT(v->reg[0], 1), M3 = BIT(v->reg[1], 3), M4 = BIT(v->reg[0], 2);
	if (M4)
		v->vdp_mode = 4;
	else if (!M1 && !M2 && !M3) v->vdp_mode = 0;
	else if (M1 && !M2 && !M3) v->vdp_mode = 1;
	else if (!M1 && M2 && !M3) v->vdp_mode = 2;
	else if (!M1 && !M2 && M3) v->vdp_mode = 3;
}

void smsvdp_reset(smsvdp_t *v)
{
	uint8_t *vram = v->vram;
	const uint8_t md = v->md, a5246 = v->a5246;
	memset(v, 0, sizeof(*v));
	v->vram = vram;
	v->md = md;
	v->a5246 = a5246;
	v->reg[2] = 0x0e;
	v->reg[0x0a] = 0xff;
	v->status = v->pending_status = (uint8_t)~(STATUS_VINT | STATUS_SPROVR | STATUS_SPRCOL);
	v->n_int = 1;
	select_display_mode(v);
	expand_init();
}

static void check_pending_flags(smsvdp_t *v, int hpos)
{
	if (!(v->pending_status & (STATUS_VINT | STATUS_SPROVR | STATUS_SPRCOL)) && !v->pending_hint)
		return;
	if (v->pending_hint && hpos >= HINT_HPOS) {
		v->pending_hint = 0;
		v->hint_occurred = 1;
	}
	if ((v->pending_status & STATUS_VINT) && hpos >= VINT_FLAG_HPOS) {
		v->pending_status &= (uint8_t)~STATUS_VINT;
		v->status |= STATUS_VINT;
	}
	if ((v->pending_status & STATUS_SPROVR) && hpos >= SPROVR_HPOS) {
		v->pending_status &= (uint8_t)~STATUS_SPROVR;
		v->status |= STATUS_SPROVR;
		v->status &= v->pending_status | (STATUS_VINT | STATUS_SPROVR | STATUS_SPRCOL);
		v->pending_status |= (uint8_t)~(STATUS_VINT | STATUS_SPROVR | STATUS_SPRCOL);
	}
	if ((v->pending_status & STATUS_SPRCOL) && hpos >= v->pending_sprcol_x) {
		v->pending_status &= (uint8_t)~STATUS_SPRCOL;
		v->status |= STATUS_SPRCOL;
		v->pending_sprcol_x = 0;
	}
}

void smsvdp_line_end(smsvdp_t *v) { check_pending_flags(v, SMSVDP_WIDTH - 1); }

uint8_t smsvdp_data_r(smsvdp_t *v)
{
	const uint8_t t = v->buffer;
	v->pending_ctrl = 0;
	v->buffer = v->vram[v->addr & 0x3fff];
	v->addr++;
	return t;
}

void smsvdp_data_w(smsvdp_t *v, uint8_t d)
{
	v->pending_ctrl = 0;
	if (v->addrmode == 3)
		v->cram[v->addr & 0x1f] = d;
	else
		v->vram[v->addr & 0x3fff] = d;
	if (!v->md)   // (the 315-5313 does not load the buffer on a data write)
		v->buffer = d;
	v->addr++;
}

uint8_t smsvdp_ctrl_r(smsvdp_t *v)
{
	check_pending_flags(v, v->hpos);
	const uint8_t r = v->status;
	v->pending_ctrl = 0;
	v->hint_occurred = 0;
	v->status = (uint8_t)~(STATUS_VINT | STATUS_SPROVR | STATUS_SPRCOL);
	v->n_int = 1;
	return r;
}

static void load_vram_addr(smsvdp_t *v, uint8_t d)
{
	if (v->md) {
		if (v->pending_ctrl)
			v->md_latch = d;
		else
			v->addr = (uint16_t)((d << 8) | v->md_latch);
		return;
	}
	if (v->pending_ctrl)
		v->addr = (uint16_t)((v->addr & 0xff00) | d);
	else
		v->addr = (uint16_t)((d << 8) | (v->addr & 0xff));
}

void smsvdp_ctrl_w(smsvdp_t *v, uint8_t d)
{
	if (!v->pending_ctrl) {
		v->pending_ctrl = 1;
		load_vram_addr(v, d);
		return;
	}
	v->pending_ctrl = 0;
	v->addrmode = (d >> 6) & 3;
	load_vram_addr(v, d);
	switch (v->addrmode) {
	case 0:
		v->buffer = v->vram[v->addr & 0x3fff];
		v->addr++;
		break;
	case 2: {
		const int n = d & (v->md ? 0x1f : 0x0f);
		if (n >= 16)
			break;   // (MAME: the mode stays 2)
		v->reg[n] = (uint8_t)v->addr;
		if (n == 0 || n == 1)
			select_display_mode(v);
		if (n == 1 && v->hpos <= DISPLAY_DISABLED_HPOS)
			v->display_disabled = !BIT(v->reg[1], 6);
		if (n == 8 && v->hpos <= XSCROLL_HPOS)
			v->reg8copy = v->reg[8];
		check_pending_flags(v, v->hpos);
		if ((n == 0 && v->hint_occurred) || (n == 1 && (v->status & STATUS_VINT))) {
			if ((n == 0 && !BIT(v->reg[0], 4)) || (n == 1 && !BIT(v->reg[1], 5)))
				v->n_int = 1;
			else
				v->n_int = 0;
		}
		v->addrmode = 0;
		break;
	}
	default:
		break;
	}
}

uint8_t smsvdp_vcount(smsvdp_t *v)
{
	int vpos = v->vpos;
	if (v->hpos < VCOUNT_CHANGE_HPOS) {
		vpos--;
		if (vpos < 0)
			vpos += SMSVDP_LINES;
	}
	return (uint8_t)(vpos - SMSVDP_ACTIVE_START);
}

void smsvdp_vint(smsvdp_t *v)
{
	if (((v->pending_status & STATUS_VINT) || (v->status & STATUS_VINT)) && BIT(v->reg[1], 5))
		v->n_int = 0;
}

void smsvdp_hint(smsvdp_t *v)
{
	if ((v->pending_hint || v->hint_occurred) && BIT(v->reg[0], 4))
		v->n_int = 0;
}

static void sprite_count_overflow(smsvdp_t *v, int line, int sprite_index)
{
	if (v->md && v->display_disabled)
		return;
	if (!(v->status & STATUS_VINT) && line >= 0 && line < ACTIVE_V) {
		v->pending_status |= STATUS_SPROVR;
		const uint8_t bits = (uint8_t)(sprite_index < 14 ? (sprite_index + 1) / 2 : sprite_index / 2);
		v->pending_status &= bits | (STATUS_VINT | STATUS_SPROVR | STATUS_SPRCOL);
	}
}

static void draw_sprites_mode4(smsvdp_t *v, uint8_t *pal_idx, int *pri, int line, int early);
static void select_sprites(smsvdp_t *v, int line)
{
	v->sprite_count = 0;
	if (v->vdp_mode != 4)
		return;   // (the TMS9918 modes' sprites: not done)
	v->sprite_height = BIT(v->reg[1], 1) ? 16 : 8;
	v->zoom = BIT(v->reg[1], 0) ? 2 : 1;
	const int base = (v->reg[5] << 7) & 0x3f00;
	const int extra = base + (NOMASK ? 0x80 : (0x80 & ((BIT(v->reg[5], 0) << 7) | 0x7f)));
	const int max_zoom_v = v->md ? 0 : MAX_ZOOM_V;
	for (int i = 0; i < 64; i++) {
		int parse_line = line - 1;
		int sy = v->vram[(base + i) & 0x3fff];
		if (sy == 0xd0)
			break;
		if (sy >= 240)
			sy -= 256;
		if (v->zoom > 1 && v->sprite_count < max_zoom_v) {
			parse_line >>= 1;
			sy >>= 1;
		}
		if (parse_line >= sy && parse_line < sy + v->sprite_height) {
			if (v->sprite_count < 8) {
				const int sl = parse_line - sy;
				int sx = v->vram[(extra + (i << 1)) & 0x3fff];
				const int tn = v->vram[(extra + (i << 1) + 1) & 0x3fff];
				int tile = NOMASK ? tn : tn & (((v->reg[6] & 3) << 6) | 0x3f);
				if (BIT(v->reg[0], 3))
					sx -= 8;
				if (BIT(v->reg[6], 2))
					tile += 256;
				if (v->sprite_height == 16)
					tile &= 0x1fe;
				if (sl > 7)
					tile += 1;
				v->sprite_x[v->sprite_count] = (int16_t)sx;
				v->sprite_tile[v->sprite_count] = (uint16_t)tile;
				v->sprite_line[v->sprite_count] = (uint8_t)((sl & 7) << 2);
				v->sprite_count++;
			} else
				sprite_count_overflow(v, line, i);
		}
	}
	if (v->md && v->sprite_count > 0 && !v->display_disabled) {   // (the 315-5313 finds the collision here)
		uint8_t idx[256];
		int pri[256];
		memset(pri, 0, sizeof(pri));
		draw_sprites_mode4(v, idx, pri, line, 1);
	}
}

void smsvdp_line_start(smsvdp_t *v, int vpos)
{
	v->vpos = vpos;
	v->display_disabled = !BIT(v->reg[1], 6);
	v->reg8copy = v->reg[8];
	int limit = SMSVDP_LINES - 3;   // (the bottom blanking)
	if (vpos >= limit) {
		v->line_counter = v->reg[0x0a];
		return;
	}
	limit -= BOTTOM_BORDER;
	if (vpos >= limit) {   // bottom border
		if (vpos == limit) {
			if (v->line_counter == 0) {
				v->line_counter = v->reg[0x0a];
				v->pending_hint = 1;
			} else
				v->line_counter--;
		} else
			v->line_counter = v->reg[0x0a];
		if (vpos == limit + 1)
			v->pending_status |= STATUS_VINT;
		select_sprites(v, vpos - (limit - ACTIVE_V));
		return;
	}
	limit -= ACTIVE_V;
	if (vpos >= limit) {   // active display
		if (vpos == limit)
			v->reg9copy = v->reg[9];
		if (v->line_counter == 0) {
			v->line_counter = v->reg[0x0a];
			v->pending_hint = 1;
		} else
			v->line_counter--;
		select_sprites(v, vpos - limit);
		return;
	}
	limit -= 27;   // top border
	if (vpos >= limit) {
		v->line_counter = v->reg[0x0a];
		select_sprites(v, vpos - (limit + 27));
		return;
	}
	v->line_counter = v->reg[0x0a];
}

static void sprite_collision(smsvdp_t *v, int line, int x, int early)
{
	if (v->md) {   // (only in the pass at the line's start, on the active lines)
		if (early && line >= 0 && line < ACTIVE_V) {
			v->pending_status |= STATUS_SPRCOL;
			v->pending_sprcol_x = SPRCOL_BASEHPOS;
		}
		return;
	}
	if (BIT(v->reg[0], 5) && x < 8)
		return;
	v->pending_status |= STATUS_SPRCOL;
	v->pending_sprcol_x = SPRCOL_BASEHPOS + x;
}

static void draw_mode4(smsvdp_t *v, uint8_t *pal_idx, int *pri, int line)
{
	const int x_scroll = (BIT(v->reg[0], 6) && line < 16) ? 0 : v->reg8copy;
	const int start_col = 32 - (x_scroll >> 3), fine = x_scroll & 7;
	const int name_base = (v->reg[2] << 10) & 0x3800;
	for (int col = 0; col < 32; col++) {
		const int tcol = ((col + start_col) & 0x1f) << 1;
		const int y_scroll = (BIT(v->reg[0], 7) && col > 23) ? 0 : v->reg9copy;
		int name_row = (((line + y_scroll) % 224) >> 3) << 6;
		if (!NOMASK)
			name_row &= ((v->reg[2] & 1) << 10) | 0x3bff;
		const int a = (name_base + name_row + tcol) & 0x3fff;
		const int td = v->vram[a] | v->vram[(a + 1) & 0x3fff] << 8;
		const int t1 = NOMASK ? (td & 0x1ff) : (td & 0x1ff) & ((v->reg[3] << 1) | 1);
		const int t2 = NOMASK ? (td & 0x1ff) : (td & 0x1ff) & (((v->reg[4] & 7) << 6) | 0x3f);
		const int prio = td & PRIORITY_BIT, palsel = BIT(td, 11), vflip = BIT(td, 10), hflip = BIT(td, 9);
		int tl = line - ((7 - (y_scroll & 7)) + 1);
		if (vflip)
			tl = 7 - tl;
		const int r = (tl & 7) << 2;
		const uint8_t b0 = v->vram[((t1 << 5) + r) & 0x3fff], b1 = v->vram[((t1 << 5) + r + 1) & 0x3fff];
		const uint8_t b2 = v->vram[((t2 << 5) + r + 2) & 0x3fff], b3 = v->vram[((t2 << 5) + r + 3) & 0x3fff];
		if (col == 0 && fine > 0 && v->md) {   // (the 315-5313: entry 0 of the next tile's palette)
			for (int x = 0; x < fine; x++) {
				pal_idx[x] = palsel ? 0x10 : 0x00;
				pri[x] = 0;
			}
		} else if (col == 0 && fine > 0) {   // draw_leftmost_pixels_mode4: tile 0x100's plane 1, pixel 4
			const int pl = tl - 1;
			const uint8_t p1 = v->vram[((0x100 << 5) + ((pl & 7) << 2) + 1) & 0x3fff];
			for (int x = 0; x < fine; x++) {
				pal_idx[x] = BIT(p1, 3) ? 0x10 : 0x00;
				pri[x] = 0;
			}
		}
		const uint64_t pens = row_pens(b0, b1, b2, b3);
		const int x0 = fine + (col << 3);
		const uint8_t ps = palsel ? 0x10 : 0;
		for (int px = 0; px < 8; px++) {
			const uint8_t pen = (uint8_t)(pens >> (px * 8));
			const int x = x0 + (hflip ? 7 - px : px);
			if (x < 256) {
				pal_idx[x] = (uint8_t)(pen | ps);
				pri[x] = prio | pen;
			}
		}
	}
}

static void draw_sprites_mode4(smsvdp_t *v, uint8_t *pal_idx, int *pri, int line, int early)
{
	if (v->display_disabled || v->sprite_count == 0)
		return;
	int col_occurred = 0, col_x = 255;
	uint8_t cbuf[256];
	memset(cbuf, 0, sizeof(cbuf));
	for (int s = v->sprite_count - 1; s >= 0; s--) {
		const int sx = v->sprite_x[s], tile = v->sprite_tile[s], pline = v->sprite_line[s];
		const int zoom = (!v->md && s < (v->a5246 ? 8 : MAX_ZOOM_H)) ? v->zoom : 1;
		const int a = (tile << 5) + pline;
		const uint8_t b0 = v->vram[a & 0x3fff], b1 = v->vram[(a + 1) & 0x3fff], b2 = v->vram[(a + 2) & 0x3fff],
		              b3 = v->vram[(a + 3) & 0x3fff];
		const uint64_t pens = row_pens(b0, b1, b2, b3);
		if (!pens)
			continue;
		for (int px = 0; px < 8; px++) {
			const uint8_t pen = (uint8_t)((pens >> (px * 8)) | 0x10);
			if (pen == 0x10)
				continue;
			int x = zoom > 1 ? sx + (px << 1) : sx + px;
			for (int z = 0; z < zoom; z++) {
				x += z;   // (MAME's)
				if (x < 0 || x > 255)
					continue;
				if (!(pri[x] & PRIORITY_BIT) || pri[x] == PRIORITY_BIT) {
					pal_idx[x] = pen;
					pri[x] = pen;
				}
				if (cbuf[x] != 1)
					cbuf[x] = 1;
				else {
					col_occurred = 1;
					if (x < col_x)
						col_x = x;
				}
			}
		}
		if (col_occurred)
			sprite_collision(v, line, col_x, early);
	}
}

int smsvdp_draw(smsvdp_t *v, uint8_t *col, uint8_t *y1)
{
	const int line = v->vpos - SMSVDP_ACTIVE_START;
	if (line < -27 || line >= ACTIVE_V + BOTTOM_BORDER)
		return 0;
	uint8_t idx[256];
	int pri[256];
	const uint8_t backdrop = (uint8_t)((v->vdp_mode == 4 ? 0x10 : 0) + (v->reg[7] & 0x0f));
	if (line < ACTIVE_V) {
		for (int x = 0; x < 256; x++)
			pri[x] = 1;
		if (v->vdp_mode == 4) {
			if (line >= 0)
				draw_mode4(v, idx, pri, line);
			if (line >= -13)
				draw_sprites_mode4(v, idx, pri, line, 0);
		}
	}
	if (line < 0 || line >= ACTIVE_V)
		return 0;
	const uint8_t bcol = v->vdp_mode == 4 ? (uint8_t)(v->cram[backdrop & 0x1f] & 0x3f) : 0;
	const uint8_t by1 = (v->reg[7] & 0x0f) ? 1 : 0;
	if (v->display_disabled || v->vdp_mode != 4) {
		memset(col, bcol, 256);
		memset(y1, by1, 256);
		return 1;
	}
	int x = 0;
	if (BIT(v->reg[0], 5))
		for (; x < 8; x++) {
			col[x] = bcol;
			y1[x] = by1;
		}
	for (; x < 256; x++) {
		col[x] = (uint8_t)(v->cram[idx[x] & 0x1f] & 0x3f);
		y1[x] = (pri[x] & 0x0f) ? 1 : 0;
	}
	return 1;
}
