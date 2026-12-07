/*  The PC Engine video chips: the HuC6270 VDC and the HuC6260 VCE. Ported from MAME src/devices/video/huc6270.cpp and
    huc6260.cpp (BSD-3-Clause, copyright-holders: Wilbert Pol); first written for battlera, moved here for uapce
    (ADR-482). One VDC (64K words of VRAM at most: one background map of 8x8 tiles, 64 sprites of 16x16 to 32x64 read
    into a line buffer, raster / vblank / DMA IRQs) whose pixel stream the VCE turns into 9-bit colours, master clock by
    master clock as MAME's update_events: the driver runs its CPU to a point of the line, then pce_vce_run to it.
    One instance (one game at a time).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "huc6270.h"
#include "../rbx.h"

#include <stdlib.h>
#include <string.h>

// ---------------------------------------------------------------- HuC6270
enum { MAWR, MARR, VxR, CR = 5, RCR, BXR, BYR, MWR, HSR, HDR, VPR, VDW, VCR, DCR, SOUR, DESR, LENR, DVSSR };
enum { V_VSW, V_VDS, V_VDW, V_VCR };
enum { H_HDS, H_HDW, H_HDE, H_HSW };
#define ST_VD 0x20
#define ST_DV 0x10
#define ST_DS 0x08
#define ST_RR 0x04
#define ST_OR 0x02
#define ST_CR 0x01
static uint16_t s_vram_mask = 0xffff;   // (huc6270 set_vram_size: the words - 1; writes / reads past it ignored / 0)
#define VRAM_MASK s_vram_mask

static struct {   // (the layout battlera's save states hold)
	uint16_t mawr, marr, vrr, vwr, cr, rcr, bxr, byr, mwr, hsr, hdr, vpr, vdw, vcr, dcr, sour, desr, lenr, dvssr;
	uint8_t register_index, status, hsync, vsync, vert_state, horz_state, vd_triggered, dvssr_written, dma_enabled;
	uint8_t satb_countdown, irq;
	int32_t vert_to_go, horz_to_go, horz_steps, raster_count, sprites_this_line, sprite_row_index;
	uint16_t byr_latched, bxr_latched, bat_address, bat_address_mask, bat_row, bat_column;
	uint16_t bat_tile_row[8], sat[4 * 64], sprite_row[1024];
	// the VCE
	uint16_t palette[512], address, greyscales, pixels_per_clock, pixel_data, pixel_clock, last_h, last_v, height;
	uint8_t blur, pad;
} s_v;
static uint16_t (*s_vram_hp)[0x10000];
#define s_vram (*s_vram_hp)
static const uint8_t vram_increments[4] = { 1, 32, 64, 128 };

static void (*s_irq_cb)(int state);

static void vdc_irq(int state)
{
	s_v.irq = (uint8_t)state;
	if (s_irq_cb)
		s_irq_cb(state);
}

// a plane byte's 8 bits spread to the low bits of 8 nibbles: bit 7 - i to nibble i (pixel i of the tile row)
static uint32_t s_spread[256];
static void spread_init(void)
{
	for (int b = 0; b < 256; b++) {
		uint32_t v = 0;
		for (int i = 0; i < 8; i++)
			v |= (uint32_t)((b >> (7 - i)) & 1) << (4 * i);
		s_spread[b] = v;
	}
}

// the sprite line buffer's part add_sprite wrote since it was last cleared (not saved: all of it after a load)
static int s_spr_lo, s_spr_hi;
// the sprites' tops and heights from the SAT (select_sprites; not saved: made again after a DMA, a reset or a load)
static uint16_t s_sat_y[64];
static uint8_t s_sat_h[64], s_sat_dirty = 1;
// per raster count, the sprites on that line (bit k: SAT entry k), made with s_sat_y / s_sat_h
#define LINE_SPR_N (0x400 + 64)
static uint64_t s_line_spr[LINE_SPR_N];

// counts for a driver's profile (pce_video_stats): see PCE_ST_*
static uint32_t s_st[PCE_ST_N];

// (ADR-553) the current background tile row as nibbles (pixel i in nibble i) and its palette (bits 4-7): pixel i is
// n ? palette | n : 0 for its nibble n. s_v.bat_tile_row (the saved state's) is made from them for a save and they from it
// after a load (pce_video_state)
static uint32_t s_bpx;
static uint16_t s_btp;
static inline uint16_t tile_px(int i)
{
	const uint32_t n = (s_bpx >> (4 * i)) & 15;
	return (uint16_t)(n ? (s_btp | n) : 0);
}
// the pens of the 512 colours ((palette & 0x1ff) | the greyscale bit), made again where the palette or the greyscales
// change
static uint16_t s_pen[512];
static void pens_all(void)
{
	for (int i = 0; i < 512; i++)
		s_pen[i] = (uint16_t)((s_v.palette[i] & 0x1ff) | s_v.greyscales);
}
static inline void pen_set(int i) { s_pen[i] = (uint16_t)((s_v.palette[i] & 0x1ff) | s_v.greyscales); }

static void fetch_bat_tile_row(void)
{
	s_st[PCE_ST_TILES]++;
	const uint16_t bat_data = s_vram[s_v.bat_address & VRAM_MASK];
	const uint16_t tile_palette = (bat_data >> 8) & 0xf0;
	const uint32_t tile_address = ((uint32_t)(bat_data & 0x0fff) << 4) + s_v.bat_row;
	const uint16_t data1 = s_vram[tile_address & VRAM_MASK], data3 = s_vram[(tile_address + 8) & VRAM_MASK];
	// (the 4 planes: data1's low / high byte, data3's low / high byte; pixel i from bit 7 - i)
	const uint32_t px = s_spread[data1 & 0xff] | s_spread[data1 >> 8] << 1 | s_spread[data3 & 0xff] << 2 |
	                    s_spread[data3 >> 8] << 3;
	// (pixel i: nibble i of px, with the palette when not 0: colour 0 of the background always from palette 0)
	s_bpx = px;
	s_btp = tile_palette;
}

static void add_sprite(int index, int x, int pattern, int line, int flip_x, int palette, int priority, int sat_lsb)
{
	if (s_v.sprites_this_line >= 16)
		return;
	s_st[PCE_ST_SPRITES]++;
	uint32_t b0, b1, b2, b3;
	if (flip_x)
		flip_x = 0x0f;
	if (x < s_spr_lo)
		s_spr_lo = x;
	if (x + 16 > s_spr_hi)
		s_spr_hi = x + 16 < 1024 ? x + 16 : 1024;
	pattern += (line >> 4) << 1;
	const uint32_t pa = ((uint32_t)pattern << 6) + (uint32_t)(line & 0x0f);
	if ((s_v.mwr & 0x0c) == 0x04) {
		b0 = s_vram[(pa + (sat_lsb ? 0x20 : 0x00)) & VRAM_MASK];
		b1 = (uint32_t)s_vram[(pa + (sat_lsb ? 0x30 : 0x10)) & VRAM_MASK] << 1;
		b2 = b3 = 0;
	} else {
		b0 = s_vram[pa & VRAM_MASK];
		b1 = (uint32_t)s_vram[(pa + 0x10) & VRAM_MASK] << 1;
		b2 = (uint32_t)s_vram[(pa + 0x20) & VRAM_MASK] << 2;
		b3 = (uint32_t)s_vram[(pa + 0x30) & VRAM_MASK] << 3;
	}
	// (ADR-506: only the pixels not 0: pixel j from bit 15 - j of the planes; each its own place, so the order does
	// not matter)
	const uint16_t hi = (uint16_t)((priority ? 0x4000 : 0) | (index << 8) | (palette << 4));
	for (uint32_t m = (b0 | b1 >> 1 | b2 >> 2 | b3 >> 3) & 0xffff; m; m &= m - 1) {
		const int q = __builtin_ctz(m), j = 15 - q;
		const uint8_t data = (uint8_t)((b3 >> q & 8) | (b2 >> q & 4) | (b1 >> q & 2) | (b0 >> q & 1));
		const int px = x + (j ^ flip_x);
		if (px < 1024) {
			if (!s_v.sprite_row[px])
				s_v.sprite_row[px] = (uint16_t)(hi | data);
			else if (!(s_v.sprite_row[px] & 0xff00))   // (sprite 0 collision)
				s_v.sprite_row[px] |= 0x8000;
		}
	}
	s_v.sprites_this_line++;
}

static void select_sprites(void)
{
	static const int cgy_table[4] = { 16, 32, 64, 64 };
	s_v.sprites_this_line = 0;
	if (s_spr_lo < s_spr_hi)   // (only what the last line's sprites wrote: the rest is still 0)
		memset(s_v.sprite_row + s_spr_lo, 0, sizeof(s_v.sprite_row[0]) * (size_t)(s_spr_hi - s_spr_lo));
	s_spr_lo = 1024;
	s_spr_hi = 0;
	s_v.sprite_row_index = 0x20;
	if (s_sat_dirty) {   // (each sprite's top and height, made again when the SAT changed)
		memset(s_line_spr, 0, sizeof(s_line_spr));
		for (int k = 0; k < 64; k++) {
			s_sat_y[k] = s_v.sat[4 * k];
			s_sat_h[k] = (uint8_t)cgy_table[(s_v.sat[4 * k + 3] >> 12) & 3];
			// (ADR-506: the raster counts it is on, y + 1 .. y + h: at most 0x3ff + 64)
			for (int d = 0; d < s_sat_h[k]; d++)
				s_line_spr[s_sat_y[k] + 1 + d] |= (uint64_t)1 << k;
		}
		s_sat_dirty = 0;
	}
	// (the sprites on this line, in SAT order; no raster count past the table has any)
	uint64_t on = (unsigned)s_v.raster_count < LINE_SPR_N ? s_line_spr[s_v.raster_count] : 0;
	s_st[PCE_ST_SPR_LINES] += on != 0;
	for (; on; on &= on - 1) {
		const int i = 4 * __builtin_ctzll(on);
		const uint16_t *s = &s_v.sat[i];
		const int cgy = (s[3] >> 12) & 3, height = cgy_table[cgy];
		int line = s_v.raster_count - 1 - s[0];
		const int index = i >> 2, xpos = s[1], palette = s[3] & 0x0f, priority = (s[3] >> 7) & 1;
		const int sat_lsb = s[2] & 1, cgx = (s[3] >> 8) & 1;
		int pattern = s[2] >> 1;
		if (cgy & 1) pattern &= ~0x0002;
		if (cgy & 2) pattern &= ~0x0006;
		if ((s[3] >> 15) & 1)
			line = (height - 1) - line;
		if (cgx) {
			pattern &= ~0x0001;
			if ((s[3] >> 11) & 1) {
				add_sprite(index, xpos, pattern + 1, line, 1, palette, priority, sat_lsb);
				add_sprite(index, xpos + 16, pattern, line, 1, palette, priority, sat_lsb);
			} else {
				add_sprite(index, xpos, pattern, line, 0, palette, priority, sat_lsb);
				add_sprite(index, xpos + 16, pattern + 1, line, 0, palette, priority, sat_lsb);
			}
		} else
			add_sprite(index, xpos, pattern, line, (s[3] >> 11) & 1, palette, priority, sat_lsb);
	}
	if (s_v.sprites_this_line >= 16 && ((s_v.cr >> 1) & 1)) {
		s_v.status |= ST_OR;
		vdc_irq(1);
	}
}

static void handle_vblank(void)
{
	if (s_v.vd_triggered)
		return;
	if ((s_v.cr >> 3) & 1) {
		s_v.status |= ST_VD;
		vdc_irq(1);
	}
	if (s_v.dvssr_written || ((s_v.dcr >> 4) & 1)) {   // the VRAM -> SATB DMA
		for (int i = 0; i < 4 * 64; i += 4) {
			s_v.sat[i + 0] = s_vram[(s_v.dvssr + i + 0) & VRAM_MASK] & 0x03ff;
			s_v.sat[i + 1] = s_vram[(s_v.dvssr + i + 1) & VRAM_MASK] & 0x03ff;
			s_v.sat[i + 2] = s_vram[(s_v.dvssr + i + 2) & VRAM_MASK] & 0x07ff;
			s_v.sat[i + 3] = s_vram[(s_v.dvssr + i + 3) & VRAM_MASK];
		}
		s_v.dvssr_written = 0;
		s_sat_dirty = 1;
		if (s_v.dcr & 1)
			s_v.satb_countdown = 4;
	}
	s_v.vd_triggered = 1;
}

static void next_vert_state(void)
{
	switch (s_v.vert_state) {
	case V_VSW:
		s_v.vert_state = V_VDS;
		s_v.vert_to_go = ((s_v.vpr >> 8) & 0xff) + 2;
		break;
	case V_VDS:
		s_v.vert_state = V_VDW;
		s_v.vert_to_go = (s_v.vdw & 0x1ff) + 1;
		s_v.byr_latched = s_v.byr;
		s_v.vd_triggered = 0;
		break;
	case V_VDW:
		s_v.vert_state = V_VCR;
		s_v.vert_to_go = s_v.vcr & 0xff;
		handle_vblank();
		break;
	case V_VCR:
		s_v.vert_state = V_VSW;
		s_v.vert_to_go = (s_v.vpr & 0x1f) + 1;
		break;
	}
}

static void next_horz_state(void)
{
	switch (s_v.horz_state) {
	case H_HDS: {
		static const int width_shift[4] = { 5, 6, 7, 7 };
		s_v.bxr_latched = s_v.bxr;
		s_v.horz_state = H_HDW;
		s_v.horz_to_go = (s_v.hdr & 0x7f) + 1;
		const int width = width_shift[(s_v.mwr >> 4) & 3];
		const uint16_t v = s_v.byr_latched & (((s_v.mwr >> 6) & 1) ? 0x1ff : 0xff);
		s_v.bat_row = v & 7;
		s_v.bat_address_mask = (uint16_t)((1 << width) - 1);
		s_v.bat_address = (uint16_t)(((v >> 3) << width) | ((s_v.bxr_latched >> 3) & s_v.bat_address_mask));
		s_v.bat_column = s_v.bxr & 7;
		fetch_bat_tile_row();
		break;
	}
	case H_HDW:
		s_v.horz_state = H_HDE;
		s_v.horz_to_go = ((s_v.hdr >> 8) & 0x7f) + 1;
		break;
	case H_HDE:
		s_v.horz_state = H_HSW;
		s_v.horz_to_go = (s_v.hsr & 0x1f) + 1;
		break;
	case H_HSW: {
		s_v.horz_state = H_HDS;
		const int t = (s_v.hsr >> 8) & 0x7f;
		s_v.horz_to_go = (t > 2 ? t : 2) + 1;
		while (s_v.vert_to_go == 0)
			next_vert_state();
		select_sprites();
		break;
	}
	}
	s_v.horz_steps = 0;
}

static uint16_t next_pixel(void)
{
	s_st[PCE_ST_SLOW_PX]++;
	uint16_t data = 0x100;   // (HUC6270_SPRITE)
	if (s_v.vert_state == V_VDW && s_v.horz_state == H_HDW) {
		const uint16_t sr = s_v.sprite_row[s_v.sprite_row_index & 1023];
		const uint8_t sprite_data = sr & 0xff;
		if ((s_v.cr >> 7) & 1) {
			data = tile_px(s_v.bat_column);
			if (sprite_data && ((s_v.cr >> 6) & 1)) {
				if ((sr >> 14) & 1)
					data = 0x100 | sprite_data;
				else if (data == 0)
					data = 0x100 | sprite_data;
			}
		} else if ((s_v.cr >> 6) & 1)
			data = 0x100 | sprite_data;
		s_v.sprite_row_index++;
		if (++s_v.bat_column >= 8) {
			s_v.bat_address = (uint16_t)((s_v.bat_address & ~s_v.bat_address_mask) |
			                             ((s_v.bat_address + 1) & s_v.bat_address_mask));
			s_v.bat_column = 0;
			fetch_bat_tile_row();
		}
		if ((sr >> 15) && (s_v.cr & 1)) {
			s_v.status |= ST_CR;
			vdc_irq(1);
		}
	}
	if (++s_v.horz_steps == 8) {
		s_v.horz_to_go--;
		s_v.horz_steps = 0;
		while (s_v.horz_to_go == 0)
			next_horz_state();
	}
	return data;
}

static void vsync_changed(int state)
{
	if (s_v.vsync != state) {
		if (!state) {
			s_v.vert_state = V_VCR;
			s_v.vert_to_go = 0;
			while (s_v.vert_to_go == 0)
				next_vert_state();
		} else
			handle_vblank();
	}
	s_v.vsync = (uint8_t)state;
}

static void handle_dma(void)
{
	if (!s_v.dma_enabled)
		return;
	const int desr_inc = (s_v.dcr & 8) ? -1 : 1, sour_inc = (s_v.dcr & 4) ? -1 : 1;
	s_st[PCE_ST_DMA] += (uint32_t)s_v.lenr + 1;
	do {   // (the VRAM -> VRAM DMA at once)
		const uint16_t data = s_v.sour <= s_vram_mask ? s_vram[s_v.sour] : 0;
		if (s_v.desr <= s_vram_mask)
			s_vram[s_v.desr] = data;
		s_v.sour = (uint16_t)(s_v.sour + sour_inc);
		s_v.desr = (uint16_t)(s_v.desr + desr_inc);
		s_v.lenr--;
	} while (s_v.lenr != 0xffff);
	if ((s_v.dcr >> 1) & 1) {
		s_v.status |= ST_DV;
		vdc_irq(1);
	}
	s_v.dma_enabled = 0;
}

static void hsync_changed(int state)
{
	if (s_v.hsync != state) {
		if (state) {
			if (s_v.satb_countdown && --s_v.satb_countdown == 0) {
				s_v.status |= ST_DS;
				vdc_irq(1);
			}
			s_v.horz_state = H_HSW;
			s_v.horz_to_go = 0;
			s_v.horz_steps = 0;
			s_v.byr_latched++;
			s_v.raster_count++;
			if (s_v.vert_to_go == 2 && s_v.vert_state == V_VDS)
				s_v.raster_count = 0x40;
			s_v.vert_to_go--;
			while (s_v.horz_to_go == 0)
				next_horz_state();
			handle_dma();
		} else if (s_v.raster_count == s_v.rcr && ((s_v.cr >> 2) & 1)) {
			s_v.status |= ST_RR;
			vdc_irq(1);
		}
	}
	s_v.hsync = (uint8_t)state;
}

uint8_t pce_vdc_read(int offset)
{
	switch (offset & 3) {
	case 0: {
		const uint8_t d = s_v.status;
		s_v.status &= (uint8_t)~(ST_VD | ST_DV | ST_RR | ST_CR | ST_OR | ST_DS);
		vdc_irq(0);
		return d;
	}
	case 2: return (uint8_t)s_v.vrr;
	case 3: {
		const uint8_t d = (uint8_t)(s_v.vrr >> 8);
		if (s_v.register_index == VxR) {
			s_v.marr = (uint16_t)(s_v.marr + vram_increments[(s_v.cr >> 11) & 3]);
			s_v.vrr = s_v.marr <= s_vram_mask ? s_vram[s_v.marr] : 0;
		}
		return d;
	}
	}
	return 0;
}

static void regs_w(int reg, uint16_t data, uint16_t mask)
{
#define COMBINE(r) (r) = (uint16_t)(((r) & ~mask) | (data & mask))
	switch (reg) {
	case MAWR: COMBINE(s_v.mawr); break;
	case MARR: COMBINE(s_v.marr); s_v.vrr = s_v.marr <= s_vram_mask ? s_vram[s_v.marr] : 0; break;
	case VxR:
		COMBINE(s_v.vwr);
		if (mask & 0xff00) {
			if (s_v.mawr <= s_vram_mask)
				s_vram[s_v.mawr] = s_v.vwr;
			s_v.mawr = (uint16_t)(s_v.mawr + vram_increments[(s_v.cr >> 11) & 3]);
		}
		break;
	case CR: COMBINE(s_v.cr); break;
	case RCR: COMBINE(s_v.rcr); s_v.rcr &= 0x3ff; break;
	case BXR: COMBINE(s_v.bxr); s_v.bxr &= 0x3ff; break;
	case BYR: COMBINE(s_v.byr); s_v.byr &= 0x1ff; s_v.byr_latched = s_v.byr; break;
	case MWR: COMBINE(s_v.mwr); break;
	case HSR: COMBINE(s_v.hsr); break;
	case HDR: COMBINE(s_v.hdr); break;
	case VPR: COMBINE(s_v.vpr); break;
	case VDW: COMBINE(s_v.vdw); break;
	case VCR: COMBINE(s_v.vcr); break;
	case DCR: COMBINE(s_v.dcr); break;
	case SOUR: COMBINE(s_v.sour); break;
	case DESR: COMBINE(s_v.desr); break;
	case LENR: COMBINE(s_v.lenr); if (mask & 0xff00) s_v.dma_enabled = 1; break;
	case DVSSR: COMBINE(s_v.dvssr); s_v.dvssr_written = 1; break;
	}
#undef COMBINE
}

void pce_vdc_write(int offset, uint8_t data)
{
	s_st[PCE_ST_VDC_W]++;
	switch (offset & 3) {
	case 0: s_v.register_index = data & 0x1f; break;
	case 2: regs_w(s_v.register_index, data, 0x00ff); break;
	case 3: regs_w(s_v.register_index, (uint16_t)(data << 8), 0xff00); break;
	}
}

// ---------------------------------------------------------------- the VCE (HuC6260)
static uint16_t (*s_bmp_hp)[PCE_VIS_H][PCE_VIS_W];
#define s_bmp (*s_bmp_hp)

uint8_t pce_vce_read(int offset)
{
	switch (offset & 7) {
	case 4: return (uint8_t)s_v.palette[s_v.address];
	case 5: {
		const uint8_t d = (uint8_t)(0xfe | (s_v.palette[s_v.address] >> 8));
		s_v.address = (s_v.address + 1) & 0x1ff;
		return d;
	}
	}
	return 0xff;
}
void pce_vce_write(int offset, uint8_t data)
{
	switch (offset & 7) {
	case 0:
		s_v.greyscales = (uint16_t)((data & 0x80) << 2);
		pens_all();
		s_v.blur = (data >> 2) & 1;
		s_v.pixels_per_clock = (data & 2) ? 2 : (data & 1) ? 3 : 4;
		break;
	case 2: s_v.address = (uint16_t)((s_v.address & 0x100) | data); break;
	case 3: s_v.address = (uint16_t)((s_v.address & 0x0ff) | ((data & 1) << 8)); break;
	case 4:
		s_v.palette[s_v.address] = (uint16_t)((s_v.palette[s_v.address] & 0x100) | data);
		pen_set(s_v.address);
		break;
	case 5:
		s_v.palette[s_v.address] = (uint16_t)((s_v.palette[s_v.address] & 0x0ff) | ((data & 1) << 8));
		pen_set(s_v.address);
		s_v.address = (s_v.address + 1) & 0x1ff;
		break;
	}
}

// a pixel's pen at master clock h of the row (the clocks PCE_VIS_X0 + 4k sampled)
static inline void put_pixel(uint16_t *row, int h, int ppc, uint16_t d)
{
	if (row && h + ppc > PCE_VIS_X0 && h < PCE_VIS_X0 + PCE_VIS_W * 4) {
		const uint16_t pen = s_pen[d & 0x1ff];
		int x = h < PCE_VIS_X0 ? PCE_VIS_X0 : h;
		x = (x + 3) & ~3;
		for (; x < h + ppc && x < PCE_VIS_X0 + PCE_VIS_W * 4; x += 4)
			row[(x - PCE_VIS_X0) >> 2] = pen;
	}
}

// n whole pixels from master clock h (no event among them): next_pixel's work a horizontal state's run at a time
// (the same VDC steps and pixels); returns the clock after them
static int pixels(int h, int n, int ppc, uint16_t *row)
{
	while (n > 0) {
		const int left = (s_v.horz_to_go - 1) * 8 + (8 - s_v.horz_steps);   // (pixels to the state's end)
		if (left <= 0 || left > 8 * 0x10000) {   // (not a count from next_horz_state)
			put_pixel(row, h, ppc, next_pixel());
			h += ppc;
			n--;
			continue;
		}
		const int c = n < left ? n : left;
		if (s_v.vert_state == V_VDW && s_v.horz_state == H_HDW) {
			const int bg = (s_v.cr >> 7) & 1, spr = (s_v.cr >> 6) & 1, ccr = s_v.cr & 1;
			// (4 clocks a pixel from a sampled clock, all on the row: a pixel a bitmap pen)
			uint16_t *out = row && ppc == 4 && !(h & 3) && h >= PCE_VIS_X0 && h + c * 4 <= PCE_VIS_X0 + PCE_VIS_W * 4
			              ? row + ((h - PCE_VIS_X0) >> 2) : NULL;
			// (a tile row's pixels at a time: the next row fetched after them, as next_pixel does after its last one;
			// nothing in a pixel reads what the fetch or the collision IRQ changes)
			for (int i = 0; i < c;) {
				int run = 8 - s_v.bat_column;
				if (run > c - i)
					run = c - i;
				const int si = s_v.sprite_row_index, a = si & 1023;
				int none = 0;
				if (out && a + run <= 1024) {
					none = a + run <= s_spr_lo || a >= s_spr_hi;
					if (!none && run == 8) {   // (ADR-521: the 8 words as two 64-bit loads)
						uint64_t q0, q1;
						memcpy(&q0, &s_v.sprite_row[a], 8);
						memcpy(&q1, &s_v.sprite_row[a + 4], 8);
						none = !(q0 | q1);
					} else if (!none) {   // (in the written part: its words there all 0 all the same)
						uint16_t any = 0;
						for (int j = 0; j < run; j++)
							any |= s_v.sprite_row[a + j];
						none = !any;
					}
				}
				if (none && bg && run == 8) {   // (ADR-521: a whole tile row, unrolled: the loop's exit mispredicted)
					uint16_t *o = out + i;
					const uint32_t px = s_bpx, tp = s_btp;
					if (!px) {   // (ADR-553: a blank tile row, colour 0)
						const uint16_t pen = s_pen[0];
						o[0] = o[1] = o[2] = o[3] = o[4] = o[5] = o[6] = o[7] = pen;
					} else {   // (ADR-553: the pens straight from the nibbles)
#define PX(k) (((px >> (4 * (k))) & 15) ? s_pen[tp | ((px >> (4 * (k))) & 15)] : s_pen[0])
						o[0] = PX(0);
						o[1] = PX(1);
						o[2] = PX(2);
						o[3] = PX(3);
						o[4] = PX(4);
						o[5] = PX(5);
						o[6] = PX(6);
						o[7] = PX(7);
#undef PX
					}
					h += 8 * ppc;
				} else if (none) {
					// (no sprite pixel there: the sprite line buffer's words are 0, so the background or colour 0x100)
					if (bg) {
						const int b = s_v.bat_column;
						for (int j = 0; j < run; j++)
							out[i + j] = s_pen[tile_px(b + j)];
					} else {   // (ADR-553: the background off, one pen)
						const uint16_t pen = s_pen[0x100];
						for (int j = 0; j < run; j++)
							out[i + j] = pen;
					}
					h += run * ppc;
				} else {
				const int b = s_v.bat_column;
				for (int j = 0; j < run; j++, h += ppc) {
					const uint16_t sr = s_v.sprite_row[(si + j) & 1023];
					const uint8_t sprite_data = sr & 0xff;
					uint16_t data = 0x100;
					if (bg) {
						data = tile_px(b + j);
						if (sprite_data && spr && (((sr >> 14) & 1) || data == 0))
							data = 0x100 | sprite_data;
					} else if (spr)
						data = 0x100 | sprite_data;
					if ((sr >> 15) && ccr) {
						s_v.status |= ST_CR;
						vdc_irq(1);
					}
					if (out)
						out[i + j] = s_pen[data & 0x1ff];
					else
						put_pixel(row, h, ppc, data);
				}
				}
				s_v.sprite_row_index = si + run;
				s_v.bat_column = (uint16_t)(s_v.bat_column + run);
				i += run;
				if (s_v.bat_column >= 8) {
					s_v.bat_address = (uint16_t)((s_v.bat_address & ~s_v.bat_address_mask) |
					                             ((s_v.bat_address + 1) & s_v.bat_address_mask));
					s_v.bat_column = 0;
					fetch_bat_tile_row();
				}
			}
		} else {
			if (row && h + c * ppc > PCE_VIS_X0 && h < PCE_VIS_X0 + PCE_VIS_W * 4) {   // (the sprite colour 0)
				const uint16_t pen = s_pen[0x100];
				int x = h < PCE_VIS_X0 ? PCE_VIS_X0 : h;
				x = (x + 3) & ~3;
				for (; x < h + c * ppc && x < PCE_VIS_X0 + PCE_VIS_W * 4; x += 4)
					row[(x - PCE_VIS_X0) >> 2] = pen;
			}
			h += c * ppc;
		}
		const int t = s_v.horz_steps + c;
		s_v.horz_to_go -= t >> 3;
		s_v.horz_steps = t & 7;
		while (s_v.horz_to_go == 0)
			next_horz_state();
		n -= c;
	}
	return h;
}

// the VCE's master clocks up to h_end (exclusive) of the current line: pixels, hsync / vsync (stepped a pixel clock
// or up to the next event at a time; the same pixels as MAME's clock by clock)
void pce_vce_run(int h_end)
{
	int h = s_v.last_h, v = s_v.last_v;
	const int ppc = s_v.pixels_per_clock;
	while (h < h_end) {
		const int ev = h < PCE_HSYNC_START ? PCE_HSYNC_START : h < PCE_HSYNC_START + 30 ? PCE_HSYNC_START + 30 : PCE_WPF;
		if (s_v.pixel_clock == 0) {
			// whole pixels short of the next event / h_end at once (the last one below: the event after it)
			const int lim = h_end < ev ? h_end : ev;
			if (h + ppc < lim)   // (the count without a division call when 4 clocks a pixel, the usual)
				h = pixels(h, ppc == 4 ? (lim - h - 1) >> 2 : (lim - h - 1) / ppc, ppc, v >= PCE_VIS_Y0 && v < PCE_VIS_Y0 + PCE_VIS_H ? s_bmp[v - PCE_VIS_Y0] : NULL);
			s_v.pixel_data = next_pixel();
		}
		int run = ppc - s_v.pixel_clock;
		if (h + run > ev) run = ev - h;
		if (h + run > h_end && h_end < PCE_WPF) run = h_end - h;
		if (v >= PCE_VIS_Y0 && v < PCE_VIS_Y0 + PCE_VIS_H && h + run > PCE_VIS_X0 && h < PCE_VIS_X0 + PCE_VIS_W * 4) {
			const uint16_t pen = s_pen[s_v.pixel_data & 0x1ff];
			int x = h < PCE_VIS_X0 ? PCE_VIS_X0 : h;
			x = (x + 3) & ~3;   // (the sampled clocks: PCE_VIS_X0 + 4k; PCE_VIS_X0 is a multiple of 4)
			for (; x < h + run && x < PCE_VIS_X0 + PCE_VIS_W * 4; x += 4)
				s_bmp[v - PCE_VIS_Y0][(x - PCE_VIS_X0) >> 2] = pen;
		}
		{
			const int pc2 = s_v.pixel_clock + run;   // (== ppc but after a change of the clock rate)
			s_v.pixel_clock = (uint16_t)(pc2 == ppc ? 0 : pc2 >= 0 && pc2 < ppc ? pc2 : pc2 % ppc);
		}
		h += run;
		if (h == PCE_HSYNC_START)
			hsync_changed(0);
		else if (h == PCE_HSYNC_START + 30) {
			if (v >= s_v.height - 4)
				vsync_changed((v >= s_v.height - 4 && v < s_v.height - 1) ? 0 : 1);
		} else if (h == PCE_WPF) {   // (the end of hsync: the next line)
			h = 0;
			hsync_changed(1);
			s_v.pixel_clock = 0;
			v = v + 1 < s_v.height ? v + 1 : s_v.height ? (v + 1) % s_v.height : 0;
			if (h_end == PCE_WPF)
				break;
		}
	}
	s_v.last_h = (uint16_t)h;
	s_v.last_v = (uint16_t)v;
}

// ---------------------------------------------------------------- the driver's side
int pce_video_init(uint32_t vram_words, void (*irq)(int state))
{
	if (!s_bmp_hp && !(s_bmp_hp = calloc(1, sizeof(*s_bmp_hp))))
		return -1;
	if (!s_vram_hp && !(s_vram_hp = calloc(1, sizeof(*s_vram_hp))))
		return -1;
	s_vram_mask = (uint16_t)(vram_words - 1);
	s_irq_cb = irq;
	spread_init();
	return 0;
}

void pce_video_exit(void)
{
	free(s_bmp_hp);
	s_bmp_hp = NULL;
	free(s_vram_hp);
	s_vram_hp = NULL;
	s_irq_cb = NULL;
}

void pce_video_reset(void)
{
	memset(s_vram, 0, sizeof(s_vram));
	memset(s_bmp, 0, sizeof(s_bmp));
	memset(&s_v, 0, sizeof(s_v));
	s_bpx = 0;   // (the tile row 0, as bat_tile_row)
	s_btp = 0;
	s_spr_lo = 1024;   // (the sprite line buffer all 0)
	s_spr_hi = 0;
	s_sat_dirty = 1;
	// huc6270 device_reset
	s_v.hsr = 0x0202;
	s_v.hdr = 0x041f;
	s_v.vpr = 0x0f02;
	s_v.vdw = 0x00ef;
	s_v.vcr = 0x0004;
	s_v.raster_count = 0x4000;
	s_v.vert_state = V_VSW;
	s_v.horz_state = H_HDS;
	// huc6260 device_reset (the screen at time 0: the vblank start line)
	s_v.pixels_per_clock = 4;
	s_v.height = PCE_LPF;
	s_v.last_v = PCE_VIS_Y0 + PCE_VIS_H;
	s_v.last_h = 0;	pens_all();
}

uint16_t *pce_vce_palette(void) { return s_v.palette; }
void pce_vce_palette_w(int i, uint16_t v)
{
	s_v.palette[i & 0x1ff] = v;
	pen_set(i & 0x1ff);
}
int pce_vdc_irq_line(void) { return s_v.irq; }

void pce_video_copy(uint16_t (*dst)[PCE_VIS_W]) { memcpy(dst, s_bmp, sizeof(s_bmp)); }

void pce_video_stats(uint32_t *st)
{
	memcpy(st, s_st, sizeof(s_st));
	memset(s_st, 0, sizeof(s_st));
}

void pce_video_palette(uint32_t *pal)   // GRB 3:3:3, then the greyscales (1024 pens)
{
	for (int i = 0; i < 512; i++) {
		const int r = (i >> 3) & 7, g = (i >> 6) & 7, b = i & 7;
		const int r8 = (r << 5) | (r << 2) | (r >> 1), g8 = (g << 5) | (g << 2) | (g >> 1), b8 = (b << 5) | (b << 2) | (b >> 1);
		const int y = ((66 * r8 + 129 * g8 + 25 * b8 + 128) >> 8) + 16;
		pal[i] = (uint32_t)(r8 << 16 | g8 << 8 | b8);
		pal[512 + i] = (uint32_t)(y << 16 | y << 8 | y);
	}
}

int pce_video_state(void *ctx)
{
	int rc = 0;
	for (int i = 0; i < 8; i++)   // (the tile row as the state holds it, for a save; a load overwrites it)
		s_v.bat_tile_row[i] = tile_px(i);
	rc |= rbx_state_io(ctx, "vram", s_vram, sizeof(s_vram));
	rc |= rbx_state_io(ctx, "vdc", &s_v, sizeof(s_v));
	s_bpx = 0;   // (and from it again: its pixels are n ? palette | n : 0)
	s_btp = 0;
	for (int i = 0; i < 8; i++) {
		s_bpx |= (uint32_t)(s_v.bat_tile_row[i] & 15) << (4 * i);
		if (s_v.bat_tile_row[i])
			s_btp = s_v.bat_tile_row[i] & 0xf0;
	}
	pens_all();
	rc |= rbx_state_io(ctx, "bmp", s_bmp, sizeof(s_bmp));
	s_spr_lo = 0;   // (a loaded sprite line buffer: all of it cleared at the next line)
	s_spr_hi = 1024;
	s_sat_dirty = 1;
	return rc;
}
