/*  The CPS1 bootlegs, included by cps1.c (its CPS-A / CPS-B, tilemaps, palette and drawing reused).
    Ported from MAME src/mame/capcom/fcrash.cpp, fcrash.h (BSD-3-Clause, copyright-holders: David Haywood), the
    parts of cps1_v.cpp they use (cps1_get_video_base's bootleg_kludge; BSD-3-Clause, copyright-holders: Paul Leaman,
    Andreas Naive, Nicola Salmoria, Charles MacDonald).
    fcrash.cpp: a 68000; the CPS-A / CPS-B as plain RAM or the usual chips; the layer control and priority masks at
    the board's own CPS-B offsets (or written through the board's latches at 0x980000); the sprites in their own
    format (tile, colour, x, y) at a fixed base of the graphics RAM or a separate sprite RAM (screen_update_fcrash);
    the palette (all six pages) read from its base every frame. Sound: the Final Crash board (a Z80, 2 x YM2203,
    2 x MSM5205 fed by nibbles, the first one's VCK the Z80's NMI), one OKI with a bank (ffightblb), or the CPS1 board
    (Z80, YM2151, OKI).
    cps1bl_5205.cpp (the same copyright-holders): a Z80, a YM2151 and 2 x MSM5205 (the first VCK's master, the second a
    slave on the same VCK) fed through 2 x LS157 multiplexers (a byte latched, the high nibble while VCK's toggle is set,
    the low one after; the toggle's rise the Z80's NMI); the sound latch's IRQ held until it is read. Captain Commando
    and Knights of the Round: their own sprite list (the buffer picked by the sprite RAM's first word); the sf2
    bootlegs: the latches at 0x708100, the sprite RAM at 0x700000.
    cps1bl_pic.cpp (the same copyright-holders): no Z80; a PIC16C57 (cpu/pic16c5x) between the sound latch and an OKI
    (port B the data, port C the strobes; MAME emulates it on punipic only, the other PIC dumps are bad or missing: no
    sound there as MAME), a 93C46; their own layer latches, the sprite lists of dinopic and slampic2.
    This file is part of ReBOX. GPL-2.0-or-later.
*/

enum { BLS_CPS1, BLS_FCRASH, BLS_FFBLB, BLS_KODB, BLS_5205, BLS_PIC };   // the sound boards
enum { BLM_FCRASH, BLM_CAWINGBL, BLM_KODB, BLM_MTWINSB, BLM_SF2M1, BLM_SGYXZ, BLM_WOFABL, BLM_WOFR1BL, BLM_VARTHB,
       BLM_CAPTCOMMB2, BLM_KNIGHTSB, BLM_SF2B, BLM_SF2MDT, BLM_SF2MDT0,
       BLM_DINOPIC, BLM_PUNIPIC, BLM_PUNIPIC3, BLM_SLAMPIC, BLM_SLAMPIC2, BLM_WOFPIC };

static const struct bl_machine {
	const char *machine;
	int map, sound;
	uint32_t cpu_clock, z_clock;
	int cps_screen;          // the CPS raw screen (262 lines, 59.637 Hz), else 256 lines at 60 Hz
	int cps1_video;          // screen_update_cps1 (varthb)
	int irq;                 // the vblank IRQ level
	int enable_reg, mask[4], sx[3], sprite_base, end_marker, sprite_xoff;
	int nobright, spram;     // (spram: a separate sprite RAM at 0x990000, 2: at 0x900000 and 0x904000, 4: 0x700000 and 0x704000)
	int gfxfix, workram, msm_half;   // (gfxfix 1: init_captcommb2's bit swap, 2: init_sf2mdtb's byte swaps; msm_half: route 0.5)
	                                 // (workram 1: 64 KB at 0xfc0000, 2: 8 KB at 0xf18000, 3: 256 KB at 0xf00000)
	int pic;                 // (the PIC16C57 run: 1 at 3.75 MHz; 0 as MAME set_disable, no valid dump)
} bl_machines[] = {
	{ "fcrash", BLM_FCRASH, BLS_FCRASH, 10000000, 4000000, 0, 0, 2, 0x20, { 0x26, 0x30, 0x28, 0x32 }, { 62, 60, 64 }, 0x50c8, 0x8000, 0, 0, 0 },
	{ "cawingbl", BLM_CAWINGBL, BLS_FCRASH, 10000000, 4000000, 0, 0, 6, 0x0c, { 0x0a, 0x08, 0x06, 0x04 }, { 63, 62, 65 }, 0x1000, 0x8000, 0, 0, 0 },
	{ "ffightblb", BLM_FCRASH, BLS_FFBLB, 10000000, 4000000, 0, 0, 2, 0x20, { 0x26, 0x30, 0x28, 0x32 }, { 0, 8, 4 }, 0x5008, 0x8000, -0x38, 0, 0 },
	{ "kodb", BLM_KODB, BLS_KODB, 10000000, 3579545, 0, 0, 2, 0x20, { 0x2e, 0x2c, 0x2a, 0x28 }, { 0, 0, 0 }, 0x1000, 0xffff, 0, 0, 2 },
	{ "mtwinsb", BLM_MTWINSB, BLS_CPS1, 10000000, 3579545, 0, 0, 2, 0x12, { 0x14, 0x16, 0x18, 0x1a }, { 0, 0, 0 }, 0x1000, 0x8000, 0, 0, 1 },
	{ "sf2m1", BLM_SF2M1, BLS_CPS1, 12000000, 3579545, 1, 0, 2, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0x3e, 0x3c, 0x40 }, 0x1000, 0x8000, 0, 0, 1 },
	{ "sgyxz", BLM_SGYXZ, BLS_CPS1, 12000000, 3579545, 0, 0, 2, 0x20, { 0x38, 0x3a, 0x3c, 0x3e }, { 0x40, 0x40, 0x40 }, 0x1000, 0x8000, 0, 1, 0 },
	{ "wofabl", BLM_WOFABL, BLS_CPS1, 12000000, 3579545, 0, 0, 2, 0x20, { 0x38, 0x3a, 0x3c, 0x3e }, { 0x40, 0x40, 0x40 }, 0x1000, 0x8000, 0, 1, 0 },
	{ "wofr1bl", BLM_WOFR1BL, BLS_CPS1, 12000000, 3579545, 0, 0, 2, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0x40, 0x40, 0x40 }, 0x1000, 0x8000, 2, 1, 1 },
	{ "varthb", BLM_VARTHB, BLS_CPS1, 12000000, 3579545, 0, 1, 2, 0, { 0, 0, 0, 0 }, { 0, 0, 0 }, 0, 0, 0, 0, 1 },
	// cps1bl_5205.cpp (machine:init)
	{ "captcommb2:captcommb2", BLM_CAPTCOMMB2, BLS_5205, 12000000, 3750000, 1, 0, 2, 0x28, { 0x26, 0x24, 0x22, 0x20 }, { 0x3e, 0x3c, 0x40 }, 0x1000, 0x8000, 0, 0, 1, 1, 0, 0 },
	{ "knightsb:knightsb", BLM_KNIGHTSB, BLS_5205, 12000000, 3750000, 1, 0, 2, 0x28, { 0x26, 0x24, 0x22, 0x20 }, { 0x3e, 0x3c, 0x40 }, 0x1000, 0x8000, 0, 0, 1, 0, 0, 1 },
	{ "sf2b:sf2b", BLM_SF2B, BLS_5205, 12000000, 3750000, 1, 0, 4, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0, 0, 0 }, 0x1000, 0x8000, 2, 0, 4, 0, 0, 0 },
	{ "sf2b:sf2mdtb", BLM_SF2B, BLS_5205, 12000000, 3750000, 1, 0, 4, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0, 0, 0 }, 0x1000, 0x8000, 2, 0, 4, 2, 0, 0 },
	{ "sf2mdt:sf2mdt", BLM_SF2MDT0, BLS_5205, 12000000, 3750000, 1, 0, 4, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0, 0, 0 }, 0x1000, 0x8000, 2, 0, 4, 2, 1, 0 },
	{ "sf2mdt:sf2mdta", BLM_SF2MDT, BLS_5205, 12000000, 3750000, 1, 0, 4, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0, 0, 0 }, 0x1000, 0x8000, 2, 0, 4, 0, 1, 0 },
	{ "sf2mdt:sf2mdtb", BLM_SF2MDT, BLS_5205, 12000000, 3750000, 1, 0, 4, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0, 0, 0 }, 0x1000, 0x8000, 2, 0, 4, 2, 0, 0 },
	// cps1bl_pic.cpp (machine:init; z_clock: the OKI's clock)
	{ "dinopic:dinopic", BLM_DINOPIC, BLS_PIC, 12000000, 1000000, 0, 0, 2, 0x0a, { 0x0c, 0x0e, 0x00, 0x02 }, { 0x40, 0x40, 0x40 }, 0x1000, 0x8000, 0, 1, 1, 0, 2, 0, 0 },
	{ "punipic:punipic", BLM_PUNIPIC, BLS_PIC, 12000000, 1000000, 0, 0, 2, 0x12, { 0x14, 0x16, 0x08, 0x0a }, { 0x46, 0, 0x46 }, 0x1000, 0x8000, 0, 1, 1, 0, 2, 0, 1 },
	{ "punipic:punipic3", BLM_PUNIPIC3, BLS_PIC, 12000000, 1000000, 0, 0, 2, 0x12, { 0x14, 0x16, 0x08, 0x0a }, { 0x46, 0, 0x46 }, 0x1000, 0x8000, 0, 1, 1, 0, 2, 0, 1 },
	{ "slampic:dinopic", BLM_SLAMPIC, BLS_PIC, 12000000, 1000000, 0, 0, 2, 0x16, { 0x00, 0x02, 0x28, 0x2a }, { 0x40, 0x40, 0x40 }, 0x1000, 0x8000, 2, 1, 1, 0, 2, 0, 0 },
	{ "slampic2:slampic2", BLM_SLAMPIC2, BLS_PIC, 10000000, 1000000, 1, 0, 2, 0x16, { 0x00, 0x02, 0x28, 0x2a }, { 12, 14, 15 }, 0x1000, 0xff00, 0, 0, 5, 0, 3, 0, 0 },
	{ "wofpic:wofpic", BLM_WOFPIC, BLS_PIC, 12000000, 1000000, 0, 0, 2, 0x26, { 0x28, 0x2a, 0x2c, 0x2e }, { 0x40, 0x40, 0x40 }, 0x1000, 0x8000, 2, 1, 1, 0, 0, 0, 0 },
};
#define BL_N ((int)(sizeof(bl_machines) / sizeof(bl_machines[0])))
static const struct bl_machine *s_blm;

static uint16_t *s_blspram;      // the separate sprite RAM (0x2000 words)
static uint8_t *s_blwram;        // (the work RAM of the machine's workram kind)
static const uint32_t bl_wram_base[4] = { 0, 0xfc0000, 0xf18000, 0xf00000 }, bl_wram_size[4] = { 0, 0x10000, 0x2000, 0x40000 };
static pic16c5x_t s_blpic;
static uint64_t s_blpic_frac;
static msm5205_t s_bmsm[2];
static int s_bl_eep;             // (wofr1bl: a 93C46)
static uint32_t s_bl_lines, s_bl_fmhz;
static struct {
	int32_t zirq;                // (the sound latch's HOLD_LINE IRQ)
	int32_t sample_buffer[2], sample_select[2];
	uint32_t msm_acc[2];
	uint8_t mute[2], okibank, pad;
	int32_t sprite_base;
	uint8_t mux[2], toggle, msm_reset[2], pad2[3];   // (cps1bl_5205: the LS157s' latches, VCK's toggle, the reset lines)
	uint32_t msm_phase;          // (the master clocks into VCK's period)
	uint8_t pic_portb, pic_portc, latch_pending, pad3;   // (cps1bl_pic)
	uint8_t state_end;
} bls;

static int bl_find(const char *machine)
{
	for (int i = 0; i < BL_N; i++)
		if (!strcmp(machine, bl_machines[i].machine))
			return i + 1;
	return 0;
}
static int bl_has_ym(void) { return !s_bl || s_blm->sound != BLS_FFBLB; }

// ---- the 68000 ----
static uint16_t bl_dsw(int o)   // cps1_dsw_r: 0 IN0, 1 .. 3 DSWA .. DSWC
{
	const int p = o == 0 ? s_port_in0 : s_port_dsw[o - 1];
	return (uint16_t)(((p >= 0 ? rbx_port_read(p) : 0xff) & 0xff) << 8 | 0xff);
}
static uint16_t bl_in(int p) { return p >= 0 ? (uint16_t)rbx_port_read(p) : 0xffff; }
static int bl_plain(int m)   // (the CPS-A / CPS-B as RAM)
{
	return m == BLM_FCRASH || m == BLM_CAWINGBL || m == BLM_KODB || m == BLM_SGYXZ || m == BLM_WOFABL || m == BLM_CAPTCOMMB2 ||
	       m == BLM_KNIGHTSB || m == BLM_SF2MDT || m == BLM_SF2MDT0;
}

static uint16_t bl_r16(uint32_t a)
{
	a &= 0xfffffe;
	const int m = s_blm->map;
	if (a >= 0x800100 && a < 0x800180) {   // the CPS-A / CPS-B
		if (m == BLM_SLAMPIC2 && a < 0x800140)   // slampic2_cps_a_r: 0x800132 the sound PIC's ready
			return a == 0x800132 ? 0xffff : 0;
		if (bl_plain(m) || ((m == BLM_SF2B || m == BLM_SLAMPIC) && a < 0x800140))
			return a < 0x800140 ? b.cps_a[(a - 0x800100) >> 1] : b.cps_b[(a - 0x800140) >> 1];
		if (a >= 0x800140)
			return cps_b_r((int)((a - 0x800140) >> 1));
		return 0;
	}
	switch (m) {
	case BLM_DINOPIC:
	case BLM_PUNIPIC:
	case BLM_PUNIPIC3:
	case BLM_SLAMPIC:
	case BLM_WOFPIC:
		if (a >= 0x800000 && a <= 0x800007) return bl_in(s_port_in1);
		if (a >= 0x800018 && a <= 0x80001f) return bl_dsw((int)((a - 0x800018) >> 1));
		if (a == 0xf1c000 && m != BLM_PUNIPIC && m != BLM_PUNIPIC3) return bl_in(s_port_in2);
		if (a == 0xf1c006) return (uint16_t)(eepser_do_read_93cxx(&s_eeprom, q.mcyc + m68k_cycles_run()) & 1);
		if (m == BLM_SLAMPIC && a >= 0xf00000 && a < 0xf10000) {   // qsound_rom_r
			const uint32_t o = (a - 0xf00000) >> 1;
			return s_araw && o < s_araw_size ? (uint16_t)(s_araw[o] | 0xff00) : 0;
		}
		break;
	case BLM_SLAMPIC2:
	case BLM_CAPTCOMMB2:
	case BLM_KNIGHTSB:
		if (a == 0x800000) return bl_in(s_port_in1);
		if (a == 0x800002) return bl_in(s_port_in2);
		if (a >= 0x800018 && a <= 0x80001f) return bl_dsw((int)((a - 0x800018) >> 1));
		break;
	case BLM_SF2B:
	case BLM_SF2MDT:
	case BLM_SF2MDT0:
		if (a == 0x70c000) return bl_in(s_port_in1);
		if (a == 0x70c008) return bl_in(s_port_in2);
		if (a >= 0x70c018 && a <= 0x70c01f) {   // cps1_hack_dsw_r
			const uint16_t v = bl_dsw((int)((a - 0x70c018) >> 1)) >> 8;
			return (uint16_t)(v << 8 | v);
		}
		break;
	case BLM_CAWINGBL:
		if (a == 0x882000) return bl_in(s_port_in1);
		if (a >= 0x882008 && a <= 0x88200f) return bl_dsw((int)((a - 0x882008) >> 1));
		// fall through
	case BLM_FCRASH:
	case BLM_KODB:
		if (a == 0x880000) return bl_in(s_port_in1);
		if (a >= 0x880008 && a <= 0x88000f) return bl_dsw((int)((a - 0x880008) >> 1));
		if (m == BLM_KODB) {
			if (a >= 0x800000 && a <= 0x800007) return bl_in(s_port_in1);
			if (a >= 0x800018 && a <= 0x80001f) return bl_dsw((int)((a - 0x800018) >> 1));
		}
		break;
	case BLM_SGYXZ:
		if (a == 0x880000) return bl_in(s_port_in1);
		if (a == 0x880006) return bl_in(s_port_in0);
		if (a >= 0x880008 && a <= 0x88000d) return bl_dsw((int)((a - 0x880008) >> 1) + 1);
		break;
	case BLM_WOFABL:
		if (a == 0x880000) return bl_in(s_port_in1);
		if (a == 0x880008) return bl_in(s_port_in0);
		if (a >= 0x88000a && a <= 0x88000f) return bl_dsw((int)((a - 0x88000a) >> 1) + 1);
		break;
	default:   // mtwinsb, sf2m1, wofr1bl, varthb
		if (a <= (m == BLM_SF2M1 || m == BLM_WOFR1BL ? 0x800006u : 0x800000u) && a >= 0x800000) return bl_in(s_port_in1);
		if (a >= 0x800018 && a <= 0x80001f) return bl_dsw((int)((a - 0x800018) >> 1));
		if (m == BLM_SF2M1 && a == 0x800012) return bl_in(s_port_in2);
		if (m == BLM_WOFR1BL) {
			if (a == 0xf1c000) return bl_in(s_port_in2);
			if (a == 0xf1c006) return (uint16_t)(eepser_do_read_93cxx(&s_eeprom, q.mcyc + m68k_cycles_run()) & 1);
		}
		break;
	}
	return 0;
}
static uint8_t bl_r8(uint32_t a)
{
	const uint16_t w = bl_r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}

static void bl_latch(uint8_t v, int irq)   // the sound command (irq: the board's HOLD_LINE IRQ)
{
	b.latch[0] = v;
	if (irq)
		bls.zirq = 1;
}

static void bl_layer_w(int o, uint16_t v)   // the 0x980000 latches (word offsets)
{
	const int m = s_blm->map;
	if (m == BLM_KODB) {   // kodb_layer_w
		if (o == 0x06) b.cps_b[s_blm->enable_reg / 2] = v;
		else if (o == 0x10) b.cps_b[s_blm->mask[1] / 2] = v;
		else if (o == 0x11) b.cps_b[s_blm->mask[2] / 2] = v;
		return;
	}
	if (m == BLM_SF2B || m == BLM_SF2MDT || m == BLM_SF2MDT0) {   // sf2b_layer_w, sf2mdta_layer_w, sf2mdt_layer_w (0x708100)
		uint16_t *ca = b.cps_a;
		if (o == 0x26) {
			b.cps_b[s_blm->enable_reg / 2] = v;
			return;
		}
		if (m == BLM_SF2MDT0)
			switch (o) {
			case 0x06: ca[0x14 / 2] = (uint16_t)(v + 0xffce); break;
			case 0x07: ca[0x16 / 2] = v; break;
			case 0x08: ca[0x10 / 2] = (uint16_t)(v + 0xffce); break;
			case 0x09: ca[0x0c / 2] = (uint16_t)(v + 0xffca); break;
			case 0x0a: ca[0x12 / 2] = v; ca[A_ROWSCROLL] = v; break;
			case 0x0b: ca[0x0e / 2] = v; break;
			}
		else
			switch (o) {
			case 0x06: ca[0x0c / 2] = (uint16_t)(v + 0xffbe); break;
			case 0x07: ca[0x0e / 2] = v; break;
			case 0x08: ca[0x14 / 2] = (uint16_t)(v + 0xffce); break;
			case 0x09: ca[0x12 / 2] = v; ca[A_ROWSCROLL] = v; break;
			case 0x0a: ca[0x10 / 2] = m == BLM_SF2B ? (uint16_t)(v + 0xffce) : 0xffce; break;
			case 0x0b: ca[0x16 / 2] = v; break;
			}
		return;
	}
	if (m == BLM_MTWINSB)
		b.cps_a[0x06 / 2] = 0x9100;
	if (m == BLM_PUNIPIC || m == BLM_PUNIPIC3) {   // punipic_layer_w
		b.cps_a[0x08 / 2] = 0;
		if (o == 0x03) {
			b.cps_a[0x10 / 2] = (uint16_t)(v + 0xffc0);
			return;
		}
		if (o == 0x06) {
			if (v == 0x14 || v == 0x54) b.cps_a[0x04 / 2] = 0x9100;
			else if (v == 0x24 || v == 0x64) b.cps_a[0x04 / 2] = 0x90c0;
			else if (v == 0x3c || v == 0x7c) b.cps_a[0x04 / 2] = 0x9180;
			return;
		}
	}
	if (m == BLM_SLAMPIC && o == 0x06) {   // slampic_layer_w: the scroll 2 base
		b.cps_a[0x04 / 2] = (uint16_t)(v << 4);
		return;
	}
	const int sub = m == BLM_MTWINSB;   // (mtwinsb's x scrolls without the board's offsets)
	switch (o) {
	case 0x00: b.cps_a[0x0e / 2] = v; return;
	case 0x01: b.cps_a[0x0c / 2] = (uint16_t)(v - (sub ? 0x3e : 0)); return;
	case 0x02: b.cps_a[0x12 / 2] = v; b.cps_a[A_ROWSCROLL] = v; return;
	case 0x03: b.cps_a[0x10 / 2] = (uint16_t)(v - (sub ? 0x3c : 0)); return;
	case 0x04: b.cps_a[0x16 / 2] = v; return;
	case 0x05: b.cps_a[0x14 / 2] = (uint16_t)(v - (sub ? 0x40 : 0)); return;
	}
	if (m == BLM_CAPTCOMMB2 || m == BLM_KNIGHTSB) {
		uint16_t *cb = b.cps_b;
		if (o == 0x06) {
			if (m == BLM_KNIGHTSB) {   // knightsb_layer_w: the layer control by the value
				switch (v) {
				case 0x0000: case 0x001f: case 0x00ff: case 0x07ff: v = 0x12f2; break;
				case 0x2000: v = 0x06c0; break;
				case 0x5800: case 0x5f00: v = 0x12c0; break;
				case 0x80ff: case 0x87ff: case 0xd800: v = 0x1380; break;
				case 0xa000: v = 0x24c0; break;
				default: v = 0x12c0; break;
				}
				cb[s_blm->enable_reg / 2] = v;
			} else {   // captcommb2_layer_w: also the scroll 1 base
				cb[s_blm->enable_reg / 2] = v;
				b.cps_a[0x02 / 2] = (uint16_t)(0x9000 + ((v & 0x1f) << 5));
			}
		} else if (o == 0x10)
			cb[s_blm->mask[1] / 2] = v;
		else if (o == 0x11) {
			if (m == BLM_KNIGHTSB)
				cb[s_blm->mask[2] / 2] = v;
			else {
				cb[s_blm->mask[2] / 2] = (v & 0x8000) ? v & 0x7fff : v;
				cb[s_blm->mask[3] / 2] = (v & 0x8000) ? 0x7fff : 0x07ff;
			}
		} else if (o == 0x12 && m == BLM_KNIGHTSB)
			cb[s_blm->mask[3] / 2] = v;
		return;
	}
	if (m == BLM_SF2M1) {   // sf2m1_layer_w
		static const uint16_t lc[6] = { 0x078e, 0x12c0, 0x06ce, 0x09ce, 0x12ce, 0x0b4e };
		if (o == 0x06 || o == 0xb3)
			b.cps_b[s_blm->enable_reg / 2] = o == 0x06 && v < 6 ? lc[v] : v;
		else if (o == 0x0b || o == 0x1b)
			b.cps_a[0x06 / 2] = v;
		return;
	}
	if ((m == BLM_WOFR1BL || m == BLM_WOFPIC) && o == 0x06) {   // wofr1bl_layer_w, wofpic_layer_w: the layer control and masks by the value
		uint16_t *cb = b.cps_b;
		const int e = s_blm->enable_reg / 2, m1 = s_blm->mask[1] / 2, m2 = s_blm->mask[2] / 2, m3 = s_blm->mask[3] / 2;
		cb[0x3e / 2] = v;
		switch (v) {
		case 0: cb[e] = 0x12ce; cb[m1] = 0x1f; cb[m2] = 0x1ff; cb[m3] = 0x7fff; break;
		case 1: cb[e] = 0x138e; cb[m1] = 0x3f; cb[m2] = 0x1ff; cb[m3] = 0x7fff; break;
		case 2: cb[e] = 0x12ce; cb[m2] = 0x780; cb[m3] = 0; break;
		case 3: cb[e] = 0x1c8e; cb[m1] = 0x7ff; cb[m2] = 0x780; cb[m3] = 0; break;
		case 4: cb[e] = 0x12ce; cb[m2] = 0; cb[m3] = 0x7fff; break;
		case 6: cb[e] = 0x12ce; cb[m2] = 0x781; cb[m3] = 0x1f; break;
		case 8: cb[e] = 0x12ce; cb[m2] = 0; cb[m3] = 0x1f; break;
		case 10: cb[e] = 0x12ce; cb[m2] = 0x40ff; cb[m3] = 0x7fff; break;
		case 14: cb[e] = 0x12ce; break;
		case 15: cb[e] = 0x138e; cb[m1] = 0x7fff; cb[m2] = 0x7fff; cb[m3] = 0x7fff; break;
		}
	}
}

static void bl_w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xfffffe;
	const int m = s_blm->map;
	const int plain = bl_plain(m);
	if (a >= 0x800100 && a < 0x800140) {   // the CPS-A (cps1_cps_a_w: the palette copied when its base is written)
		const int o = (int)((a - 0x800100) >> 1);
		b.cps_a[o] = (uint16_t)((v & mask) | (b.cps_a[o] & ~mask));
		if (m == BLM_SLAMPIC && o == 0x22 / 2) {   // slampic_layer2_w: the layer registers from the main RAM
			b.cps_b[s_blm->enable_reg / 2] = b.ram[0x8d72 / 2];
			b.cps_b[s_blm->mask[1] / 2] = b.ram[0x8d74 / 2];
			b.cps_b[s_blm->mask[2] / 2] = b.ram[0x8d76 / 2];
			b.cps_b[s_blm->mask[3] / 2] = b.ram[0x8d78 / 2];
		}
		if (!plain && o == A_PALETTE && !s_bl_vid)
			build_palette();
		return;
	}
	if (a >= 0x800140 && a < 0x800180) {
		const int o = (int)((a - 0x800140) >> 1);
		b.cps_b[o] = (uint16_t)((v & mask) | (b.cps_b[o] & ~mask));
		return;
	}
	if (a >= 0x980000 && a < 0x980200 && m != BLM_FCRASH && m != BLM_CAWINGBL && m != BLM_SGYXZ && m != BLM_WOFABL &&
	    m != BLM_SF2B && m != BLM_SF2MDT && m != BLM_SF2MDT0 && m != BLM_SLAMPIC2) {
		if ((m != BLM_CAPTCOMMB2 || a <= 0x980022) && (m != BLM_KNIGHTSB || a <= 0x980024) &&
		    (m != BLM_DINOPIC || a <= 0x98000a) && (m != BLM_PUNIPIC || a <= 0x98000e) && (m != BLM_PUNIPIC3 || a <= 0x98000e) &&
		    ((m != BLM_SLAMPIC && m != BLM_WOFPIC) || a <= 0x98000c))
			bl_layer_w((int)((a - 0x980000) >> 1), (uint16_t)(v & mask));
		return;
	}
	switch (m) {
	case BLM_DINOPIC:
	case BLM_PUNIPIC:
	case BLM_PUNIPIC3:
	case BLM_SLAMPIC:
	case BLM_WOFPIC:
		if (a == 0x800006 && m != BLM_SLAMPIC) {   // cps1_soundlatch_w (either byte; the generic latch's pending flag)
			b.latch[0] = (uint8_t)((mask & 0xff) ? v : v >> 8);
			bls.latch_pending = 1;
		} else if (a == 0x800222 && m == BLM_DINOPIC)   // dinopic_layer2_w
			b.cps_a[0x06 / 2] = v;
		else if (a == 0x800008 && m == BLM_WOFPIC)   // wofpic_layer2_w
			b.cps_a[0x06 / 2] = v;
		else if (a == 0x990000 && m == BLM_WOFPIC)   // wofpic_spr_base_w (no RAM write there)
			bls.sprite_base = v ? 0x3000 : 0x1000;
		else if (a >= 0x990000 && a < 0x994000 && m == BLM_WOFPIC)
			s_blspram[(a - 0x990000) >> 1] = (uint16_t)((v & mask) | (s_blspram[(a - 0x990000) >> 1] & ~mask));
		else if (a == 0xf1c006 && (mask & 0xff)) {   // EEPROMOUT
			const int64_t t = q.mcyc + m68k_cycles_run();
			eepser_di_write(&s_eeprom, v & 1);
			eepser_clk_write(&s_eeprom, (v >> 6) & 1, t);
			eepser_cs_write(&s_eeprom, (v >> 7) & 1, t);
		}
		break;
	case BLM_SLAMPIC2:
		break;
	case BLM_CAPTCOMMB2:
	case BLM_KNIGHTSB:
		if (a == 0x800006 && (mask & 0xff))   // captcommb2_soundlatch_w (the IRQ held until read)
			bl_latch((uint8_t)v, 1);
		break;
	case BLM_SF2B:
	case BLM_SF2MDT:
	case BLM_SF2MDT0:
		if (a >= 0x708100 && a < 0x708200)
			bl_layer_w((int)((a - 0x708100) >> 1), (uint16_t)(v & mask));
		else if (a == 0x70c106 && (mask & 0xff00))   // sf2mdt_soundlatch_w
			bl_latch((uint8_t)(v >> 8), 1);
		break;
	case BLM_CAWINGBL:
		if (a == 0x882006) {   // cawingbl_soundlatch_w: the high byte
			if (mask & 0xff00)
				bl_latch((uint8_t)(v >> 8), 1);
			return;
		}
		// fall through
	case BLM_FCRASH:
		if (a == 0x880006 && (mask & 0xff))   // fcrash_soundlatch_w
			bl_latch((uint8_t)v, s_blm->sound != BLS_CPS1 && s_blm->sound != BLS_KODB);
		break;
	case BLM_KODB:
		if (a == 0x880006 && (mask & 0xff))
			bl_latch((uint8_t)v, 0);
		else if (a >= 0x800180 && a <= 0x800187 && (mask & 0xff))   // cps1_soundlatch_w
			bl_latch((uint8_t)v, 0);
		break;
	case BLM_SGYXZ:
	case BLM_WOFABL:
		if (a == (m == BLM_SGYXZ ? 0x88000eu : 0x880006u) && (mask & 0xff))
			bl_latch((uint8_t)v, 0);
		else if (a == 0x890000 && (mask & 0xff))   // cps1_soundlatch2_w
			b.latch[1] = (uint8_t)v;
		break;
	default:
		if (a == 0x800006 && (mask & 0xff))
			bl_latch((uint8_t)v, 0);
		else if (m == BLM_SF2M1 && a >= 0x800188 && a <= 0x80018f && (mask & 0xff))
			b.latch[1] = (uint8_t)v;
		else if (m == BLM_VARTHB && a == 0x800188) {   // varthb_layer2_w
			if (v > 0x9000)
				b.cps_a[0x06 / 2] = v;
		} else if (m == BLM_WOFR1BL) {
			if (a == 0x800008)   // wofr1bl_layer2_w
				b.cps_a[0x06 / 2] = v;
			else if (a == 0x990000)   // wofr1bl_spr_base_w (no RAM write there)
				bls.sprite_base = v ? 0x3000 : 0x1000;
			else if (a == 0xf1c006 && (mask & 0xff)) {   // EEPROMOUT
				const int64_t t = q.mcyc + m68k_cycles_run();
				eepser_di_write(&s_eeprom, v & 1);
				eepser_clk_write(&s_eeprom, (v >> 6) & 1, t);
				eepser_cs_write(&s_eeprom, (v >> 7) & 1, t);
			} else if (a >= 0x990000 && a < 0x994000)
				s_blspram[(a - 0x990000) >> 1] = (uint16_t)((v & mask) | (s_blspram[(a - 0x990000) >> 1] & ~mask));
		}
		break;
	}
}
static void bl_w16(uint32_t a, uint16_t v) { bl_w16m(a, v, 0xffff); }
static void bl_w8(uint32_t a, uint8_t v)
{
	bl_w16m(a & ~1u, (a & 1) ? v : (uint16_t)(v << 8), (a & 1) ? 0x00ff : 0xff00);
}

// ---- the sound boards ----
static void bl_zbank(int bank)   // 0x8000 .. 0xbfff: 0x4000 a bank from 0x10000
{
	b.zbank = (uint8_t)bank;
	const uint32_t base = 0x10000 + (uint32_t)bank * 0x4000;
	for (int p = 0; p < 0x40; p++)
		s_zmap[0x80 + p] = base + (uint32_t)p * 256 + 256 <= s_zrom_size ? s_zrom + base + (uint32_t)p * 256 : NULL;
}
static void bl_msm_vck(int c)   // m5205_int: the buffered byte's nibbles, low first
{
	msm5205_data_w(&s_bmsm[c], (uint8_t)(bls.sample_buffer[c] & 0x0f));
	bls.sample_buffer[c] >>= 4;
	bls.sample_select[c] ^= 1;
	if (c == 0 && bls.sample_select[0] == 0)
		z80_gen_nmi(&s_z80);
}
static void bl_msm_vck0(void) { bl_msm_vck(0); }
static void bl_msm_vck1(void) { bl_msm_vck(1); }

static uint8_t bl_zread(void *u, uint16_t a)
{
	(void)u;
	const uint8_t *p = s_zmap[a >> 8];
	if (p)
		return p[a & 0xff];
	switch (s_blm->sound) {
	case BLS_FCRASH:   // fcrash_sound_map
		if (a >= 0xd000 && a < 0xd800) return s_zram[a - 0xd000];
		if (a == 0xd800 || a == 0xd801) return rbx_ym_read(0, a & 1);
		if (a == 0xdc00 || a == 0xdc01) return rbx_ym_read(1, a & 1);
		if (a == 0xe400) return b.latch[0];
		break;
	case BLS_FFBLB:   // ffightblb_sound_map
		if (a >= 0x8000 && a < 0x8800) return s_zram[a - 0x8000];
		if (a == 0x9800) return oki_read(&s_oki);
		if (a == 0xa000) return b.latch[0];
		break;
	case BLS_5205:   // captcommb2_z80map
		if (a >= 0xd000 && a < 0xd800) return s_zram[a - 0xd000];
		if (a == 0xd800 || a == 0xd801) return rbx_ym_read(0, a & 1);
		if (a == 0xdc00) {   // captcommb2_soundlatch_r: the IRQ cleared
			bls.zirq = 0;
			return b.latch[0];
		}
		break;
	case BLS_KODB:   // kodb_sound_map
		if (a >= 0xd000 && a < 0xd800) return s_zram[a - 0xd000];
		if (a == 0xe000 || a == 0xe001) return rbx_ym_read(0, a & 1);
		if (a == 0xe400) return oki_read(&s_oki);
		if (a == 0xe800) return b.latch[0];
		break;
	}
	return 0xff;
}
static void bl_zwrite(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (s_blm->sound) {
	case BLS_FCRASH:
		if (a >= 0xd000 && a < 0xd800) s_zram[a - 0xd000] = v;
		else if (a == 0xd800 || a == 0xd801) rbx_ym_write(0, a & 1, v);
		else if (a == 0xdc00 || a == 0xdc01) rbx_ym_write(1, a & 1, v);
		else if (a == 0xe000) {   // fcrash_snd_bankswitch_w
			bls.mute[0] = (v >> 3) & 1;
			bls.mute[1] = (v >> 4) & 1;
			bl_zbank(v & 7);
		} else if (a == 0xe800) bls.sample_buffer[0] = v;
		else if (a == 0xec00) bls.sample_buffer[1] = v;
		break;
	case BLS_FFBLB:
		if (a >= 0x8000 && a < 0x8800) s_zram[a - 0x8000] = v;
		else if (a == 0x9000) bls.okibank = v & 3;
		else if (a == 0x9800) oki_write(&s_oki, v);
		break;
	case BLS_5205:
		if (a >= 0xd000 && a < 0xd800) s_zram[a - 0xd000] = v;
		else if (a == 0xd800 || a == 0xd801) rbx_ym_write(0, a & 1, v);
		else if (a == 0xe000) {   // captcommb2_snd_bankswitch_w
			bls.msm_reset[0] = (v >> 5) & 1;
			bls.msm_reset[1] = (v >> 4) & 1;
			msm5205_reset_w(&s_bmsm[0], bls.msm_reset[0]);
			msm5205_reset_w(&s_bmsm[1], bls.msm_reset[1]);
			bl_zbank(v & 0x0f);
		} else if (a == 0xe400 || a == 0xe800) {   // the LS157's ba_w: its output follows at once
			const int c = a == 0xe800;
			bls.mux[c] = v;
			msm5205_data_w(&s_bmsm[c], (uint8_t)(bls.toggle ? v >> 4 : v & 15));
		}
		break;
	case BLS_KODB:
		if (a >= 0xd000 && a < 0xd800) s_zram[a - 0xd000] = v;
		else if (a == 0xe000 || a == 0xe001) rbx_ym_write(0, a & 1, v);
		else if (a == 0xe400) oki_write(&s_oki, v);
		break;
	}
}
static uint8_t bl_oki_read(void *u, uint32_t a)   // ffightblb_oki_map: 0x20000 .. 0x3ffff banked
{
	(void)u;
	const uint32_t o = a < 0x20000 ? a : 0x20000 + (uint32_t)bls.okibank * 0x20000 + (a - 0x20000);
	return o < s_oki_size ? s_oki_rom[o] : 0;
}

// cps1bl_pic: the PIC's ports (pic_portb_r / pic_portc_r / pic_portc_w), the OKI's bank (entry 0)
static uint8_t bl_pic_read(void *ctx, int port)
{
	(void)ctx;
	if (port == 1) {
		uint8_t d = 0xff;
		if (!(bls.pic_portc & 0x10))
			d &= b.latch[0];
		if (!(bls.pic_portc & 0x04) && !(bls.pic_portc & 0x01))
			d &= oki_read(&s_oki);
		return d;
	}
	if (port == 2)
		return bls.latch_pending ? 0x40 : 0x00;
	return 0xff;
}
static void bl_pic_write(void *ctx, int port, uint8_t data, uint8_t mem_mask)
{
	(void)ctx;
	(void)mem_mask;
	if (port == 0)   // the OKI's bank (0x38000 .. 0x3ffff: 32 KB entries)
		bls.okibank = (uint8_t)(data & 0x0f);
	else if (port == 1)
		bls.pic_portb = data;
	else if (port == 2) {
		if ((bls.pic_portc & 0x20) && !(data & 0x20))   // the latch acknowledged
			bls.latch_pending = 0;
		if ((bls.pic_portc & 0x02) && !(data & 0x02) && !(data & 0x04))
			oki_write(&s_oki, bls.pic_portb);
		bls.pic_portc = data;
	}
}
static uint8_t bl_pic_oki_read(void *u, uint32_t a)   // oki_map: 0x38000 .. 0x3ffff the bank (PIC port A)
{
	(void)u;
	const uint32_t o = a < 0x38000 ? a : a - 0x38000 + (uint32_t)bls.okibank * 0x8000;
	return o < s_oki_size ? s_oki_rom[o] : 0;
}

static void bl_zhandlers(z80 *z)
{
	const int own = s_blm->sound != BLS_CPS1;
	z->read_byte = own ? bl_zread : z_read;
	z->write_byte = own ? bl_zwrite : z_write;
	z->op_rom = NULL;
	z->port_in = z_in;
	z->port_out = z_out;
	z->userdata = NULL;
	z->read_map = s_zmap;
}

static void bl_sound_line(void)
{
	const int snd = s_blm->sound;
	if (snd == BLS_FFBLB || snd == BLS_PIC) {   // the OKI alone: its own rate
		const int n = rbx_line_cycles(&b.ym_frac, s_oki.rate, s_bl_fmhz, (int)s_bl_lines);
		for (int i = 0; i < n && s_mix_n < s_mix_cap; i++)
			s_mix[s_mix_n++] = oki_sample(&s_oki);
		return;
	}
	const uint32_t clocks = (uint32_t)rbx_line_cycles(&b.ym_frac, s_blm->z_clock, s_bl_fmhz, (int)s_bl_lines);
	const int n = rbx_ym_advance(0, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
	const uint32_t yr = rbx_ym_rate(0);
	if (snd == BLS_FCRASH) {
		rbx_ym_advance(1, clocks, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		for (int i = 0; i < n; i++)
			for (int c = 0; c < 2; c++) {
				bls.msm_acc[c] += s_bmsm[c].clock;
				const uint32_t k = bls.msm_acc[c] / yr;
				bls.msm_acc[c] -= k * yr;
				msm5205_advance(&s_bmsm[c], k);
				if (!bls.mute[c])
					s_mix[s_mix_n + i] += msm5205_output(&s_bmsm[c]) / 2;   // (0.25)
			}
	} else if (snd == BLS_5205) {   // VCK (400 kHz / 96): its rise toggles the multiplexers (and the NMI), its fall decodes
		const int sh = s_blm->msm_half ? 0 : 1;
		for (int i = 0; i < n; i++) {
			bls.msm_acc[0] += s_bmsm[0].clock;
			while (bls.msm_acc[0] >= yr) {
				bls.msm_acc[0] -= yr;
				if (++bls.msm_phase >= 96)
					bls.msm_phase = 0;
				if (bls.msm_phase == 0) {
					bls.toggle ^= 1;
					for (int c = 0; c < 2; c++)
						msm5205_data_w(&s_bmsm[c], (uint8_t)(bls.toggle ? bls.mux[c] >> 4 : bls.mux[c] & 15));
					if (bls.toggle)
						z80_gen_nmi(&s_z80);
				} else if (bls.msm_phase == 48) {
					msm5205_clock(&s_bmsm[0]);
					msm5205_clock(&s_bmsm[1]);
				}
			}
			s_mix[s_mix_n + i] += (msm5205_output(&s_bmsm[0]) + msm5205_output(&s_bmsm[1])) >> sh;
		}
	} else
		for (int i = 0; i < n; i++) {
			b.oki_acc += s_oki.rate;
			while (b.oki_acc >= yr) {
				b.oki_acc -= yr;
				b.oki_hold = oki_sample(&s_oki);
			}
			s_mix[s_mix_n + i] += b.oki_hold;
		}
	s_mix_n += n;
}

static void bl_frame(void)
{
	rbx_audio.frame_mhz = s_bl_fmhz;
	const int own = s_blm->sound == BLS_FCRASH || s_blm->sound == BLS_FFBLB || s_blm->sound == BLS_5205;
	const int pic = s_blm->sound == BLS_PIC;
	const int hold = s_blm->sound != BLS_5205;
	for (int line = 0; line < (int)s_bl_lines; line++) {
		if (line == VIS_Y0 + VIS_H)
			vblank();
		const int mc = rbx_line_cycles(&b.cpu_frac, s_cpu_clock, s_bl_fmhz, (int)s_bl_lines);
		m68k_execute(mc);
		q.mcyc += mc;
		const int zc = rbx_line_cycles(&b.z80_frac, s_blm->z_clock, s_bl_fmhz, (int)s_bl_lines);
		if (pic) {
			if (s_blm->pic)
				pic16c5x_execute(&s_blpic, rbx_line_cycles(&s_blpic_frac, 3750000 / 4, s_bl_fmhz, (int)s_bl_lines));
		} else if (own)
			z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &bls.zirq, hold);
		else
			z80_run(&s_z80, s_z80.cyc + (unsigned long)zc, &s_ym_irq, 0);
		bl_sound_line();
	}
	if (s_blm->sound != BLS_FFBLB && !pic) {
		rbx_ym_async_take(0, s_mix, s_mix_n);
		if (s_blm->sound == BLS_FCRASH)
			rbx_ym_async_take(1, s_mix, s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

// ---- the video: screen_update_fcrash's registers and bootleg_render_sprites' list at the vblank ----
static void bl_vblank(void)
{
	for (int l = 0; l < 3; l++) {
		const uint32_t base = cps1_base(A_SCROLL1 + l, 0x4000);
		for (int i = 0; i < 0x2000; i++)
			s_snap->scroll[l][i] = b.gfxram[(base + (uint32_t)i) & 0x1ffff];
	}
	{
		const uint32_t base = cps1_base(A_OTHER, 0x800);
		for (int i = 0; i < 0x400; i++)
			s_snap->other[i] = b.gfxram[(base + (uint32_t)i) & 0x1ffff];
	}
	{	// fcrash_build_palette: the six pages from the base
		const uint32_t base = ((uint32_t)b.cps_a[A_PALETTE] << 8 & 0x1ffff) / 2;
		for (int i = 0; i < 0xc00; i++)
			b.palraw[i] = b.gfxram[base + (uint32_t)i];
		if (memcmp(s_snap->palraw, b.palraw, sizeof(b.palraw))) {
			memcpy(s_snap->palraw, b.palraw, sizeof(b.palraw));
			s_snap->pal_dirty = 1;
		}
	}
	line_regs r;
	const uint16_t vc = b.cps_a[A_VIDEOCONTROL];
	r.scrollx[0] = b.cps_a[A_S1X] + s_kx[0] - s_blm->sx[0];
	r.scrolly[0] = b.cps_a[A_S1Y];
	r.scrollx[1] = b.cps_a[A_S2X] + s_kx[1] - ((vc & 1) ? 0 : s_blm->sx[1]);
	r.scrolly[1] = b.cps_a[A_S2Y];
	r.scrollx[2] = b.cps_a[A_S3X] + s_kx[2] - s_blm->sx[2];
	r.scrolly[2] = b.cps_a[A_S3Y];
	r.layercontrol = b.cps_b[s_blm->enable_reg / 2];
	r.videocontrol = vc;
	r.rowscroll_offs = b.cps_a[A_ROWSCROLL];
	r.enable[0] = r.enable[1] = r.enable[2] = 1;
	r.pad = 0;
	for (int y = 0; y < VIS_H; y++)
		s_snap->line[y] = r;
	s_line_next = 0;
	for (int i = 0; i < 4; i++)
		s_snap->prio[i] = s_blm->mask[i] ? b.cps_b[s_blm->mask[i] / 2] : 0;
	if (s_blm->map == BLM_SLAMPIC2) {   // slampic2_state::bootleg_render_sprites: CPS1's format, drawn from the start
		const uint16_t *ram = s_blspram + 0x1000 + (b.cps_a[0] == 0x9040 ? 0x800 : 0);
		int last = 0, n = 0;
		while (last < 0x400 && ram[last + 3] != (uint16_t)s_blm->end_marker)
			last += 4;
		for (int j = 0; j < last && j + 3 < 0x1000; j += 4) {
			const int x = ram[j], y = ram[j + 1], code = ram[j + 2], colour = ram[j + 3];
			const uint16_t at = (uint16_t)(colour & 0x7f);
			if (colour & 0xff00) {
				const int nx = ((colour & 0x0f00) >> 8) + 1, ny = ((colour & 0xf000) >> 12) + 1;
				const int fx = (colour >> 5) & 1, fy = (colour >> 6) & 1;
				for (int nys = 0; nys < ny; nys++)
					for (int nxs = 0; nxs < nx && n < 0x800; nxs++) {
						const int cx = fx ? ((code + (nx - 1) - nxs) & 0xf) : ((code + nxs) & 0xf);
						s_snap->blspr[n].code = (uint16_t)((code & ~0xf) + cx + 0x10 * (fy ? ny - 1 - nys : nys));
						s_snap->blspr[n].attr = at;
						s_snap->blspr[n].x = (int16_t)((x + nxs * 16) & 0x1ff);
						s_snap->blspr[n].y = (int16_t)((y + nys * 16) & 0x1ff);
						n++;
					}
			} else if (n < 0x800) {
				s_snap->blspr[n].code = (uint16_t)code;
				s_snap->blspr[n].attr = at;
				s_snap->blspr[n].x = (int16_t)(x & 0x1ff);
				s_snap->blspr[n].y = (int16_t)(y & 0x1ff);
				n++;
			}
		}
		s_snap->nblspr = n;
	} else if (s_blm->map == BLM_CAPTCOMMB2 || s_blm->map == BLM_KNIGHTSB || s_blm->map == BLM_DINOPIC || s_blm->map == BLM_WOFPIC) {
		// captcommb2_state / dinopic_state::bootleg_render_sprites
		const uint16_t *ram = s_blspram;
		const int base = (s_blm->map == BLM_DINOPIC || s_blm->map == BLM_WOFPIC ? bls.sprite_base : ram[0] ? 0x3000 : 0x1000) / 2;
		int last = 0, n = 0;
		for (int pos = base + 7; pos < base + 0x400; pos += 4)
			if (ram[pos] == (uint16_t)s_blm->end_marker) {
				last = pos - 3;
				break;
			}
		for (int pos = last - base; pos >= 0; pos -= 4) {
			s_snap->blspr[n].code = ram[base + pos] & 0x7fff;
			s_snap->blspr[n].attr = ram[base + pos + 1];
			s_snap->blspr[n].x = (int16_t)((ram[base + pos + 2] & 0x1ff) + s_blm->sprite_xoff + 49);
			s_snap->blspr[n].y = (int16_t)(256 - (ram[base + pos - 1] & 0x1ff) - 16);
			n++;
		}
		s_snap->nblspr = n;
	} else {	// bootleg_render_sprites: the list's end marker searched from the top, drawn from it down
		const int base = bls.sprite_base / 2;
		const uint16_t *ram = s_blspram ? s_blspram : b.gfxram;
		const int size = s_blspram ? 0x2000 : 0x20000;
		int last = 0x1ffc, n = 0;
		for (int pos = 0x1ffc - base; pos >= 0; pos -= 4)
			if (base + pos - 1 >= 0 && ram[base + pos - 1] == (uint16_t)s_blm->end_marker)
				last = pos;
		if (base + last < 0x2000 || !s_blspram)
			for (int pos = last; pos >= 0; pos -= 4) {
				const int i = base + pos;
				if (i + 2 >= size || i < 1)
					continue;
				const uint32_t tile = ram[i];
				if (tile >= s_n16)
					continue;
				s_snap->blspr[n].code = (uint16_t)tile;
				s_snap->blspr[n].attr = ram[i + 1];
				s_snap->blspr[n].x = (int16_t)((ram[i + 2] & 0x1ff) + s_blm->sprite_xoff + 49);
				s_snap->blspr[n].y = (int16_t)(256 - (ram[i - 1] & 0x1ff) - 16);
				n++;
			}
		s_snap->nblspr = n;
	}
	rbx_video_frame_done();
	m68k_bus_hold_irq(s_blm->irq);
}

static void draw_sprites_bl(int y0, int y1)   // (the first drawn decides: drawn here last)
{
	memset(s_scnt + y0 * VIS_W, 0, (size_t)VIS_W * (size_t)(y1 - y0));
	for (int k = s_snap->nblspr - 1; k >= 0; k--) {
		const int sy = s_snap->blspr[k].y;
		if (sy - VIS_Y0 + 16 <= y0 || sy - VIS_Y0 >= y1)
			continue;
		const uint16_t at = s_snap->blspr[k].attr;
		draw_one(s_snap->blspr[k].code, at & 0x1f, (at >> 5) & 1, (at >> 6) & 1, s_snap->blspr[k].x, sy, y0, y1);
	}
}

// ---- the board ----
static void bl_reset(void)
{
	memset(&bls, 0, offsetof(__typeof__(bls), state_end));
	bls.sprite_base = s_blm->sprite_base;
	if (s_blspram)
		memset(s_blspram, 0, 0x4000);
	switch (s_blm->sound) {
	case BLS_FCRASH:
		bl_zbank(0);
		for (int c = 0; c < 2; c++)
			msm5205_reset(&s_bmsm[c]);
		rbx_ym_reset(1);
		break;
	case BLS_FFBLB:
		memset(s_zmap + 0x80, 0, 0x80 * sizeof(s_zmap[0]));
		break;
	case BLS_KODB:
		bl_zbank(0);
		break;
	case BLS_5205:
		bl_zbank(0);
		for (int c = 0; c < 2; c++)
			msm5205_reset(&s_bmsm[c]);
		break;
	case BLS_PIC:
		if (s_blm->pic)
			pic16c5x_reset(&s_blpic);
		s_blpic_frac = 0;
		s_oki.rate = 1000000 / (s_blm->map == BLM_SLAMPIC2 ? 165 : 132);
		break;
	}
	if (s_blwram)
		memset(s_blwram, 0, bl_wram_size[s_blm->workram]);
	bl_zhandlers(&s_z80);
	if (s_blm->map == BLM_SGYXZ || s_blm->map == BLM_WOFABL) {   // MACHINE_RESET(sgyxz): fixed layer masks
		b.cps_b[s_blm->mask[2] / 2] = 0x1ff;
		b.cps_b[s_blm->mask[3] / 2] = 0x1ff;
	}
}

static void bl_exit(void)
{
	if (s_bl_eep)
		eepser_nv_save(&s_eeprom);
	s_bl_eep = 0;
	if (s_bl && s_blm->sound == BLS_FCRASH)
		rbx_ym_exit(1);
	free(s_blspram);
	s_blspram = NULL;
	free(s_blwram);
	s_blwram = NULL;
}

static int bl_state(void *ctx, int load)
{
	int rc = rbx_state_io(ctx, "cps1bl", &bls, (uint32_t)offsetof(__typeof__(bls), state_end));
	rc |= rbx_state_io(ctx, "mcyc", &q.mcyc, sizeof(q.mcyc));
	if (s_blspram)
		rc |= rbx_state_io(ctx, "blspr", s_blspram, 0x4000);
	if (s_blwram)
		rc |= rbx_state_io(ctx, "blwram", s_blwram, bl_wram_size[s_blm->workram]);
	if (s_blm->sound == BLS_PIC && s_blm->pic) {
		rc |= rbx_state_io(ctx, "blpic", &s_blpic, (uint32_t)pic16c5x_state_size());
		rc |= rbx_state_io(ctx, "blpicf", &s_blpic_frac, sizeof(s_blpic_frac));
	}
	if (s_blm->sound == BLS_FCRASH || s_blm->sound == BLS_5205)
		rc |= rbx_state_io(ctx, "msm", s_bmsm, sizeof(s_bmsm));
	if (s_blm->sound == BLS_FCRASH)
		rc |= rbx_ym_state(1, ctx, load);
	if (s_bl_eep)
		rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
	return rc;
}

static void bl_restore(void)
{
	s_bmsm[0].vck = s_blm->sound == BLS_FCRASH ? bl_msm_vck0 : NULL;
	s_bmsm[1].vck = s_blm->sound == BLS_FCRASH ? bl_msm_vck1 : NULL;
	if (s_blm->sound == BLS_PIC)
		s_oki.rate = 1000000 / (s_blm->map == BLM_SLAMPIC2 ? 165 : 132);
	if (s_blm->sound == BLS_FCRASH || s_blm->sound == BLS_KODB || s_blm->sound == BLS_5205)
		bl_zbank(b.zbank);
	else if (s_blm->sound == BLS_FFBLB)
		memset(s_zmap + 0x80, 0, 0x80 * sizeof(s_zmap[0]));
	bl_zhandlers(&s_z80);
}

static int bl_init(const rbx_game *g)
{
	s_bl = bl_find(g->machine);
	s_blm = &bl_machines[s_bl - 1];
	s_bl_vid = !s_blm->cps1_video;
	s_bl_nobright = s_blm->nobright;
	s_cps2 = s_cps2_wide = s_xm6p = s_cps2_dead = s_qs = s_pang3 = s_upd = s_c2dial = 0;
	rbx_set_rstick_dial(0);
	s_cfg = NULL;   // (cps1_v.cpp: by the set's name, else the "cps2" configuration)
	for (const struct CPS1config *c = cps1_config_table; c->name; c++)
		if (!strcmp(c->name, g->set))
			s_cfg = c;
	for (const struct CPS1config *c = cps1_config_table; !s_cfg && c->name; c++)
		if (!strcmp(c->name, "cps2"))
			s_cfg = c;
	if (!s_cfg) {
		rbx_fail("%s: no CPS-B configuration", g->set);
		return -1;
	}
	switch (s_cfg->bootleg_kludge & 15) {   // cps1_get_video_base's scroll offsets
	case 0x01: s_kx[0] = -0x0c; s_kx[1] = -0x0e; s_kx[2] = -0x10; break;
	case 0x02: s_kx[0] = s_kx[1] = s_kx[2] = -0x10; break;
	case 0x03: s_kx[0] = -0x08; s_kx[1] = -0x0b; s_kx[2] = -0x0c; break;
	case 0x0e: s_kx[0] = 0xffba; s_kx[1] = 0xffc0; s_kx[2] = 0xffba; break;
	case 0x0f: s_kx[0] = s_kx[1] = s_kx[2] = 0xffc0; break;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("audiocpu", &s_zrom_size);
	s_gfx = rbx_region("gfx", &s_gfx_size);
	const int no_oki = s_blm->sound == BLS_FCRASH || s_blm->sound == BLS_5205;
	s_oki_rom = no_oki ? NULL : rbx_region("oki", &s_oki_size);
	if (!s_rom || (!s_zrom && s_blm->sound != BLS_PIC) || !s_gfx || (!no_oki && !s_oki_rom)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!s_zrom)
		s_zrom_size = 0;
	s_araw = s_blm->map == BLM_SLAMPIC ? rbx_region("audiorom_raw", &s_araw_size) : NULL;
	m68k_bus_swap16(s_rom, s_rom_size);
	if (s_blm->map == BLM_SF2M1 && s_rom_size > 0x64e)   // init_sf2m1: fix priorities
		((uint16_t *)s_rom)[0x64e / 2] = 0x6046;
	if (s_blm->map == BLM_PUNIPIC && s_rom_size > 0x4df8) {   // init_punipic: set data pointers
		uint16_t *r = (uint16_t *)s_rom;
		r[0x5a8 / 2] = 0x4e71;
		r[0x4df0 / 2] = 0x33ed;
		r[0x4df2 / 2] = 0xdb2e;
		r[0x4df4 / 2] = 0x0080;
		r[0x4df6 / 2] = 0x0152;
		r[0x4df8 / 2] = 0x4e75;
	} else if (s_blm->map == BLM_PUNIPIC3 && s_rom_size > 0x5a8) {   // init_punipic3
		((uint16_t *)s_rom)[0x5a6 / 2] = 0x4e71;
		((uint16_t *)s_rom)[0x5a8 / 2] = 0x4e71;
	}
	if (s_blm->gfxfix == 1) {   // init_captcommb2: the graphics' bits 2 and 4 swapped, the test screen patch
		for (uint32_t i = 0; i < s_gfx_size; i++) {
			const uint8_t x = s_gfx[i];
			s_gfx[i] = (uint8_t)((x & 0xeb) | ((x >> 2) & 4) | ((x << 2) & 0x10));
		}
		if (s_rom_size > 0x7b0) {
			s_rom[0x65c] = 0x68;
			s_rom[0x7b0] = 0x68;
		}
	} else if (s_blm->gfxfix == 2)   // init_sf2mdtb
		for (uint32_t i = 0; i + 8 <= s_gfx_size; i += 8) {
			uint8_t t = s_gfx[i + 1];
			s_gfx[i + 1] = s_gfx[i + 4];
			s_gfx[i + 4] = t;
			t = s_gfx[i + 3];
			s_gfx[i + 3] = s_gfx[i + 6];
			s_gfx[i + 6] = t;
		}
	decode_gfx();
	s_cpu_clock = s_blm->cpu_clock;
	s_cpsb_base = 0x800140;
	s_bl_lines = s_blm->cps_screen ? LINES : 256;
	s_bl_fmhz = s_blm->cps_screen ? FRAME_MHZ : 60000;
	memset(&b, 0, sizeof(b));
	if ((s_blm->spram && !(s_blspram = (uint16_t *)calloc(1, 0x4000))) || (s_blm->workram && !(s_blwram = (uint8_t *)calloc(1, bl_wram_size[s_blm->workram])))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus.read8 = bl_r8;
	m68k_bus.read16 = bl_r16;
	m68k_bus.write8 = bl_w8;
	m68k_bus.write16 = bl_w16;
	m68k_bus_map(0, 0x3fffff, s_rom, s_rom_size, 1, 0);
	m68k_bus_map(0x900000, s_blm->map == BLM_SF2M1 ? 0x93ffff : 0x92ffff, b.gfxram, s_blm->map == BLM_SF2M1 ? 0x40000 : 0x30000, 1, 1);
	if (s_blm->map == BLM_SLAMPIC2)   // (the graphics RAM mirrored by 0x6c0000)
		for (uint32_t k = 1; k < 16; k++) {
			const uint32_t at = 0x900000 | ((k & 1) ? 0x040000 : 0) | ((k & 2) ? 0x080000 : 0) | ((k & 4) ? 0x200000 : 0) | ((k & 8) ? 0x400000 : 0);
			m68k_bus_map(at, at + 0x2ffff, b.gfxram, 0x30000, 1, 1);
		}
	m68k_bus_map(0xff0000, 0xffffff, b.ram, 0x10000, 1, 1);
	if (s_blm->spram == 2) {   // init_kodb: both halves the same sprite RAM
		m68k_bus_map(0x900000, 0x903fff, s_blspram, 0x4000, 1, 1);
		m68k_bus_map(0x904000, 0x907fff, s_blspram, 0x4000, 1, 1);
	} else if (s_blm->spram == 5) {   // init_slampic2
		m68k_bus_map(0x930000, 0x933fff, s_blspram, 0x4000, 1, 1);
		m68k_bus_map(0xff0000, 0xff3fff, s_blspram, 0x4000, 1, 1);
	} else if (s_blm->spram == 4) {   // init_sf2b
		m68k_bus_map(0x700000, 0x703fff, s_blspram, 0x4000, 1, 1);
		m68k_bus_map(0x704000, 0x707fff, s_blspram, 0x4000, 1, 1);
	} else if (s_blspram)   // (wofr1bl: the word at 0x990000 through bl_w16m, the sprite base)
		m68k_bus_map(0x990000, 0x993fff, s_blspram, 0x4000, 1, s_blm->map != BLM_WOFR1BL && s_blm->map != BLM_WOFPIC);
	if (s_blwram)
		m68k_bus_map(bl_wram_base[s_blm->workram], bl_wram_base[s_blm->workram] + bl_wram_size[s_blm->workram] - 1, s_blwram,
		             bl_wram_size[s_blm->workram], 1, 1);
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_in2 = rbx_port_find("IN2");
	s_port_in3 = rbx_port_find("IN3");
	s_port_dsw[0] = rbx_port_find("DSWA");
	s_port_dsw[1] = rbx_port_find("DSWB");
	s_port_dsw[2] = rbx_port_find("DSWC");
	s_bl_eep = s_blm->map == BLM_WOFR1BL || (s_blm->sound == BLS_PIC && s_blm->map != BLM_SLAMPIC2);
	if (s_bl_eep) {
		eepser_init(&s_eeprom, EEPSER_93CXX, 128, 8, s_cpu_clock);
		uint32_t esz;
		const uint8_t *e = rbx_region("eeprom", &esz);
		if (e)
			eepser_default(&s_eeprom, e, esz);
		eepser_nv_load(&s_eeprom, g->set);
	}
	s_snap = calloc(1, sizeof(*s_snap));
	int bad = !s_snap;
	uint32_t rate = 0;
	if (!bad && s_blm->sound == BLS_PIC) {   // (0.30; slampic2 0.80, pin 7 low)
		oki_init(&s_oki, 1000000, s_blm->map != BLM_SLAMPIC2, s_oki_rom, s_oki_size, s_blm->map == BLM_SLAMPIC2 ? 205 : 77);
		if (s_blm->map != BLM_SLAMPIC2)
			s_oki.read = bl_pic_oki_read;
		rate = s_oki.rate;
		if (s_blm->pic) {
			uint32_t psz;
			const uint8_t *pr = rbx_region("pic", &psz);
			if (!pr) {
				rbx_fail("%s: ROM regions missing", g->set);
				cps1_exit();
				return -1;
			}
			pic16c5x_init(&s_blpic, PIC16C57, pr, psz, NULL);
			s_blpic.read_port = bl_pic_read;
			s_blpic.write_port = bl_pic_write;
		}
	} else if (!bad && s_blm->sound == BLS_FFBLB) {
		oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 77);   // (pin 7 high, 0.30)
		s_oki.read = bl_oki_read;
		rate = s_oki.rate;
	} else if (!bad) {
		rbx_ym_config yc;
		memset(&yc, 0, sizeof(yc));
		if (s_blm->sound == BLS_FCRASH) {   // 2 x YM2203 at 4 MHz: the SSG 0.10, the FM 1.0
			yc.type = RBX_YM2203;
			yc.clock = s_blm->z_clock;
			yc.gain[0] = yc.gain[1] = yc.gain[2] = 26;
			yc.gain[3] = 256;
			bad = rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1) || rbx_ym_init(1, &yc) || rbx_ym_set_async(1, 1);
			msm5205_init(&s_bmsm[0], 24000000 / 64, MSM5205_S96_4B, bl_msm_vck0);
			msm5205_init(&s_bmsm[1], 24000000 / 64, MSM5205_S96_4B, bl_msm_vck1);
		} else {
			yc.type = RBX_YM2151;
			yc.clock = s_blm->sound == BLS_5205 ? s_blm->z_clock : Z80_CLOCK;
			yc.gain[0] = yc.gain[1] = 90;   // (0.35)
			yc.irq = s_blm->sound == BLS_5205 ? NULL : ym_irq;   // (cps1bl_5205: the IRQ pin not used)
			bad = rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1);
			if (s_blm->sound == BLS_5205) {   // 400 kHz: the first S96 4-bit, the second its slave (both driven here)
				msm5205_init(&s_bmsm[0], 400000, MSM5205_SEX_4B, NULL);
				msm5205_init(&s_bmsm[1], 400000, MSM5205_SEX_4B, NULL);
			} else
				oki_init(&s_oki, 1000000, 1, s_oki_rom, s_oki_size, 77);
		}
		if (!bad)
			rate = rbx_ym_rate(0);
	}
	if (!bad) {
		s_mix_cap = (int)(rate / 50) + 256;
		s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
		bad = !s_mix || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 0xc00);
	}
	if (bad) {
		rbx_fail("%s: out of memory", g->set);
		cps1_exit();
		return -1;
	}
	cps1_reset();
	return 0;
}
