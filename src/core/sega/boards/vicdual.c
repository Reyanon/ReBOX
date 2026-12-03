/*  Sega / Gremlin VIC Dual (Depthcharge, Safari, Frogs, Space Attack, Head On / Head On 2 and their bootlegs, Invinco,
    the dual games, N-Sub, Samurai, Tranquillizer Gun, Space Trek, Carnival, Borderline, Digger, Pulsar, Heiankyo
    Alien, Alpha Fighter / Head On, Wanted). Ported from MAME 0.289 src/mame/sega/vicdual.cpp, vicdual_v.cpp,
    vicdual-97269pb.cpp, vicdual-97271p.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari; the N-Sub
    boards: Ariane Fugmann).
    A Z80 (Depthcharge: an 8080) at 1.93 MHz without interrupts: a coin resets the CPU (Head On Sidam bootlegs: NMI)
    and raises the coin status bit for 70 ms. A 32 x 28 character screen from RAM characters, black and white or
    colours from a PROM by the character's top bits and a palette bank (N-Sub: the 97269-P-B background gradients),
    drawn as MAME draws it: up to the beam at each video write (update_partial). The timing inputs (64V, vblank,
    composite blank, the 500 Hz timer) are read at the CPU's beam position.
    Sound as MAME: the sample players (Depthcharge, Invinco, Pulsar, Carnival, N-Sub: MAME's sample sets
    samples/<set>.zip, silent without them) and Carnival's music board (an 8035 with an AY-3-8912, or with an 8253 and
    three 1-bit DACs). Not emulated: Head On's discrete sound (also Head On 2, Space Attack / Head On, Invinco /
    Head On 2, Head On N) and the netlist sound boards of Frogs and Borderline / Tranquillizer Gun: silent there
    (DECISIONS.md); the other games have no sound in MAME either.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../cpu/i8080/i8080.h"
#include "../../cpu/mcs48/mcs48.h"
#include "../../sound/ay8910.h"
#include "../../sound/samples.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 1933560                // 15.46848 MHz / 8
#define LINE_CLK 123                  // 328 pixels x 3 / 8
#define HTOTAL 328
#define VTOTAL 262
#define VBSTART 224
#define HSEND 0x130
#define FPS_MHZ 60000                 // 5.15616 MHz / (328 x 262)
#define FRAME_CLK (LINE_CLK * VTOTAL)
#define AY_HZ 1193181                 // 3.579545 MHz / 3: the AY-3-8912, the 8253
#define MUSIC_HZ 3579545              // the 8035
#define NCH 13                        // sample channels
#define MIX_CAP 4096

enum { M_DEPTHCH, M_SAFARI, M_FROGS, M_SSPACEAT, M_SSPACAHO, M_HEADON, M_HEADONN, M_HEADONS, M_HEADON2, M_HEADON2BW,
	M_INVHO2, M_NSUB, M_NSUBC, M_SAMURAI, M_INVINCO, M_CARHNTDS, M_INVDS, M_TRANQGUN, M_SPACETRK, M_CARNIVAL,
	M_CARNIVALB, M_CARNIVALH, M_BRDRLINE, M_BRDRLINET, M_DIGGER, M_PULSAR, M_HEIANKYO, M_ALPHAHO, M_COUNT };
static const char *const s_mnames[M_COUNT] = { "depthch", "safari", "frogs", "sspaceat", "sspacaho", "headon",
	"headonn", "headons", "headon2", "headon2bw", "invho2", "nsub", "nsubc", "samurai", "invinco", "carhntds", "invds",
	"tranqgun", "spacetrk", "carnival", "carnivalb", "carnivalh", "brdrline", "brdrlinet", "digger", "pulsar",
	"heiankyo", "alphaho" };

enum { IOR_A, IOR_B, IOR_PORTS };     // A: offset bit 0 IN0, bit 3 IN1; B: bits 0 / 2 / 3: IN0 / IN1 / IN2
enum { VID_BW, VID_COLOR, VID_BW_OR_COLOR };
enum { SND_NONE, SND_DEPTHCH, SND_INVINCO, SND_PULSAR, SND_CARNIVAL, SND_NSUB };

static int s_m, s_ior, s_vid, s_snd, s_iomask, s_is8080, s_headonsa, s_carnb;
static uint16_t s_rom_mask, s_ram_base;   // ROM: a & rom_mask below rom_top; RAM: from ram_base, 4 KB mirrored
static uint32_t s_rom_top;
static uint8_t *s_rom, *s_prom, *s_grad, *s_mrom;
static uint8_t s_promv[0x20];
static uint32_t s_rom_size, s_prom_size, s_mrom_size;
static int s_port_in[4], s_port_coin, s_port_colorbw, s_port_fake[2], s_port_coinage;
static z80 s_z;
static i8080_t s_c80;
static mcs48 s_mcu;
static ay8910_t s_ay;
static uint32_t s_rate;

// the IPT_CUSTOM fields by handler (MAME's PORT_READ_LINE_MEMBER names, from the game table)
enum { CU_NONE, CU_64V, CU_VBLANK, CU_CBLANK, CU_TIMER, CU_COIN, CU_FAKE, CU_SAMURAI };
typedef struct { int8_t port; uint8_t kind; uint32_t mask; int param; } custom_t;
static custom_t s_cu[24];
static int s_ncu;

// samples: per game, the rules MAME's audio write handlers follow
typedef struct { uint8_t port, mask, rise, stop, ch, samp, loop; } srule_t;
static const srule_t *s_rules;
static int s_nrules;
static int16_t *s_samp[NCH];
static uint32_t s_samp_len[NCH];

static int32_t *s_mix;
static int s_mix_n;
static uint8_t *s_fb, *s_snapfb;      // 256 x 224 pens: drawn at the beam / the frame render shows

typedef struct { uint8_t mode, rw, wmsb, wlatch, out, loaded, armed, pad; uint16_t count, value; } pitc_t;

static struct vd_state {
	uint8_t ram[0x1000];              // 0x000 video RAM, 0x400 RAM, 0x800 character RAM (+ Safari's 4 KB below)
	uint8_t ram2[0x1000];
	uint8_t coin_status, palette_bank, nsub_bank, samurai_prot, prot_ret, prev_val, nsubc_prot;
	uint8_t port_state[3];            // (the sample rules' ports: 1, 2, the N-Sub board)
	uint8_t coin_last, musicdata, musicbus, mcu_reset;
	int64_t clk;                      // the main CPU's frame start (vblank), in clocks since power on
	int64_t coin_clear;               // the coin status timer (clock), 0 = none
	int64_t nsub_next;                // N-Sub's 150 ms coin pulse timer
	int nsub_coin_counter, nsub_play_counter;
	int drawn;                        // the lines drawn this frame (update_partial)
	uint32_t ch_pos[NCH];
	int8_t ch_idx[NCH];
	uint8_t ch_loop[NCH];
	pitc_t pit[3];
	uint64_t frac_m, frac_a;
	int64_t run_end;                  // (8080: s_run_end at the frame's end)
	uint32_t pit_acc, pit_div;
	uint8_t coins_last;
	uint8_t state_end;
} b;

// ---- beam position (MAME's screen: the frame starts at vblank, line 224) ----
static int64_t s_run_end;            // (8080: the clock the current run ends at; the time = end - icount)
// (Z80: our core counts an instruction's clocks before running it; MAME's makes its I/O access 4 clocks and its
// memory write 3 clocks before the instruction's end)
static int s_access_adj;
static int64_t cur_clk(void)          // the main CPU's clock since power on
{
	if (s_is8080)
		return s_run_end - s_c80.s.icount;
	return b.clk + (long)(s_z.cyc - (unsigned long)b.clk) - s_access_adj;
}
static void beam(int *vpos, int *hpos)
{
	const int64_t px = ((cur_clk() - b.clk) * 16 + 3) / 6;   // (MAME rounds to the nearest pixel)
	*hpos = (int)(px % HTOTAL);
	*vpos = (int)((VBSTART + px / HTOTAL) % VTOTAL);
}
static int get_vcounter(void)
{
	int v, h;
	beam(&v, &h);
	if (h >= HSEND)
		v = (v + 1) % VTOTAL;
	return v;
}

// ---- video ----
static const uint32_t s_pens[8] = { 0x000000, 0x00ff00, 0x0000ff, 0x00ffff, 0xff0000, 0xffff00, 0xff00ff, 0xffffff };

static int color_mode(void)
{
	if (s_vid == VID_BW_OR_COLOR)
		return (rbx_port_read(s_port_colorbw) & 1) ? 0 : 1;
	return s_vid == VID_COLOR;
}

static void draw_line(int y)
{
	uint8_t *d = s_fb + y * 256;
	const uint8_t *vram = b.ram, *cram = b.ram + 0x800;
	const int color = color_mode() && s_prom;
	for (int cx = 0; cx < 32; cx++) {
		const uint8_t code = vram[(y >> 3 << 5) | cx];
		uint8_t data = cram[(code << 3) | (y & 7)];
		uint8_t back = 0, fore = 7;
		if (color) {
			const uint8_t p = s_prom[((code >> 5) | (b.palette_bank << 3)) & (s_prom_size - 1)];
			back = (p >> 1) & 7;
			fore = (p >> 5) & 7;
		}
		for (int i = 0; i < 8; i++, data <<= 1) {
			// (97269-P-B choose_pen; MAME keeps its result as the cell's background, so a "no gradient" entry
			// repeats the last gradient pen up to the next character)
			uint8_t pen = back;
			if (color && s_grad && (b.nsub_bank & 0x04)) {
				const int x = cx * 8 + i;
				uint8_t off = (uint8_t)(((x + 5) & 0xff) / 2);
				if (b.nsub_bank & 0x08)
					off |= 0x80;
				const uint8_t gf = s_grad[off];
				if ((gf >> 4) == 0x1) pen = (uint8_t)(8 + (gf & 0x0f));
				else if ((gf >> 4) == 0x4) pen = (uint8_t)(24 + (gf & 0x0f));
				back = pen;
			}
			d[cx * 8 + i] = (data & 0x80) ? fore : pen;
		}
	}
}

static void update_partial(int upto)   // draw the visible lines up to and including upto
{
	if (upto >= VBSTART)
		upto = VBSTART - 1;
	while (b.drawn <= upto)
		draw_line(b.drawn++);
}
static void video_write(void)   // (a write the picture shows: drawn up to the beam first)
{
	int v, h;
	beam(&v, &h);
	if (v < VBSTART)
		update_partial(v);
}

static void vd_render(void)
{
	for (int i = 0; i < 8; i++)
		rbx_video.palette[i] = s_pens[i];
	for (int k = 0; k < 16; k++) {
		rbx_video.palette[8 + k] = (uint32_t)((0x80 + k * 8) << 8) | 0xff;
		rbx_video.palette[24 + k] = (uint32_t)(k * 0x11);
	}
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VBSTART; y++)
		for (int x = 0; x < 256; x++)
			bm[y * rbx_video.pitch + x] = s_snapfb[y * 256 + x];
}

// ---- samples ----
static void samp_start(int ch, int idx, int loop)
{
	if (ch >= NCH || idx >= NCH || !s_samp[idx])
		return;
	b.ch_idx[ch] = (int8_t)idx;
	b.ch_pos[ch] = 0;
	b.ch_loop[ch] = (uint8_t)loop;
}
static void sound_port_w(int port, uint8_t data)
{
	const uint8_t changed = b.port_state[port] ^ data;
	b.port_state[port] = data;
	for (int i = 0; i < s_nrules; i++) {
		const srule_t *r = &s_rules[i];
		if (r->port != port || !(changed & r->mask) || ((data & r->mask) != 0) != r->rise)
			continue;
		if (r->stop)
			b.ch_idx[r->ch] = -1;
		else
			samp_start(r->ch, r->samp, r->loop);
	}
}

#define R(p, m, rise, stop, ch, s, loop) { p, m, rise, stop, ch, s, loop }
static const char *const s_depthch_names[] = { "longex", "shortex", "spray", "bonus", "sonar", NULL };
static const srule_t s_depthch_rules[] = {
	R(0, 0x01, 1, 0, 0, 0, 0), R(0, 0x02, 1, 0, 1, 1, 0), R(0, 0x04, 1, 0, 2, 2, 0), R(0, 0x08, 1, 0, 4, 4, 1),
	R(0, 0x08, 0, 1, 4, 0, 0), R(0, 0x08, 0, 0, 3, 3, 0),
};
static const char *const s_invinco_names[] = { "saucer", "move1", "move2", "fire", "invhit", "shiphit", "move3", "move4", NULL };
static const srule_t s_invinco_rules[] = {
	R(1, 0x04, 0, 0, 0, 0, 0), R(1, 0x08, 0, 0, 1, 1, 0), R(1, 0x10, 0, 0, 2, 2, 0), R(1, 0x20, 0, 0, 3, 3, 0),
	R(1, 0x40, 0, 0, 4, 4, 0), R(1, 0x80, 0, 0, 5, 5, 0),
};
static const char *const s_pulsar_names[] = { "clang", "key", "alienhit", "phit", "ashoot", "pshoot", "bonus", "sizzle",
	"gate", "birth", "hbeat", "movmaze", NULL };
static const srule_t s_pulsar_rules[] = {
	R(0, 0x01, 0, 0, 0, 0, 0), R(0, 0x02, 0, 0, 1, 1, 0), R(0, 0x04, 0, 0, 2, 2, 0), R(0, 0x08, 0, 0, 3, 3, 0),
	R(0, 0x10, 0, 0, 4, 4, 0), R(0, 0x20, 0, 0, 5, 5, 0), R(0, 0x40, 0, 0, 6, 6, 0),
	R(1, 0x01, 0, 0, 7, 7, 0), R(1, 0x02, 0, 0, 0, 8, 0), R(1, 0x02, 1, 1, 0, 0, 0), R(1, 0x04, 0, 0, 9, 9, 0),
	R(1, 0x08, 0, 0, 10, 10, 1), R(1, 0x08, 1, 1, 10, 0, 0), R(1, 0x10, 0, 0, 11, 11, 1), R(1, 0x10, 1, 1, 11, 0, 0),
};
static const char *const s_carnival_names[] = { "bear", "bonus1", "bonus2", "clang", "duck1", "duck2", "duck3",
	"pipehit", "ranking", "rifle", NULL };
static const srule_t s_carnival_rules[] = {
	R(0, 0x01, 0, 0, 9, 9, 0), R(0, 0x02, 0, 0, 3, 3, 0), R(0, 0x04, 0, 0, 4, 4, 1), R(0, 0x04, 1, 1, 4, 0, 0),
	R(0, 0x08, 0, 0, 5, 5, 1), R(0, 0x08, 1, 1, 5, 0, 0), R(0, 0x10, 0, 0, 6, 6, 1), R(0, 0x10, 1, 1, 6, 0, 0),
	R(0, 0x20, 0, 0, 7, 7, 0), R(0, 0x40, 0, 0, 1, 1, 0), R(0, 0x80, 0, 0, 2, 2, 0),
	R(1, 0x04, 0, 0, 0, 0, 0), R(1, 0x20, 0, 0, 8, 8, 0),
};
static const char *const s_nsub_names[] = { "SND_EXPL_L0", "SND_EXPL_L1", "SND_SONAR", "SND_LAUNCH0", "SND_LAUNCH1",
	"SND_WARNING0", "SND_WARNING1", "SND_EXPL_S0", "SND_EXPL_S1", "SND_BONUS0", "SND_BONUS1", "SND_CODE", "SND_BOAT", NULL };
static const srule_t s_nsub_rules[] = {
	R(2, 0x01, 0, 0, 5, 5, 1), R(2, 0x01, 0, 1, 6, 0, 0), R(2, 0x01, 1, 0, 6, 6, 0), R(2, 0x01, 1, 1, 5, 0, 0),
	R(2, 0x02, 0, 0, 2, 2, 1), R(2, 0x02, 1, 1, 2, 0, 0),
	R(2, 0x04, 0, 0, 3, 3, 1), R(2, 0x04, 0, 1, 4, 0, 0), R(2, 0x04, 1, 0, 4, 4, 0), R(2, 0x04, 1, 1, 3, 0, 0),
	R(2, 0x08, 0, 0, 0, 0, 1), R(2, 0x08, 0, 1, 1, 0, 0), R(2, 0x08, 1, 0, 1, 1, 0), R(2, 0x08, 1, 1, 0, 0, 0),
	R(2, 0x10, 0, 0, 7, 7, 1), R(2, 0x10, 0, 1, 8, 0, 0), R(2, 0x10, 1, 0, 8, 8, 0), R(2, 0x10, 1, 1, 7, 0, 0),
	R(2, 0x20, 0, 0, 9, 9, 1), R(2, 0x20, 0, 1, 10, 0, 0), R(2, 0x20, 1, 0, 10, 10, 0), R(2, 0x20, 1, 1, 9, 0, 0),
	R(2, 0x40, 0, 0, 11, 11, 1), R(2, 0x40, 1, 1, 11, 0, 0), R(2, 0x80, 0, 0, 12, 12, 1), R(2, 0x80, 1, 1, 12, 0, 0),
};

// ---- Carnival's music board ----
static void psg_latch(void)
{
	if (b.musicbus & 1) {
		if (b.musicbus & 2) ay8910_address_w(&s_ay, b.musicdata);
		else ay8910_data_w(&s_ay, b.musicdata);
	}
}
static void pit_write(int offset, uint8_t data);
static void mcu_port_w(void *u, int port, uint8_t v)
{
	(void)u;
	if (!s_carnb) {
		if (port == 1) { b.musicdata = v; psg_latch(); }
		else { b.musicbus = (v >> 6) & 3; psg_latch(); }
	} else {
		if (port == 1)
			b.musicdata = v;
		else {
			if (~b.musicbus & v & 0x80)
				pit_write((v >> 5) & 3, b.musicdata);
			b.musicbus = v;
		}
	}
}
static int mcu_test_r(void *u, int t)
{
	(void)u;
	return t == 1 ? (~b.port_state[1] >> 3) & 1 : 0;
}

// the 8253 (carnivalb), a clock at a time: modes 0, 2, 3 (as exidy.c)
static void pit_write(int offset, uint8_t data)
{
	if (offset == 3) {
		const int ch = data >> 6;
		if (ch == 3 || !(data & 0x30))
			return;
		pitc_t *c = &b.pit[ch];
		c->rw = (data >> 4) & 3;
		c->mode = (data >> 1) & 7;
		if (c->mode > 5) c->mode &= 3;
		c->wmsb = 0;
		c->armed = 0;
		c->out = c->mode == 0 ? 0 : 1;
		return;
	}
	pitc_t *c = &b.pit[offset];
	switch (c->rw) {
	case 1: c->count = data; break;
	case 2: c->count = (uint16_t)(data << 8); break;
	default:
		if (!c->wmsb) { c->wlatch = data; c->wmsb = 1; return; }
		c->count = (uint16_t)(data << 8 | c->wlatch);
		c->wmsb = 0;
		break;
	}
	c->loaded = 1;
	c->armed = 1;
}
static void pit_clock(pitc_t *c)
{
	if (!c->armed)
		return;
	if (c->loaded) {
		c->value = c->count;
		c->loaded = 0;
		if (c->mode == 0) c->out = 0;
		return;
	}
	const uint32_t n = c->count ? c->count : 0x10000;
	switch (c->mode) {
	case 0:
		if (c->value == 1 && !c->out) c->out = 1;
		c->value--;
		break;
	case 2:
		if (c->value <= 1) { c->value = (uint16_t)n; c->out = 1; }
		else { c->value--; if (c->value == 1) c->out = 0; }
		break;
	default: {
		uint32_t v = c->value ? c->value : 0x10000;
		const uint32_t step = (v == n && (n & 1)) ? (c->out ? 1 : 3) : 2;
		if (v <= step) { c->out ^= 1; c->value = (uint16_t)n; }
		else c->value = (uint16_t)(v - step);
		break;
	}
	}
}

// ---- inputs ----
static uint32_t port_read(int idx)
{
	const int p = s_port_in[idx];
	if (p < 0)
		return 0xff;
	for (int i = 0; i < s_ncu; i++) {
		const custom_t *c = &s_cu[i];
		if (c->port != p)
			continue;
		int v = 0;
		switch (c->kind) {
		case CU_64V: v = (get_vcounter() >> 6) & 1; break;
		case CU_VBLANK: v = get_vcounter() < VBSTART; break;
		case CU_CBLANK: {
			int vp, hp;
			beam(&vp, &hp);
			v = get_vcounter() < VBSTART && hp < 256;
			break;
		}
		case CU_TIMER: {   // (machine time as_ticks(500): MAME's clock time, whole seconds + clocks x truncated attoseconds)
			const int64_t c = cur_clk(), sec = c / CPU_HZ, rem = c % CPU_HZ;
			const uint64_t atto = (uint64_t)rem * 517180744326ull;   // (attoseconds per clock, truncated)
			v = (int)((sec * 500 + (int64_t)(atto / 2000000000000000ull)) & 1);
			break;
		}
		case CU_COIN:
			if (b.coin_clear && cur_clk() >= b.coin_clear) { b.coin_status = 0; b.coin_clear = 0; }
			v = b.coin_status;
			break;
		case CU_FAKE: {
			const int fp = s_port_fake[(c->param >> 8) & 1];
			v = (fp >= 0 && (rbx_port_read(fp) & (uint32_t)(c->param & 0xff))) ? 0 : 1;
			break;
		}
		case CU_SAMURAI: {
			const uint32_t ans = b.samurai_prot == 0xab ? 0x02 : b.samurai_prot == 0x1d ? 0x0c : 0;
			v = (int)((ans >> c->param) & 1);
			break;
		}
		default: break;
		}
		// (an active-low custom field reads inverted, as in MAME: rbx_port_custom takes the asserted level)
		rbx_port_custom(p, c->mask, (uint32_t)(v ? c->mask : 0));
	}
	return rbx_port_read(p);
}

static void assert_coin_status(void) { b.coin_status = 1; }

// ---- the main CPU ----
static uint8_t mem_rd(uint16_t a)
{
	if (a < 0x8000) {
		if (a >= s_rom_top) return 0;
		switch (s_m) {
		case M_TRANQGUN: if (a >= 0x4000) return a == 0x7800 ? b.prot_ret : 0; break;
		case M_BRDRLINET: if (a == 0x7800) return b.prot_ret; break;
		case M_CARNIVALH:
			if (a >= 0x4000)
				return b.prev_val == 0x24 ? 0x02 : b.prev_val == 0x66 ? 0x07 : b.prev_val == 0x48 ? 0x03 : 0;
			break;
		case M_NSUBC: if (a == 0x7f00) return b.nsubc_prot; break;
		}
		return s_rom[a & s_rom_mask];
	}
	if (a < s_ram_base)
		return s_m == M_SAFARI ? b.ram2[a & 0x0fff] : 0;
	return b.ram[a & 0x0fff];
}
static void mem_wr(uint16_t a, uint8_t v)
{
	if (a < 0x8000) {
		if (s_m == M_SAMURAI) b.samurai_prot = v;
		else if (s_m == M_TRANQGUN && a == 0x4000)
			b.prot_ret = v == 0xd8 ? 0x02 : v == 0x3a ? 0x01 : v == 0x6a ? 0x06 : b.prot_ret;
		return;
	}
	if (a < s_ram_base) {
		if (s_m == M_SAFARI) b.ram2[a & 0x0fff] = v;
		return;
	}
	if (s_m == M_BRDRLINET && a == 0xe9a8) {
		b.prot_ret = v == 0xd8 ? 0x02 : v == 0x3a ? 0x01 : b.prot_ret;
		return;
	}
	if (s_m == M_NSUBC && a == 0xebe8) {
		if (v == 0x24) b.nsubc_prot = 0x02;
		else if (v == 0x66) b.nsubc_prot = 0x07;
		return;
	}
	if (s_m == M_CARNIVALH && a >= 0xe000 && a < 0xf000)
		b.prev_val = v;
	const uint16_t o = a & 0x0fff;
	if (o < 0x400 || o >= 0x800)
		video_write();
	b.ram[o] = v;
}

static void palette_bank_w(uint8_t data) { video_write(); b.palette_bank = data & 3; }
static void nsub_bank_w(uint8_t data) { video_write(); b.palette_bank = data & 3; b.nsub_bank = data & 0x0c; }

static uint8_t io_rd(uint8_t p)
{
	p &= (uint8_t)s_iomask;
	uint8_t d = 0xff;
	switch (s_ior) {
	case IOR_A:
		if (p & 1) d &= (uint8_t)port_read(0);
		if (p & 8) d &= (uint8_t)port_read(1);
		return d;
	case IOR_B:
		if (p & 1) d &= (uint8_t)port_read(0);
		if (p & 4) d &= (uint8_t)port_read(1);
		if (p & 8) d &= (uint8_t)port_read(2);
		return d;
	default:
		return (uint8_t)port_read(p & 3);
	}
}

static void carnival_audio_2_w(uint8_t data)
{
	sound_port_w(1, data);
	const int reset = !(data & 0x10);
	if (reset && !b.mcu_reset)
		mcs48_reset(&s_mcu);
	b.mcu_reset = (uint8_t)reset;
}

static void io_wr(uint8_t p, uint8_t v)
{
	p &= (uint8_t)s_iomask;
	switch (s_m) {
	case M_DEPTHCH:
		if (p & 1) assert_coin_status();
		if (p & 4) sound_port_w(0, v);
		break;
	case M_SAFARI: case M_FROGS: case M_HEADON: case M_HEADONS: case M_SSPACEAT: case M_HEADON2: case M_HEADON2BW:
	case M_CARNIVALH:
		if (p & 1) assert_coin_status();
		break;
	case M_DIGGER:
		if (p & 1) assert_coin_status();
		if (p & 4) palette_bank_w(v & 3);
		break;
	case M_INVHO2: case M_INVDS:
		if (p & (s_m == M_INVHO2 ? 2 : 1)) sound_port_w(1, v);
		if (p & 8) assert_coin_status();
		if (p & 0x40) palette_bank_w(v);
		break;
	case M_CARHNTDS: case M_SSPACAHO: case M_SPACETRK: case M_ALPHAHO:
		if (p & 8) assert_coin_status();
		if (p & 0x40) palette_bank_w(v);
		break;
	case M_TRANQGUN: case M_BRDRLINET: case M_BRDRLINE:
		if (p & 2) palette_bank_w(v);
		if (p & 8) assert_coin_status();
		break;
	case M_CARNIVAL: case M_CARNIVALB:
		if (p & 1) sound_port_w(0, v);
		if (p & 2) carnival_audio_2_w(v);
		if (p & 8) assert_coin_status();
		if (p & 0x40) palette_bank_w(v);
		break;
	case M_PULSAR:
		if (p & 1) sound_port_w(0, v);
		if (p & 2) sound_port_w(1, v);
		if (p & 8) assert_coin_status();
		if (p & 0x40) palette_bank_w(v);
		break;
	case M_HEIANKYO:
		if (p & 8) assert_coin_status();
		break;
	case M_HEADONN:
		if (p & 2) palette_bank_w((v & 3) ^ 1);
		if (p & 8) assert_coin_status();
		break;
	case M_SAMURAI:
		if (p & 2) palette_bank_w(v);
		if (p & 8) assert_coin_status();
		break;
	case M_NSUB:
		if (p & 1) assert_coin_status();
		if (p & 2) sound_port_w(2, v);
		if (p & 4) nsub_bank_w(v);
		break;
	case M_NSUBC:
		if (p & 1) sound_port_w(2, v);
		if (p & 2) nsub_bank_w(v);
		if (p & 8) assert_coin_status();
		break;
	case M_INVINCO:
		if (p & 1) assert_coin_status();
		if (p & 2) sound_port_w(1, v);
		if (p & 4) palette_bank_w(v);
		break;
	}
}

static uint8_t z_rd(void *u, uint16_t a) { (void)u; return mem_rd(a); }
static void z_wr(void *u, uint16_t a, uint8_t v) { (void)u; s_access_adj = 3; mem_wr(a, v); s_access_adj = 0; }
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; s_access_adj = 4; const uint8_t d = io_rd(p); s_access_adj = 0; return d; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; s_access_adj = 4; io_wr(p, v); s_access_adj = 0; }
static uint8_t c_rd(void *u, uint16_t a) { (void)u; return mem_rd(a); }
static void c_wr(void *u, uint16_t a, uint8_t v) { (void)u; mem_wr(a, v); }
static uint8_t c_in(void *u, uint8_t p) { (void)u; return io_rd(p); }
static void c_out(void *u, uint8_t p, uint8_t v) { (void)u; io_wr(p, v); }
static uint8_t c_ack(void *u, int line) { (void)u; (void)line; return 0xff; }

static void cpu_reset(void)   // (the RESET line pulsed: the registers MAME's device_reset sets, the clock kept)
{
	if (s_is8080) {
		i8080_reset(&s_c80);
		return;
	}
	const unsigned long cyc = s_z.cyc;
	z80_init(&s_z);
	s_z.cyc = cyc;
	s_z.read_byte = z_rd;
	s_z.write_byte = z_wr;
	s_z.port_in = z_in;
	s_z.port_out = z_out;
	s_z.userdata = NULL;
}

static void coin_in(void)
{
	cpu_reset();
	b.coin_clear = cur_clk() + (int64_t)CPU_HZ * 70 / 1000;
}

static void run_main_to(int64_t t)
{
	if (s_is8080) {
		const int64_t start = s_run_end - s_c80.s.icount;
		if (t <= start)
			return;
		s_run_end = t;
		i8080_run(&s_c80, (int)(t - (start + s_c80.s.icount)));   // (icount carries the overshoot)
		return;
	}
	if ((long)(s_z.cyc - (unsigned long)t) < 0) {
		int line = 0;
		z80_run(&s_z, (unsigned long)t, &line, 0);
	}
}

// ---- frame ----
static void coins(void)
{
	if (s_m == M_NSUB) {   // (nsub_coin_in: the coinage counters, a play a 150 ms pulse)
		const uint32_t c = rbx_port_read(s_port_coin), rise = c & ~b.coins_last;
		b.coins_last = (uint8_t)c;
		const int coinage = s_port_coinage >= 0 ? (int)rbx_port_read(s_port_coinage) : 0x09;
		for (int which = 0; which < 3; which++)
			if (rise & (1u << which)) {
				if (which == 2)
					b.nsub_play_counter++;
				else if (which && (~coinage & 0x40))
					b.nsub_play_counter += (coinage >> 3) & 7;
				else if (--b.nsub_coin_counter == 0) {
					b.nsub_coin_counter = coinage & 7;
					b.nsub_play_counter++;
				}
			}
		return;
	}
	const uint32_t c = rbx_port_read(s_port_coin) & 1;
	if (c && !b.coin_last) {
		if (s_headonsa) {   // (headonsa_coin_inserted: NMI, the status for 10 ms)
			z80_gen_nmi(&s_z);
			z80_check_interrupts(&s_z, 0);   // (taken before the next instruction, as MAME)
			b.coin_status = 1;
			b.coin_clear = cur_clk() + (int64_t)CPU_HZ * 10 / 1000;
		} else
			coin_in();
	}
	b.coin_last = (uint8_t)c;
}

static void sound_line(int n)
{
	int32_t buf[64];
	int got = 0;
	if (s_snd == SND_CARNIVAL && !s_carnb) {
		const int mx = ay8910_out_max(&s_ay, (uint32_t)n) < 64 ? ay8910_out_max(&s_ay, (uint32_t)n) : 64;
		memset(buf, 0, sizeof(int32_t) * (size_t)mx);
		got = ay8910_render(&s_ay, (uint32_t)n, buf, mx);
	} else if (s_snd == SND_CARNIVAL) {   // (the 8253 into three 1-bit DACs at 0.15)
		for (int i = 0; i < n; i++) {
			int on = 0;
			for (int k = 0; k < 3; k++) {
				pit_clock(&b.pit[k]);
				on += b.pit[k].armed && b.pit[k].out;
			}
			b.pit_acc += (uint32_t)on;
			if (++b.pit_div == 24) {
				if (got < 64)
					buf[got++] = (int32_t)(b.pit_acc * (32767 * 15 / 100) / 24);
				b.pit_acc = 0;
				b.pit_div = 0;
			}
		}
	}
	for (int i = 0; i < got || (s_snd != SND_CARNIVAL && i < n); i++) {
		int32_t s = i < got ? buf[i] : 0;
		int32_t sm = 0;
		for (int c = 0; c < NCH; c++) {
			const int idx = b.ch_idx[c];
			if (idx < 0) continue;
			sm += s_samp[idx][b.ch_pos[c]];
			if (++b.ch_pos[c] >= s_samp_len[idx]) {
				if (b.ch_loop[c]) b.ch_pos[c] = 0;
				else b.ch_idx[c] = -1;
			}
		}
		s += sm / 2;
		if (s_mix_n < MIX_CAP)
			s_mix[s_mix_n++] = s;
	}
}

static void vd_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	coins();
	const int64_t base = b.clk;
	b.drawn = 0;
	for (int i = 0; i < VTOTAL; i++) {
		const int64_t lend = base + (int64_t)(i + 1) * LINE_CLK;
		if (s_m == M_NSUB && b.nsub_next < lend) {   // (nsub_coin_pulse every 150 ms)
			run_main_to(b.nsub_next);
			if (b.nsub_play_counter > 0) {
				b.nsub_play_counter--;
				coin_in();
			}
			b.nsub_next += (int64_t)CPU_HZ * 150 / 1000;
		}
		run_main_to(lend);
		if (s_snd == SND_CARNIVAL) {
			const int mc = rbx_line_cycles(&b.frac_m, MUSIC_HZ / 15, FPS_MHZ, VTOTAL);
			if (!b.mcu_reset)
				mcs48_execute(&s_mcu, mc);
			sound_line(rbx_line_cycles(&b.frac_a, AY_HZ, FPS_MHZ, VTOTAL));
		} else if (s_snd != SND_NONE)
			sound_line(rbx_line_cycles(&b.frac_a, s_rate, FPS_MHZ, VTOTAL));
	}
	b.clk = base + FRAME_CLK;
	b.run_end = s_run_end;
	// vblank start: the frame (MAME's screen update), then the inputs
	update_partial(VBSTART - 1);
	rbx_video_wait_idle();
	memcpy(s_snapfb, s_fb, 256 * VBSTART);
	rbx_video_frame_done();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	s_mix_n = 0;
}

static void vd_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	for (int i = 0; i < NCH; i++)
		b.ch_idx[i] = -1;
	b.port_state[2] = 0xff;   // (97271-P device_reset)
	if (s_m == M_HEADON2 || s_m == M_HEADON2BW)
		b.palette_bank = 3;
	if (s_m == M_NSUB) {
		b.nsub_coin_counter = s_port_coinage >= 0 ? (int)(rbx_port_read(s_port_coinage) & 7) : 1;
		b.nsub_next = 0;
	}
	s_run_end = 0;
	if (s_is8080) {
		memset(&s_c80.s, 0, sizeof(s_c80.s));
		s_c80.read = c_rd; s_c80.write = c_wr; s_c80.in = c_in; s_c80.out = c_out; s_c80.irq_ack = c_ack;
		s_c80.user = NULL;
		i8080_init(&s_c80, 0);
		i8080_reset(&s_c80);
	} else {
		s_z.cyc = 0;
		cpu_reset();
	}
	if (s_snd == SND_CARNIVAL) {
		mcs48_init(&s_mcu, MCS48_I8035);
		s_mcu.rom = s_mrom;
		s_mcu.rom_mask = 0x3ff;
		s_mcu.port_w = mcu_port_w;
		s_mcu.test_r = mcu_test_r;
		mcs48_reset(&s_mcu);
		ay8910_reset(&s_ay);
	}
	s_mix_n = 0;
}

static int vd_supported(const char *m)
{
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(m, s_mnames[i]))
			return 1;
	return 0;
}

static void vd_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < NCH; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_mix); s_mix = NULL;
	free(s_fb); s_fb = NULL;
	free(s_snapfb); s_snapfb = NULL;
}

static void find_customs(const rbx_game *g)
{
	s_ncu = 0;
	for (int p = 0; g->ports[p].tag; p++)
		for (int f = g->ports[p].first; f < g->ports[p].first + g->ports[p].count; f++) {
			const rbx_ipt_field *fl = &g->fields[f];
			if (fl->type != RBX_IPT_CUSTOM || !fl->name || !fl->name[0] || s_ncu >= 24)
				continue;
			custom_t *c = &s_cu[s_ncu];
			c->port = (int8_t)p;
			c->mask = fl->mask;
			c->param = 0;
			const char *n = fl->name;
			if (!strcmp(n, "get_64v")) c->kind = CU_64V;
			else if (!strcmp(n, "vblank_comp_r")) c->kind = CU_VBLANK;
			else if (!strcmp(n, "cblank_comp_r")) c->kind = CU_CBLANK;
			else if (!strcmp(n, "timer_value_r")) c->kind = CU_TIMER;
			else if (!strcmp(n, "coin_status_r")) c->kind = CU_COIN;
			else if (!strncmp(n, "fake_lives_r<", 13)) { c->kind = CU_FAKE; c->param = (int)strtol(n + 13, NULL, 0); }
			else if (!strncmp(n, "samurai_protection_r<", 21)) { c->kind = CU_SAMURAI; c->param = atoi(n + 21); }
			else continue;
			s_ncu++;
		}
}

static int vd_init(const rbx_game *g)
{
	s_m = -1;
	for (int i = 0; i < M_COUNT; i++)
		if (!strcmp(g->machine, s_mnames[i]))
			s_m = i;
	if (s_m < 0)
		return -1;
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom || s_rom_size < 0x8000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	{   // (ROM_LOAD_NIB_LOW / HIGH: Depthcharge's older sets, loaded apart by the core, put together)
		uint32_t ls = 0, hs = 0;
		const uint8_t *lo = rbx_region_opt("maincpu:nib_low", &ls), *hi = rbx_region_opt("maincpu:nib_high", &hs);
		for (uint32_t i = 0; lo && hi && i < s_rom_size && i < ls && i < hs; i++)
			s_rom[i] = (uint8_t)((hi[i] & 0x0f) << 4 | (lo[i] & 0x0f));
	}
	s_prom = rbx_region_opt("proms", &s_prom_size);
	if (s_prom && s_prom_size < 0x20) s_prom = NULL;
	if (s_prom) {   // (N-Sub's colour PROM region is ROMREGION_INVERT)
		const int inv = s_m == M_NSUB || s_m == M_NSUBC;
		for (int i = 0; i < 0x20; i++)
			s_promv[i] = inv ? (uint8_t)~s_prom[i] : s_prom[i];
		s_prom = s_promv;
		s_prom_size = 0x20;
	}
	uint32_t gs = 0;
	s_grad = (s_m == M_NSUB || s_m == M_NSUBC) ? rbx_region_opt("s97269pb", &gs) : NULL;
	if (s_grad && gs < 0x100) s_grad = NULL;
	s_headonsa = !strcmp(g->set, "headonsa") || !strcmp(g->set, "headon2s");
	s_is8080 = s_m == M_DEPTHCH;
	s_carnb = s_m == M_CARNIVALB;
	// memory map
	s_rom_mask = 0x3fff; s_rom_top = 0x8000; s_ram_base = 0x8000;
	switch (s_m) {
	case M_SAFARI: s_rom_top = 0x4000; s_ram_base = 0xc000; break;
	case M_HEADON: case M_HEADONS: case M_SSPACEAT: case M_HEADON2: case M_HEADON2BW: case M_DIGGER:
		s_rom_mask = 0x1fff; s_ram_base = 0xc000; break;
	case M_NSUB: case M_NSUBC: case M_INVINCO: s_ram_base = 0xc000; break;
	case M_CARHNTDS: s_rom_mask = 0x7fff; break;
	default: break;
	}
	// I/O
	s_ior = IOR_PORTS; s_iomask = 0x7f;
	switch (s_m) {
	case M_DEPTHCH: case M_SAFARI: case M_FROGS: case M_HEADON: case M_HEADONS: case M_NSUB: case M_CARNIVALH:
		s_ior = IOR_A; s_iomask = 0x0f; break;
	case M_SSPACEAT: case M_INVINCO: s_ior = IOR_B; s_iomask = 0x0f; break;
	case M_HEADON2: case M_HEADON2BW: case M_DIGGER: s_ior = IOR_B; s_iomask = 0x1f; break;
	case M_TRANQGUN: case M_BRDRLINET: case M_BRDRLINE: case M_HEIANKYO: case M_NSUBC: s_iomask = 0x0f; break;
	default: break;
	}
	// video
	switch (s_m) {
	case M_DEPTHCH: case M_SAFARI: case M_FROGS: case M_HEADONS: case M_HEADON2BW: s_vid = VID_BW; break;
	case M_HEADON: case M_SSPACEAT: s_vid = VID_BW_OR_COLOR; break;
	default: s_vid = VID_COLOR; break;
	}
	// sound
	const char *const *names = NULL;
	const char *sset = NULL;
	s_snd = SND_NONE; s_rules = NULL; s_nrules = 0;
#define RULES(t) s_rules = t; s_nrules = (int)(sizeof(t) / sizeof(t[0]))
	switch (s_m) {
	case M_DEPTHCH: s_snd = SND_DEPTHCH; names = s_depthch_names; sset = "depthch"; RULES(s_depthch_rules); break;
	case M_INVINCO: case M_INVHO2: case M_INVDS:
		s_snd = SND_INVINCO; names = s_invinco_names; sset = "invinco"; RULES(s_invinco_rules); break;
	case M_PULSAR: s_snd = SND_PULSAR; names = s_pulsar_names; sset = "pulsar"; RULES(s_pulsar_rules); break;
	case M_CARNIVAL: case M_CARNIVALB: case M_CARNIVALH:
		s_snd = SND_CARNIVAL; names = s_carnival_names; sset = "carnival"; RULES(s_carnival_rules); break;
	case M_NSUB: case M_NSUBC: s_snd = SND_NSUB; names = s_nsub_names; sset = "nsub"; RULES(s_nsub_rules); break;
	default: break;
	}
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_HZ, AY8910_LEGACY_OUTPUT, 64, 3, 0);   // (AY8912 at 0.25)
	s_rate = s_snd == SND_CARNIVAL ? (s_carnb ? AY_HZ / 24 : ay8910_rate(&s_ay)) : 48000;
	if (s_snd == SND_CARNIVAL) {
		s_mrom = rbx_region("audiocpu", &s_mrom_size);
		if (!s_mrom || s_mrom_size < 0x400) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
	}
	s_mix = calloc(MIX_CAP, sizeof(int32_t));
	s_fb = calloc(256, VBSTART);
	s_snapfb = calloc(256, VBSTART);
	if (!s_mix || !s_fb || !s_snapfb) {
		rbx_fail("%s: out of memory", g->set);
		vd_exit();
		return -1;
	}
	if (names) {
		rbx_zip *z = rbx_samples_open(sset);
		for (int i = 0; names[i] && i < NCH; i++)
			s_samp[i] = rbx_sample_load(z, names[i], s_rate, &s_samp_len[i]);
		if (z)
			rbx_zip_close(z);
	}
	for (int i = 0; i < 4; i++) {
		static const char *const t[4] = { "IN0", "IN1", "IN2", "IN3" };
		s_port_in[i] = rbx_port_find(t[i]);
	}
	s_port_coin = rbx_port_find("COIN");
	s_port_colorbw = rbx_port_find("COLOR_BW");
	s_port_fake[0] = rbx_port_find("FAKE_LIVES.0");
	s_port_fake[1] = rbx_port_find("FAKE_LIVES.1");
	s_port_coinage = rbx_port_find("COINAGE");
	if (s_vid == VID_BW_OR_COLOR && s_port_colorbw < 0)
		s_vid = VID_COLOR;
	find_customs(g);
	if (rbx_audio_setup(s_rate) || rbx_video_setup(256, VBSTART, 40)) {
		rbx_fail("%s: out of memory", g->set);
		vd_exit();
		return -1;
	}
	vd_reset();
	return 0;
}

static int vd_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "vd", &b, (uint32_t)offsetof(struct vd_state, state_end));
	if (s_is8080) {
		rc |= rbx_state_io(ctx, "cpu", &s_c80.s, sizeof(s_c80.s));
		if (load) s_run_end = b.run_end;
	} else {
		z80 z = s_z;
		rc |= rbx_state_io(ctx, "cpu", &z, sizeof(z));
		if (!rc && load) {
			z.read_byte = z_rd; z.write_byte = z_wr; z.port_in = z_in; z.port_out = z_out; z.userdata = NULL;
			z.read_map = NULL; z.op_rom = NULL;
			s_z = z;
		}
	}
	if (s_snd == SND_CARNIVAL) {
		rc |= rbx_state_io(ctx, "mcu", (uint8_t *)&s_mcu + MCS48_STATE_OFFSET, (uint32_t)MCS48_STATE_SIZE);
		rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	}
	if (load)
		memcpy(s_snapfb, s_fb, 256 * VBSTART);
	return rc ? -1 : 0;
}
static int vd_save(void *ctx) { return vd_state(ctx, 0); }
static int vd_load(void *ctx) { return vd_state(ctx, 1); }

const rbx_driver rbx_drv_vicdual = { "Sega VIC Dual", vd_init, vd_exit, vd_reset, vd_frame, vd_save, vd_load,
                                     vd_supported, vd_render, NULL };
