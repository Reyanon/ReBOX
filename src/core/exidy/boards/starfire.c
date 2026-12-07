/*  Exidy Star Fire / Fire One hardware, ported from MAME src/mame/exidy/starfire.cpp, starfire_v.cpp, starfire.h
    (license BSD-3-Clause, copyright-holders: Daniel Boris, Olivier Galibert, Aaron Giles).
    A Z80 at 2.5 MHz, an 8K x 8 bitmap (one bit a pixel, 32 columns of 256 bytes) written through a shifter / mirror /
    ALU, an 8K colour RAM (5 bits a byte, with the 64 pens' 9-bit colours set through its first rows when TRANS is on).
    MAME's scanline timer draws row y at hpos 0 of line y with the pens of that moment; this does the same.
    The sound in MAME 0.289 is a netlist (analog circuit simulation) and is not emulated: the games are silent and
    flagged imperfect sound. Star Fire's TIE ON / LASER ON inputs (fed back from the netlist) stay at their reset
    values; Fire One's 8253 music timer is not emulated (it only feeds the netlist).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"

#include <stdlib.h>
#include <string.h>

#define HTOTAL 0x13f
#define VTOTAL 0x106
#define VBEND 0x20
#define VBSTART 0x100
#define VIS_W 256
#define VIS_H (VBSTART - VBEND)

typedef struct {
	uint8_t videoram[0x2000];
	uint8_t colorram[0x2000];
	uint16_t colors[64];
	uint64_t lines, samples;
	uint8_t vidctrl, vidctrl1, color, player_select;
} sf_state;

static sf_state *S;
static z80 s_z80;
static uint8_t *s_rom;
static const uint8_t *s_map[256];
static int s_fireone;
static int s_port_dsw, s_port_system, s_port_stick[3], s_port_nmi, s_port_p[2];

static uint8_t portv(int p, uint8_t def) { return p >= 0 ? (uint8_t)rbx_port_read(p) : def; }

// ---- video RAM ----
static void colorram_w(uint16_t offset, uint8_t data)
{
	if ((offset & 0xe0) == 0) {   // the pseudo-colour RAM
		const int palette_index = (offset & 0x1f) | ((offset & 0x200) >> 4);
		const int cl = (S->vidctrl1 & 0x80) ? S->color : (data & 0x1f);
		int cr = (data >> 5) | ((offset & 0x100) >> 5);
		cr |= (S->vidctrl1 & 0x80) ? (S->color & 0x10) : (data & 0x10);
		S->colorram[offset & ~0x100] = (uint8_t)cl;
		S->colorram[offset | 0x100] = (uint8_t)cr;
		S->color = (uint8_t)cl;
		if (S->vidctrl1 & 0x40)   // TRANS
			S->colors[palette_index] = (uint16_t)(((cl & 0x3) << 7) | ((cr & 0xf) << 3) | ((cl & 0x1c) >> 2));
	} else {
		S->colorram[offset] = (S->vidctrl1 & 0x80) ? S->color : (data & 0x1f);
		S->color = (S->vidctrl1 & 0x80) ? S->color : (data & 0x1f);
	}
}

static uint8_t colorram_r(uint16_t offset)
{
	if ((offset & 0xe0) == 0) {   // (reads also write the palette)
		const int palette_index = (offset & 0x1f) | ((offset & 0x200) >> 4);
		const int cl = S->colorram[offset & ~0x100];
		const int cr = S->colorram[offset | 0x100];
		if (S->vidctrl1 & 0x40)
			S->colors[palette_index] = (uint16_t)(((cl & 0x3) << 7) | ((cr & 0xf) << 3) | ((cl & 0x1c) >> 2));
		return (uint8_t)(cl | ((cr & 0x7) << 5));
	}
	return S->colorram[offset];
}

static void videoram_w(uint16_t offset, uint8_t data)
{
	const int offset1 = offset & 0x1fff;
	const int offset2 = (offset + 0x100) & 0x1fff;
	if (!(offset & 0xe0) && !(S->vidctrl1 & 0x20))   // PROT
		return;
	int sh, lr;
	if (offset & 0x2000) {   // selector 6A
		sh = (S->vidctrl >> 1) & 0x07;
		lr = S->vidctrl & 0x01;
	} else {
		sh = (S->vidctrl >> 5) & 0x07;
		lr = (S->vidctrl >> 4) & 0x01;
	}
	int dm = data;
	if (lr)   // mirror 5B-5E
		dm = ((dm & 0x01) << 7) | ((dm & 0x02) << 5) | ((dm & 0x04) << 3) | ((dm & 0x08) << 1) | ((dm & 0x10) >> 1) |
		     ((dm & 0x20) >> 3) | ((dm & 0x40) >> 5) | ((dm & 0x80) >> 7);
	int ds = (dm << 8) >> sh;   // shifters 6D/6E
	int mask = 0xff00 >> sh;
	if ((offset & 0x1f00) == 0x1f00)   // ROLL
		mask &= (S->vidctrl1 & 0x10) ? 0x00ff : 0xff00;
	int d0 = (S->videoram[offset1] << 8) | S->videoram[offset2];   // ALU 8B/8D
	int dalu = d0 & ~mask;
	d0 &= mask;
	ds &= mask;
	switch (~S->vidctrl1 & 15) {
	case 0: dalu |= ds ^ mask; break;
	case 1: dalu |= (ds | d0) ^ mask; break;
	case 2: dalu |= (ds ^ mask) & d0; break;
	case 3: break;
	case 4: dalu |= (ds & d0) ^ mask; break;
	case 5: dalu |= d0 ^ mask; break;
	case 6: dalu |= ds ^ d0; break;
	case 7: dalu |= ds & (d0 ^ mask); break;
	case 8: dalu |= (ds ^ mask) | d0; break;
	case 9: dalu |= (ds ^ d0) ^ mask; break;
	case 10: dalu |= d0; break;
	case 11: dalu |= ds & d0; break;
	case 12: dalu |= mask; break;
	case 13: dalu |= ds | (d0 ^ mask); break;
	case 14: dalu |= ds | d0; break;
	case 15: dalu |= ds; break;
	}
	S->videoram[offset1] = (uint8_t)(dalu >> 8);
	S->videoram[offset2] = (uint8_t)dalu;
	if (!(offset & 0x2000) && !(S->vidctrl1 & 0x80)) {   // colour output
		if (mask & 0xff00)
			S->colorram[offset1] = S->color;
		if (mask & 0x00ff)
			S->colorram[offset2] = S->color;
	}
}

static uint8_t videoram_r(uint16_t offset)
{
	const int offset1 = offset & 0x1fff;
	const int offset2 = (offset + 0x100) & 0x1fff;
	const int sh = (offset & 0x2000) ? (S->vidctrl >> 1) & 0x07 : (S->vidctrl >> 5) & 0x07;
	int mask = 0xff00 >> sh;
	if ((offset & 0x1f00) == 0x1f00)
		mask &= (S->vidctrl1 & 0x10) ? 0x00ff : 0xff00;
	int d0 = (S->videoram[offset1] & (mask >> 8)) | (S->videoram[offset2] & mask);
	d0 = (d0 << sh) | (d0 >> (8 - sh));
	return (uint8_t)d0;
}

// ---- scratch / I/O ----
static uint8_t input_r(uint16_t offset)
{
	if (s_fireone) {
		switch (offset & 15) {
		case 0: return portv(s_port_dsw, 0);
		case 1: return portv(s_port_system, 0);
		case 2: {
			const uint8_t in = portv(s_port_p[S->player_select], 0);
			return (uint8_t)(in ^ ((in >> 1) & 0x1f));   // (the paddle is a 6-bit Gray code)
		}
		default: return 0xff;
		}
	}
	switch (offset & 15) {
	case 0: return portv(s_port_dsw, 0);
	case 1: return (uint8_t)((portv(s_port_system, 0) & 0xe7) | 0x08 | 0x10);   // (TIE ON / LASER ON: the netlist's, off)
	case 5: return portv(s_port_stick[2], 0x80);
	case 6: return portv(s_port_stick[0], 0x80);
	case 7: return portv(s_port_stick[1], 0x80);
	default: return 0xff;
	}
}

static void scratch_w(uint16_t offset, uint8_t data)
{
	if ((offset & 0x1008) == 0x1000) {   // A12 and A3: the video control registers
		switch (offset & 7) {
		case 0: S->vidctrl = data; break;
		case 1: S->vidctrl1 = data; break;
		case 2:
			if (s_fireone)
				S->player_select = (data >> 3) & 1;   // (the rest of the sound latch drives the netlist)
			break;
		default: break;   // (3: sound, 7: Fire One's 8253 music timer)
		}
	}
	S->videoram[(offset & 0x31f) | ((offset & 0xe0) << 5)] = data;
}

static uint8_t scratch_r(uint16_t offset)
{
	if (offset & 0x800)   // A11: the input ports
		return input_r(offset);
	return S->videoram[(offset & 0x31f) | ((offset & 0xe0) << 5)];
}

static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x8000)
		return s_rom[a];
	if (a < 0xa000)
		return scratch_r(a & 0x1fff);
	if (a < 0xc000)
		return colorram_r(a & 0x1fff);
	return videoram_r(a & 0x3fff);
}

static void mem_w(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	if (a < 0x8000)
		return;
	if (a < 0xa000)
		scratch_w(a & 0x1fff, d);
	else if (a < 0xc000)
		colorram_w(a & 0x1fff, d);
	else
		videoram_w(a & 0x3fff, d);
}

static uint8_t port_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void port_out(z80 *z, uint8_t p, uint8_t d) { (void)z; (void)p; (void)d; }

static void build_map(void)
{
	for (int p = 0; p < 256; p++)
		s_map[p] = p < 0x80 ? s_rom + (p << 8) : NULL;
	s_z80.read_map = s_map;
}

// ---- screen ----
static void draw_row(int y)   // (scanline_callback)
{
	uint16_t *d = rbx_video.bitmap + (size_t)(y - VBEND) * rbx_video.pitch;
	const uint8_t *pix = S->videoram + y;
	const uint8_t *col = S->colorram + y;
	for (int x = 0; x < VIS_W; x += 8, pix += 256, col += 256) {
		const int data = *pix;
		const int color = *col;
		for (int b = 0; b < 8; b++)
			d[x + b] = S->colors[color | (((data << b) >> 2) & 0x20)];
	}
}

static void sf_frame(void)
{
	int line_int = 0;
	for (int y = 0; y < VTOTAL; y++) {
		if (y >= VBEND && y < VBSTART) {
			if (y == VBEND)
				rbx_video_wait_idle();
			draw_row(y);
		} else if (y == VBSTART) {
			rbx_video_frame_done();
			if (s_fireone || (portv(s_port_nmi, 1) & 1))   // (Star Fire: jumper J6/4G enables the NMI)
				z80_gen_nmi(&s_z80);
		}
		S->lines++;
		z80_run(&s_z80, (unsigned long)(S->lines * HTOTAL / 2), &line_int, 0);   // (2.5 MHz CPU, 5 MHz pixels)
	}
	const uint64_t target = S->lines * HTOTAL * 48000 / 5000000;   // (silent)
	for (; S->samples < target; S->samples++)
		rbx_audio_put(0);
}

// ---- machine ----
static void sf_exit(void)
{
	free(S);
	S = NULL;
}

static void sf_reset(void)
{
	rbx_video_wait_idle();
	memset(S, 0, sizeof(*S));
	z80_init(&s_z80);
	s_z80.read_byte = mem_r;
	s_z80.write_byte = mem_w;
	s_z80.port_in = port_in;
	s_z80.port_out = port_out;
	build_map();
}

static int sf_init(const rbx_game *g)
{
	uint32_t rs;
	s_fireone = !strcmp(g->machine, "fireone");
	s_rom = rbx_region("maincpu", &rs);
	if (!s_rom || rs < 0x8000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	S = (sf_state *)calloc(1, sizeof(sf_state));
	if (!S) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_port_dsw = rbx_port_find("DSW");
	s_port_system = rbx_port_find("SYSTEM");
	s_port_stick[0] = rbx_port_find("STICKX");
	s_port_stick[1] = rbx_port_find("STICKY");
	s_port_stick[2] = rbx_port_find("STICKZ");
	s_port_nmi = rbx_port_find("NMI");
	s_port_p[0] = rbx_port_find("P1");
	s_port_p[1] = rbx_port_find("P2");
	if (rbx_audio_setup(48000) || rbx_video_setup(VIS_W, VIS_H, 512)) {
		sf_exit();
		return -1;
	}
	rbx_audio.frame_mhz = (uint32_t)(5000000ull * 1000u / (HTOTAL * VTOTAL));
	for (int i = 0; i < 512; i++) {   // (pal3bit of the 9-bit colours)
		const int r = (i >> 6) & 7, gg = (i >> 3) & 7, b = i & 7;
		rbx_video.palette[i] = (uint32_t)((((r << 5) | (r << 2) | (r >> 1)) << 16) | (((gg << 5) | (gg << 2) | (gg >> 1)) << 8) |
		                                  ((b << 5) | (b << 2) | (b >> 1)));
	}
	memset(&s_z80, 0, sizeof(s_z80));
	sf_reset();
	return 0;
}

static int sf_state_io(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	z80 z = s_z80;
	if (rbx_state_io(ctx, "sfS", S, sizeof(*S)) || rbx_state_io(ctx, "sfz80", &z, sizeof(z)))
		return -1;
	if (load) {   // (the callbacks and the read map stay this run's)
		const z80 keep = s_z80;
		z.read_byte = keep.read_byte; z.write_byte = keep.write_byte; z.port_in = keep.port_in;
		z.port_out = keep.port_out; z.userdata = NULL; z.read_map = NULL; z.op_rom = NULL;
		s_z80 = z;
		build_map();
	}
	return 0;
}
static int sf_save(void *ctx) { return sf_state_io(ctx, 0); }
static int sf_load(void *ctx) { return sf_state_io(ctx, 1); }
static int sf_supported(const char *machine) { return !strcmp(machine, "starfire") || !strcmp(machine, "fireone"); }

const rbx_driver rbx_drv_starfire = { "Exidy Star Fire", sf_init, sf_exit, sf_reset, sf_frame, sf_save, sf_load,
                                      sf_supported, NULL, NULL };
