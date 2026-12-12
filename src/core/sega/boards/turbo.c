/*  Sega Z80-3D hardware: Turbo, Subroc-3D, Buck Rogers: Planet of Zoom (Zoom 909). Ported from MAME 0.289
    src/mame/sega/turbo.cpp, turbo_v.cpp, turbo_a.cpp, turbo.h (BSD-3-Clause, copyright-holders: Alex Pasadyn,
    Howie Cohen, Frank Palazzolo, Ernesto Corvi, Aaron Giles); the score panels after MAME src/mame/layout/turbo.lay,
    subroc3d.lay, buckrog.lay (CC0-1.0, authors: hap and others).
    A Z80 at 4.992 MHz (Buck Rogers: 315-5014 encrypted, and a second Z80 drawing the star bitmap, run in MAME's
    1/600 s timeslices), its IRQ at vblank held until taken; i8255 PPIs; an i8279 for the DIP switches and the LED
    score digits. 512 x 224 (each 5 MHz pixel twice, for the analog sprite scaling), 264 lines of 320 CPU cycles.
    The screen is drawn line by line when MAME's partial updates draw it (video RAM writes, collision reads); the
    sprite logic writes back into sprite RAM while drawing, so drawing is part of the emulation.
    The LED digits (outside the monitor on the cabinet) are drawn on a panel beside the picture: Turbo's on its
    left once rotated (best 5, score, RPM, speed, gear), Subroc-3D's and Buck Rogers' below it.
    Sound: MAME's sample sets (samples/turbo.zip, subroc3d.zip, buckrog.zip; silent without them).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cheat_cpu.h"
#include "../../cpu/z80/z80.h"
#include "../../machine/i8255.h"
#include "../../machine/i8279.h"
#include "../../machine/segacrpt.h"
#include "../../sound/samples.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CPU_HZ 4992000          // 19.968 MHz / 4
#define KBD_HZ 1248000          // 19.968 MHz / 16
#define LINE_CYC 320            // 640 pixels at 9.984 MHz
#define VTOTAL 264
#define VBSTART 224
#define FRAME_CYC (VTOTAL * LINE_CYC)
#define FRAME_MHZ 59091         // 4.992 MHz / 84480
#define SCR_W 512
#define SCR_H VBSTART
#define QUANTUM 8320            // Buck Rogers: 1/600 s
#define SND_TICK 99840          // MAME's sound update timer: 1/50 s from power on
#define SAMP_RATE 48000
#define NCH 12
#define NSAMP 11

enum { M_TURBO, M_SUBROC, M_BUCKROG };
enum { TB_PA_MAIN = RBX_PA_DRV, TB_PA_SUB, TB_PA_LINES, TB_PA_SPR, TB_PA_FG, TB_PA_SOUND, TB_PA_COPY, TB_PA_KBD, TB_PA_END };
static const char *const s_tb_pa_names[] = { "main z80", "sub z80", "lines", "sprites", "fg tiles", "sound",
                                             "frame copy", "i8279" };
enum { P_IN0, P_IN1, P_DSW1, P_DSW2, P_DSW3, P_DIAL, P_PEDAL, P_NPORTS };

// ---- configuration ----
static int s_m, s_enc;
static uint8_t *s_rom, *s_srom, *s_op;
static uint32_t s_rom_size, s_srom_size;
static const uint8_t *s_spr, *s_road, *s_prom, *s_bgcol;
static uint32_t s_spr_size, s_prom_size;
static uint8_t *s_fg;                   // the characters, a byte a pixel (256 x 64)
static uint32_t s_xstep[256];           // sprite X steps by the scale value
static const uint8_t *s_map[256], *s_smap[256];
static int s_port[P_NPORTS];
static z80 s_z, s_sz;
static i8255_t s_ppi[4];
static i8279_t s_kbd;
static int s_nppi;
static uint32_t s_pal[1024 + 8];
static int s_npal;
static int s_pan_w, s_pan_h;            // the panel (native pixels: columns / rows added)
static uint16_t *s_bm, *s_snap;         // the game screen (drawn as the emulation goes) and the frame shown
static uint8_t *s_bitmap_ram;           // Buck Rogers' star bitmap (0xe000)
static int16_t *s_samp[NSAMP];
static uint32_t s_samp_len[NSAMP];

static const uint8_t ls48_map[16] = { 0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7c, 0x07, 0x7f, 0x67, 0x58, 0x4c, 0x62,
                                      0x69, 0x78, 0x00 };
static const uint32_t sprite_expand[16] = {
	0x00000000, 0x00000001, 0x00000100, 0x00000101, 0x00010000, 0x00010001, 0x00010100, 0x00010101,
	0x01000000, 0x01000001, 0x01000100, 0x01000101, 0x01010000, 0x01010001, 0x01010100, 0x01010101
};

// ---- state ----
typedef struct {
	int8_t idx;
	uint8_t loop;
	uint32_t pos, frac, step;
	float vol;
} chan_t;

static struct tb_state {
	uint8_t ram[0x800], sram[0x800];
	uint8_t videoram[0x800], spritepos[0x400], spriteram[0x400];
	uint8_t fgc[0x400], fgd[0x400];      // the character layer as last drawn (MAME's tilemap cache) and its dirty tiles
	uint16_t fgd_list[0x400], nfgd;
	// turbo
	uint8_t osel, bsel, opa, opb, opc, ipa, ipb, ipc, fbpla, fbcol, collision, last_analog, accel, speed, lamp;
	// subroc3d
	uint8_t col, ply, flip, mdis, mdir, tdis, tdir, fdis, fdir, hdis, hdir;
	// buckrog
	uint8_t fchg, mov, obch, command, myship;
	uint8_t sound_state[3];
	uint8_t i8279_scanlines, gear, gear_last, mute;
	uint8_t digits[32];
	// the sprite logic
	uint16_t ve;
	uint8_t lst;
	uint32_t latched[8], plb[8], offset[8], frac[8], step[8];
	int irq, sub_irq;
	int last_scan;                       // MAME's last partial scan: lines below it are drawn this frame
	unsigned long frame_base;            // the main CPU's cycle at this frame's start (the vblank)
	unsigned long base;                  // (Buck Rogers: the scheduler's time)
	unsigned long snd_next;              // (Buck Rogers: the sound update timer's next tick)
	unsigned long target;                // (Buck Rogers: this slice's end)
	unsigned long sub_end;               // (Buck Rogers: the sub CPU's run end)
	int ack_pending;                     // (Buck Rogers: the sub CPU's port read past its run end, its ACK not yet seen)
	unsigned long ack_time;              // (its time)
	chan_t ch[NCH];
	uint64_t frac_samp;
	uint8_t state_end;
} *t;

static struct {
	uint8_t digits[32];
	uint8_t accel, speed, gear, lamp;
} s_pan;

static uint8_t port8(int i) { return s_port[i] >= 0 ? (uint8_t)rbx_port_read(s_port[i]) : 0; }

// ---- samples (turbo_a.cpp) ----
static void samp_start(int ch, int idx, int loop)
{
	if (idx >= NSAMP || !s_samp[idx]) return;
	chan_t *c = &t->ch[ch];
	c->idx = (int8_t)idx;
	c->pos = 0;
	c->frac = 0;
	c->step = 0x10000;
	c->loop = (uint8_t)loop;
}
static void samp_stop(int ch) { t->ch[ch].idx = -1; }
static int samp_playing(int ch) { return t->ch[ch].idx >= 0; }
static void samp_freq(int ch, double ratio) { t->ch[ch].step = (uint32_t)(ratio * 65536.0); }

static int32_t samp_mix(void)
{
	float s = 0;
	for (int i = 0; i < NCH; i++) {
		chan_t *c = &t->ch[i];
		if (c->idx < 0) continue;
		const uint32_t len = s_samp_len[c->idx];
		s += (float)s_samp[c->idx][c->pos] * c->vol;
		c->frac += c->step;
		c->pos += c->frac >> 16;
		c->frac &= 0xffff;
		if (c->pos >= len) {
			if (c->loop) c->pos %= len;
			else c->idx = -1;
		}
	}
	return t->mute ? 0 : (int32_t)(s * 0.25f);
}

static void turbo_update_samples(void)
{
	if (t->bsel == 3 && samp_playing(5))
		samp_stop(5);
	else if (t->bsel != 3 && !samp_playing(5))
		samp_start(5, 7, 1);
	if (samp_playing(5))
		samp_freq(5, (t->accel & 0x3f) / 5.25 + 1);
}
static void turbo_sound_a_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[0];
	t->sound_state[0] = data;
	if ((diff & 0x01) && !(data & 0x01)) samp_start(0, 5, 0);
	if ((diff & 0x02) && !(data & 0x02)) samp_start(1, 0, 0);
	if ((diff & 0x04) && !(data & 0x04)) samp_start(1, 1, 0);
	if ((diff & 0x08) && !(data & 0x08)) samp_start(1, 2, 0);
	if ((diff & 0x10) && !(data & 0x10)) samp_start(1, 3, 0);
	t->osel = (uint8_t)((t->osel & 6) | ((data >> 5) & 1));
	if ((diff & 0x40) && !(data & 0x40)) samp_start(2, 4, 0);
	if ((diff & 0x80) && !(data & 0x80)) samp_start(3, 5, 0);
	turbo_update_samples();
}
static void turbo_sound_b_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[1];
	t->sound_state[1] = data;
	t->accel = data & 0x3f;
	if ((diff & 0x40) && !(data & 0x40) && !samp_playing(4)) samp_start(4, 8, 1);
	if ((diff & 0x40) && (data & 0x40)) samp_stop(4);
	if ((diff & 0x80) && !(data & 0x80)) samp_start(2, 6, 0);
	turbo_update_samples();
}
static void turbo_sound_c_w(void *u, uint8_t data)
{
	(void)u;
	t->osel = (uint8_t)((t->osel & 1) | ((data & 3) << 1));
	t->bsel = (data >> 2) & 3;
	t->speed = (data >> 4) & 0x0f;
	turbo_update_samples();
}

static void subroc_sound_a_w(void *u, uint8_t data) { (void)u; t->sound_state[0] = data; }
static void subroc_volume(int leftchan, uint8_t dis, uint8_t dir)
{
	const float volume = (float)(15 - dis) / 16.0f;
	float lvol = 0, rvol = 0;
	if (dir != 7) {
		lvol = volume * (float)(6 - dir) / 6.0f;
		rvol = volume * (float)dir / 6.0f;
	}
	t->ch[leftchan].vol = lvol;
	t->ch[leftchan + 1].vol = rvol;
}
static void subroc_sound_b_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[1];
	t->sound_state[1] = data;
	const uint8_t s0 = t->sound_state[0];
	if ((diff & 0x01) && (data & 0x01)) {
		t->mdis = s0 & 0x0f;
		t->mdir = (s0 >> 4) & 0x07;
		if (!samp_playing(0)) { samp_start(0, 0, 1); samp_start(1, 0, 1); }
		subroc_volume(0, t->mdis, t->mdir);
	}
	if ((diff & 0x02) && (data & 0x02)) {
		t->tdis = s0 & 0x0f;
		t->tdir = (s0 >> 4) & 0x07;
		if (!samp_playing(2)) { samp_start(2, 1, 1); samp_start(3, 1, 1); }
		subroc_volume(2, t->tdis, t->tdir);
	}
	if ((diff & 0x04) && (data & 0x04)) {
		t->fdis = s0 & 0x0f;
		t->fdir = (s0 >> 4) & 0x07;
		if (!samp_playing(4)) { samp_start(4, 2, 1); samp_start(5, 2, 1); }
		subroc_volume(4, t->fdis, t->fdir);
	}
	if ((diff & 0x08) && (data & 0x08)) {
		t->hdis = s0 & 0x0f;
		t->hdir = (s0 >> 4) & 0x07;
		subroc_volume(6, t->hdis, t->hdir);
	}
}
static void subroc_sound_c_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[2];
	t->sound_state[2] = data;
	if ((diff & 0x01) && (data & 0x01)) samp_start(8, (data & 0x02) ? 6 : 5, 0);
	if ((diff & 0x04) && (data & 0x04)) samp_start(9, 7, 0);
	if ((diff & 0x08) && (data & 0x08)) {
		samp_start(6, (t->sound_state[0] & 0x80) ? 4 : 3, 0);
		samp_start(7, (t->sound_state[0] & 0x80) ? 4 : 3, 0);
	}
	if ((diff & 0x10) && (data & 0x10)) samp_start(10, (data & 0x20) ? 10 : 9, 0);
	if (!samp_playing(11)) samp_start(11, 8, 1);
	t->ch[11].vol = (data & 0x40) ? 0.0f : 1.0f;
	t->mute = (data & 0x80) ? 1 : 0;
}

static void buckrog_update_samples(void)
{
	if (samp_playing(5))
		samp_freq(5, t->myship / 100.25 + 1);
}
static void buckrog_sound_a_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[0];
	t->sound_state[0] = data;
	if ((diff & 0x10) && (data & 0x10)) t->ch[3].vol = (float)(data & 7) / 7.0f;
	if ((diff & 0x20) && (data & 0x20)) { t->myship = data & 0x0f; buckrog_update_samples(); }
	if ((diff & 0x40) && !(data & 0x40)) samp_start(0, 0, 0);
	if ((diff & 0x80) && !(data & 0x80)) samp_start(0, 1, 0);
}
static void buckrog_sound_b_w(void *u, uint8_t data)
{
	(void)u;
	const uint8_t diff = data ^ t->sound_state[1];
	t->sound_state[1] = data;
	if ((diff & 0x01) && !(data & 0x01)) samp_start(0, 2, 0);
	if ((diff & 0x02) && !(data & 0x02)) samp_start(0, 3, 0);
	if ((diff & 0x04) && !(data & 0x04)) samp_start(1, 5, 0);
	if ((diff & 0x08) && !(data & 0x08)) samp_start(2, 4, 0);
	if ((diff & 0x10) && !(data & 0x10)) { samp_start(3, 7, 0); buckrog_update_samples(); }
	if ((diff & 0x20) && !(data & 0x20)) samp_start(4, 6, 0);
	if ((diff & 0x40) && (data & 0x40) && !samp_playing(5)) { samp_start(5, 8, 1); buckrog_update_samples(); }
	if ((diff & 0x40) && !(data & 0x40) && samp_playing(5)) samp_stop(5);
	t->mute = (data & 0x80) ? 0 : 1;
}

// ---- the PPIs ----
static void tb_ppi0a_w(void *u, uint8_t v) { (void)u; t->opa = v; }
static void tb_ppi0b_w(void *u, uint8_t v) { (void)u; t->opb = v; }
static void tb_ppi0c_w(void *u, uint8_t v) { (void)u; t->opc = v; }
static void tb_ppi1a_w(void *u, uint8_t v) { (void)u; t->ipa = v; }
static void tb_ppi1b_w(void *u, uint8_t v) { (void)u; t->ipb = v; }
static void tb_ppi1c_w(void *u, uint8_t v) { (void)u; t->ipc = v; }
static void tb_ppi3c_w(void *u, uint8_t v) { (void)u; t->fbpla = v & 0x0f; t->fbcol = (v >> 4) & 0x07; }
static uint8_t tb_analog_r(void *u) { (void)u; return (uint8_t)(port8(P_DIAL) - t->last_analog); }
static uint8_t tb_dsw2_r(void *u) { (void)u; return port8(P_DSW2); }

static void sr_ppi0a_w(void *u, uint8_t v) { (void)u; t->ply = v & 0x0f; }
static void sr_ppi0b_w(void *u, uint8_t v) { (void)u; t->lamp = (v >> 2) & 1; t->flip = (v >> 4) & 1; }
static void sr_ppi0c_w(void *u, uint8_t v) { (void)u; t->col = v & 0x0f; }

static void br_ppi0a_w(void *u, uint8_t v) { (void)u; t->command = v; }
static void br_ppi0b_w(void *u, uint8_t v) { (void)u; t->mov = v & 0x3f; }
static void br_ppi0c_w(void *u, uint8_t v) { (void)u; t->fchg = v & 0x07; t->sub_irq = (v & 0x80) ? 0 : 1; }
static void br_ppi1c_w(void *u, uint8_t v) { (void)u; t->obch = v & 0x07; t->lamp = (v >> 6) & 1; }

// ---- the i8279 ----
static uint8_t kbd_rl(void *u) { (void)u; return port8(P_DSW1); }
static void kbd_sl(void *u, uint8_t v) { (void)u; t->i8279_scanlines = v; }
static void kbd_disp(void *u, uint8_t v)
{
	(void)u;
	const int i = (t->i8279_scanlines * 2) & 31;
	t->digits[i] = ls48_map[v & 0x0f];
	t->digits[i + 1] = ls48_map[v >> 4];
}

// ---- video ----
static inline uint32_t sprite_xscale(uint8_t dacinput, double vr1, double vr2, double cext)
{
	const double iref = 5.0 / (1.5e3 + vr2);
	const double iout = iref * ((double)dacinput / 256.0);
	const double vref = 5.0 * 1e3 / (3.8e3 + 1e3 + vr1);
	double vco_cv = (2.2e3 * iout) + vref;
	double vco_freq;
	if (vco_cv > 5.0)
		vco_cv = 5.0;
	if (vco_cv < 0.0)
		vco_cv = 0.0;
	if (cext < 1e-11) {
		if (vco_cv < 1.33)
			vco_freq = (0.68129 + pow(vco_cv + 0.6, 1.285)) * 1e6;
		else if (vco_cv < 4.3)
			vco_freq = (3 + (8 - 3) * ((vco_cv - 1.33) / (4.3 - 1.33))) * 1e6;
		else
			vco_freq = (-1.560279 + pow(vco_cv - 4.3 + 6, 1.26)) * 1e6;
		vco_freq *= 50e-12 / cext;
	} else {
		vco_freq = -0.9892942 * log10(cext) - 0.0309697 * vco_cv * vco_cv + 0.344079975 * vco_cv - 4.086395841;
		vco_freq = pow(10.0, vco_freq);
	}
	return (uint32_t)((vco_freq / (5e6 * 2)) * 16777216.0);
}

// the character layer's line y: raw pens (color * 4 + pixel)
static void fg_line(int y, uint8_t *out)
{
	rbx_prof_set(TB_PA_FG);
	const uint8_t *vr = t->fgc + (y >> 3) * 32;
	const int yo = (y & 7) * 8;
	for (int c = 0; c < 32; c++) {
		const uint8_t code = vr[c];
		const uint8_t *g = s_fg + code * 64 + yo;
		uint8_t *o = out + c * 8;
		const uint32_t hi = (code & 0xfcu) * 0x01010101u;   // (8 pixels as two words)
		uint32_t w0, w1;
		memcpy(&w0, g, 4);
		memcpy(&w1, g + 4, 4);
		w0 |= hi;
		w1 |= hi;
		memcpy(o, &w0, 4);
		memcpy(o + 4, &w1, 4);
	}
	rbx_prof_set(TB_PA_LINES);
}

static void prepare_sprites(int y, const uint8_t *yprom, int turbo)
{
	rbx_prof_set(TB_PA_SPR);
	t->ve = 0;
	t->lst = 0;
	for (int sprnum = 0; sprnum < 16; sprnum++) {
		uint8_t *rambase = t->spriteram + sprnum * 8;
		const int level = sprnum & 7;
		uint32_t sum = (uint32_t)(y + (turbo ? (rambase[0] ^ 0xff) : rambase[0]));
		const uint8_t clo = (sum >> 8) & 1;
		sum += (uint32_t)((y << 8) + ((turbo ? (rambase[1] ^ 0xff) : rambase[1]) << 8));
		const uint8_t chi = (sum >> 16) & 1;
		if (clo & (chi ^ 1)) {
			const int xscale = rambase[2] ^ 0xff;
			const int yscale = rambase[3];
			uint16_t offset = (uint16_t)(rambase[6] + (rambase[7] << 8));
			t->ve |= (uint16_t)(1 << sprnum);
			const int offs = (int)(sum & 0xff) | ((yscale & 0x08) << 5);
			if (!((yprom[offs] >> (yscale & 0x07)) & 1)) {
				offset = (uint16_t)(offset + rambase[4] + (rambase[5] << 8));
				rambase[6] = (uint8_t)offset;
				rambase[7] = (uint8_t)(offset >> 8);
			}
			t->latched[level] = 0;
			t->plb[level] = 0;
			t->offset[level] = turbo ? offset : (uint32_t)offset << 1;
			t->frac[level] = 0;
			t->step[level] = s_xstep[xscale];
		}
	}
	rbx_prof_set(TB_PA_LINES);
}

// The sprite logic of a line, one level at a time: a level's pixels depend only on its own state, so each level runs
// over the whole line in a tight loop and ORs its bits into the half pixels (the colour logic then reads them)
static uint32_t s_lsb[SCR_W];            // a line's sprite bits by half pixel
static uint8_t s_lplb[SCR_W];            // (Subroc-3D, Buck Rogers: its PLB bits)

// the levels' start bits by pixel (the sprite position RAM masked by the sprites on this line), act[256] a stop for
// the searches; returns their OR
static unsigned spr_starts(uint8_t *act, const uint8_t *lo, const uint8_t *hi, int stride)
{
	const unsigned ve = t->ve;
	unsigned any = 0;
	act[256] = 0xff;
	if (!ve) {
		memset(act, 0, 256);
		return 0;
	}
	for (int xx = 0; xx < 256; xx++) {
		const unsigned he = (lo[xx * stride] | (hi[xx * stride] << 8)) & ve;
		act[xx] = (uint8_t)(he | (he >> 8));
		any |= act[xx];
	}
	return any;
}

// Turbo: levels 3-7 advance only from the first road pixel (road_x) on. A live level runs half pixel by half pixel
// to its end; a dead one waits for its next start bit
static void turbo_sprites(const uint8_t *act, unsigned any, int road_x)
{
	unsigned lst = 0;
	for (int level = 0; level < 8; level++) {
		if (!(any >> level & 1))
			continue;
		const uint8_t *spr = s_spr + (level << 14);
		const unsigned m = 1u << level;
		uint32_t lat = t->latched[level], frac = t->frac[level], offs = t->offset[level];
		const uint32_t step = t->step[level];
		const int x0 = level < 3 ? 0 : road_x;
		int live = 0, xx = 0;
		for (;;) {
			while (!(act[xx] & m))   // (act[256] stops it)
				xx++;
			if (xx >= 256)
				break;
			live = 1;
			if (xx < x0) {   // (live but held until the road: later start bits change nothing)
				xx = x0;
				if (xx >= 256)
					break;
			}
			uint32_t *o = s_lsb + xx * 2, *const oend = s_lsb + SCR_W;
			while (o < oend) {
				// the half pixels up to the next fetch: a run of one latched value (none: only the steps)
				if (lat) {
					do {
						*o++ |= lat;
						frac += step;
					} while (frac < 0x1000000 && o < oend);
				} else {
					do {
						o++;
						frac += step;
					} while (frac < 0x1000000 && o < oend);
				}
				if (frac < 0x1000000)
					break;   // (the line's end)
				do {
					const uint8_t pixdata = (uint8_t)(spr[(offs >> 1) & 0x3fff] >> ((~offs & 1) * 4));
					lat = sprite_expand[pixdata & 0x0f] << level;
					if ((pixdata & 0x0c) == 0x04)
						live = 0;
					offs = (uint16_t)(offs + ((offs & 0x8000) ? -1 : 1));
					frac -= 0x1000000;
				} while (frac >= 0x1000000);
				if (!live)
					break;
			}
			if (live)
				break;   // (to the line's end)
			xx = (int)(o - 1 - s_lsb) / 2 + 1;   // (dead in this pixel: the next start from the next one)
		}
		t->latched[level] = lat;
		t->frac[level] = frac;
		t->offset[level] = offs;
		lst |= (unsigned)live << level;
	}
	t->lst = (uint8_t)lst;
}

// Subroc-3D, Buck Rogers: plb_end[pixel] bit 0 the PLB bit, bit 1 the end
static void subroc_sprites(const uint8_t *act, unsigned any, const uint8_t *plb_end)
{
	unsigned lst = 0;
	for (int level = 0; level < 8; level++) {
		if (!(any >> level & 1))
			continue;
		const uint8_t *spr = s_spr + (level << 15);
		const unsigned m = 1u << level;
		uint32_t lat = t->latched[level], plb = t->plb[level], frac = t->frac[level], offs = t->offset[level];
		const uint32_t step = t->step[level];
		int live = 0, xx = 0;
		for (;;) {
			while (!(act[xx] & m))
				xx++;
			if (xx >= 256)
				break;
			live = 1;
			int h = xx * 2;
			for (; h < SCR_W; h++) {
				if (lat | plb) {
					s_lsb[h] |= lat;
					s_lplb[h] |= (uint8_t)plb;
				}
				frac += step;
				if (frac >= 0x800000) {
					do {
						const uint8_t pixdata = (uint8_t)(spr[(offs >> 1) & 0x7fff] >> ((~offs & 1) * 4));
						const uint8_t e = plb_end[pixdata & 0x0f];
						lat = sprite_expand[pixdata & 0x0f] << level;
						plb = (uint32_t)(e & 1) << level;
						if (e & 2)
							live = 0;
						offs = offs + ((offs & 0x10000) ? (uint32_t)-1 : 1);
						frac -= 0x800000;
					} while (frac >= 0x800000);
					if (!live)
						break;
				}
			}
			if (live)
				break;
			xx = h / 2 + 1;
		}
		t->latched[level] = lat;
		t->plb[level] = plb;
		t->frac[level] = frac;
		t->offset[level] = offs;
		lst |= (unsigned)live << level;
	}
	t->lst = (uint8_t)lst;
}

// Turbo's colour for a half pixel without a sprite bit, by the line's background colour, FBCOL and FBPLA: a table by
// the character pixel's code (its bit 7 and PR1118 bits 0-3: s_fcode) and the road bits 0-2, kept for the last few
// keys (the background colour changes along the road)
#define TB_LUTS 16
typedef uint32_t u32_alias __attribute__((may_alias));
static uint8_t s_fcode[256];
static uint16_t s_lut[TB_LUTS][256];
static uint32_t s_lut_key[TB_LUTS];      // (key + 1: 0 is empty)

// (two ways a key: keep, the table the line already uses, is not replaced)
static const uint16_t *turbo_lut(int bacol, const uint16_t *keep)
{
	const uint32_t key = (uint32_t)bacol | (uint32_t)(t->fbcol & 7) << 16 | (uint32_t)(t->fbpla & 0x0f) << 19;
	unsigned h = (key ^ (key >> 4) ^ (key >> 9) ^ (key >> 14) ^ (key >> 19)) & (TB_LUTS - 2);
	if (s_lut_key[h] == key + 1)
		return s_lut[h];
	if (s_lut_key[h + 1] == key + 1)
		return s_lut[h + 1];
	if (s_lut[h] == keep || (s_lut_key[h] && !s_lut_key[h + 1] && s_lut[h + 1] != keep))
		h++;
	uint16_t *lut = s_lut[h];
	s_lut_key[h] = key + 1;
	const uint8_t *pr1121 = s_prom + 0x600, *pr1123 = s_prom + 0xc00;
	const int p0 = s_prom[0x800 + ((t->fbpla & 0x07) << 7)] & 7;
	const int mxconst = (t->fbpla & 0x08) << 6, fbcol6 = (t->fbcol & 6) << 6;
	for (int i = 0; i < 256; i++) {
		const int forebits = i & 0x0f, babit = i >> 5;
		const int mx = pr1123[p0 | (i & 0x10) | ((forebits & 0x08) << 2) | (babit << 6) | mxconst];
		const int red0 = ((forebits & 0x01) << 8) | ((bacol & 0x001f) << 9) | (1 << 14);
		const int grn0 = ((forebits & 0x02) << 7) | ((bacol & 0x03e0) << 4) | (1 << 14);
		const int blu0 = ((forebits & 0x04) << 6) | ((bacol & 0x7c00) >> 1) | (1 << 14);
		lut[i] = pr1121[mx | (((~red0 >> mx) & 1) << 4) | (((~grn0 >> mx) & 1) << 5) | (((~blu0 >> mx) & 1) << 6) |
		                fbcol6];
	}
	return lut;
}

static void turbo_line(int y)
{
	uint16_t *dest = s_bm + y * SCR_W;
	const uint8_t *pr1114 = s_prom, *pr1115 = s_prom + 0x20, *pr1116 = s_prom + 0x40, *pr1117 = s_prom + 0x60;
	const uint8_t *pr1121 = s_prom + 0x600;   // (PR1118 is folded into s_fcode)
	const uint8_t *pr1122 = s_prom + 0x800 + ((t->fbpla & 0x07) << 7);
	const uint8_t *pr1123 = s_prom + 0xc00;
	uint8_t fore[8 + 256], act[257];
	uint8_t area[256] __attribute__((aligned(8)));
	memset(fore, 0, 8);
	fg_line(y, fore + 8);   // (the characters start 8 pixels in)
	int va = (y + t->opa) & 0xff;
	if (!(t->opc & 0x80))
		va ^= 0xff;
	prepare_sprites(y, s_prom + 0x200, 1);
	// the road area bits: bit 4 from the road ROM's bit map, bits 0-3 set from the pixel where (byte + xx) carries,
	// with the bytes of each side of the carry (xx + opb > 255)
	const uint8_t *road4 = s_road + 0x4000 + ((t->opc & 0x3f) << 5);
	for (int i = 0; i < 32; i++) {
		const unsigned b = road4[i];
		uint8_t *a = area + i * 8;
		for (int k = 0; k < 8; k++)
			a[k] = (uint8_t)(((b << k) & 0x80) >> 3);
	}
	const int xsplit = 256 - t->opb;
	int bac[2];
	for (int c = 0; c < 2; c++) {
		const int sel = c ? t->ipb : t->ipa;
		const int coch = c ? t->ipc >> 4 : t->ipc & 15;
		const int offs0 = va | ((sel & 0x0f) << 8), offs1 = va | ((sel & 0xf0) << 4);
		const int r[4] = { s_road[0x0000 | offs0], s_road[0x1000 | offs0], s_road[0x2000 | offs1], s_road[0x3000 | offs1] };
		const int x0 = c ? xsplit : 0, x1 = c ? 256 : xsplit;
		for (int k = 0; k < 4; k++)
			for (int xx = (256 - r[k] > x0 ? 256 - r[k] : x0); xx < x1; xx++)
				area[xx] |= (uint8_t)(1 << k);
		const int offs = (coch & 0x0f) | ((t->fbcol & 0x01) << 4);
		bac[c] = pr1114[offs] | (pr1117[offs] << 8);
	}
	// the road bits by pixel and the first road pixel (the sprite levels 3-7 run from there)
	uint8_t babits[256];
	int road_x = 256;
	for (int xx = 0; xx < 256; xx++)
		babits[xx] = pr1115[area[xx]];
	for (int xx = 0; xx < 256; xx++)
		if (babits[xx] & 0x20) {
			road_x = xx;
			break;
		}
	const unsigned any = spr_starts(act, t->spritepos, t->spritepos + 0x100, 1);
	if (any) {
		rbx_prof_set(TB_PA_SPR);
		memset(s_lsb, 0, sizeof(s_lsb));
		turbo_sprites(act, any, road_x);
		rbx_prof_set(TB_PA_LINES);
	} else
		t->lst = 0;
	const uint16_t *lut0 = turbo_lut(bac[0], NULL);
	const uint16_t *lut[2] = { lut0, xsplit < 256 ? turbo_lut(bac[1], lut0) : NULL };
	// the colour table index by pixel: the character pixel's code and the road bits 0-2
	uint8_t idx[256];
	for (int xx = 0; xx < 256; xx++)
		idx[xx] = (uint8_t)(s_fcode[fore[xx]] | (babits[xx] & 7) << 5);
	unsigned seen = 0;   // (the road's SLIPAR / ACCIAR values under pixels without a sprite bit)
	u32_alias *d32 = (u32_alias *)dest;
	if (!any) {
		for (int xx = 0; xx < 256; xx++)
			seen |= 1u << (babits[xx] >> 4 & 3);
		for (int c = 0; c < 2; c++) {
			const uint16_t *l = lut[c];
			for (int xx = c ? xsplit : 0, x1 = c ? 256 : xsplit; xx < x1; xx++) {
				const uint32_t px = l[idx[xx]];
				d32[xx] = px | px << 16;
			}
		}
	} else {
		uint8_t collision = 0;
		const int fbcol6 = (t->fbcol & 6) << 6;
		const int mxconst = (t->fbpla & 0x08) << 6;
		for (int c = 0; c < 2; c++) {
			const uint16_t *l = lut[c];
			const int bacol = bac[c];
			const int rb = ((bacol & 0x001f) << 9) | (1 << 14), gb = ((bacol & 0x03e0) << 4) | (1 << 14);
			const int bb = ((bacol & 0x7c00) >> 1) | (1 << 14);
			for (int xx = c ? xsplit : 0, x1 = c ? 256 : xsplit; xx < x1; xx++) {
				const uint32_t sb0 = s_lsb[xx * 2], sb1 = s_lsb[xx * 2 + 1];
				const int i = idx[xx];
				if (!(sb0 | sb1)) {   // (no sprite pixel: both half pixels are the same)
					seen |= 1u << (babits[xx] >> 4 & 3);
					const uint32_t px = l[i];
					d32[xx] = px | px << 16;
					continue;
				}
				const int slip = (babits[xx] & 0x30) >> 1;
				// (MAME's mux index bits 4-9: the character bit 7, PR1118 bit 3, the road bits 0-2, FBPLA bit 3)
				const int mxbase = (i & 0x10) | ((i & 0x08) << 2) | ((i & 0xe0) << 1) | mxconst;
				uint16_t px[2];
				for (int ix = 0; ix < 2; ix++) {
					const uint32_t sb = ix ? sb1 : sb0;
					if (ix && sb == sb0) {   // (the same sprite bits: the same colour and collision)
						px[1] = px[0];
						break;
					}
					const uint32_t hi = sb >> 24;
					collision |= pr1116[(hi & 7) | slip];
					const int mx = pr1123[(pr1122[hi >> 1] & 7) | (hi & 1) << 3 | mxbase];
					int rgb;
					if (mx < 8) {   // (a sprite plane: the bits of its level)
						const uint32_t b = (~sb >> mx) & 0x010101;
						rgb = (int)((b | b >> 7 | b >> 14) & 7);
					} else {   // (the character or background bits)
						const int red = ((i & 0x01) << 8) | rb, grn = ((i & 0x02) << 7) | gb, blu = ((i & 0x04) << 6) | bb;
						rgb = ((~red >> mx) & 1) | ((~grn >> mx) & 1) << 1 | ((~blu >> mx) & 1) << 2;
					}
					px[ix] = pr1121[mx | rgb << 4 | fbcol6];
				}
				dest[xx * 2] = px[0];
				dest[xx * 2 + 1] = px[1];
			}
		}
		t->collision |= collision;
	}
	for (int v = 0; v < 4; v++)
		if (seen >> v & 1)
			t->collision |= pr1116[v << 3];
}

static inline uint8_t cd_bits(uint32_t sprbits, int mux)
{
	const uint32_t s = sprbits >> (mux & 7);
	return (uint8_t)(((s >> 24) & 1) << 3 | ((s >> 16) & 1) << 2 | ((s >> 8) & 1) << 1 | (s & 1));
}

// the sprite bits of a Subroc-3D or Buck Rogers line into s_lsb / s_lplb; 0: none on the line
static unsigned subroc_line_sprites(const uint8_t *plb_end)
{
	uint8_t act[257];
	const unsigned any = spr_starts(act, t->spritepos, t->spritepos + 1, 2);
	if (!any) {
		t->lst = 0;
		return 0;
	}
	rbx_prof_set(TB_PA_SPR);
	memset(s_lsb, 0, sizeof(s_lsb));
	memset(s_lplb, 0, sizeof(s_lplb));
	subroc_sprites(act, any, plb_end);
	rbx_prof_set(TB_PA_LINES);
	return any;
}

static void subroc_line(int y)
{
	static const uint8_t plb_end[16] = { 0, 1, 1, 2, 1, 1, 1, 1, 1, 1, 1, 1, 0, 1, 1, 2 };
	uint16_t *dest = s_bm + y * SCR_W;
	const uint8_t *pr1419 = s_prom, *pr1620 = s_prom + 0x200, *pr1450 = s_prom + 0x500, *pr1454 = s_prom + 0x920;
	uint8_t fore[256];
	fg_line(y, fore);
	prepare_sprites(y, s_prom + 0x300, 0);
	const unsigned any = subroc_line_sprites(plb_end);
	const int flip = t->flip;
	const uint8_t *mux_rom = pr1450 + ((t->ply & 0x02) << 7);
	const int mux_sh = (t->ply & 0x01) * 4;
	const uint8_t *pal = pr1419 + (t->col << 5);
	const uint8_t mux0 = (uint8_t)(mux_rom[0xff] >> mux_sh);   // (no sprite pixel: PLB all clear)
	for (int xx = 0; xx < 256; xx++) {
		const uint8_t foreraw = !flip ? fore[xx] : fore[((pr1454[(xx >> 3) & 0x1f] << 3) | (xx & 7)) & 0xff];
		const uint8_t forebits = pr1620[foreraw];
		const uint8_t mplb = (foreraw & 0x80) || ((forebits & 0x0f) == 0);
		const uint32_t sb0 = any ? s_lsb[xx * 2] : 0, sb1 = any ? s_lsb[xx * 2 + 1] : 0;
		const unsigned pb0 = any ? s_lplb[xx * 2] : 0, pb1 = any ? s_lplb[xx * 2 + 1] : 0;
		if (!(sb0 | sb1 | pb0 | pb1)) {   // (no sprite pixel: both half pixels are the same)
			const uint8_t mux = mplb ? mux0 : 0;
			const int finalbits = (mux & 0x08) ? 0 : forebits;
			const uint16_t px = pal[(finalbits & 0x0f) | ((mux & 0x08) << 1)];
			dest[xx * 2] = px;
			dest[xx * 2 + 1] = px;
			continue;
		}
		for (int ix = 0; ix < 2; ix++) {
			const uint32_t sprbits = ix ? sb1 : sb0;
			const unsigned plb = ix ? pb1 : pb0;
			uint8_t mux;
			if (mplb)
				mux = (uint8_t)(mux_rom[plb ^ 0xff] >> mux_sh);
			else
				mux = 0;
			const uint8_t cd = cd_bits(sprbits, mux);
			const int finalbits = (mux & 0x08) ? cd : forebits;
			dest[xx * 2 + ix] = pal[(finalbits & 0x0f) | ((mux & 0x08) << 1)];
		}
	}
}

static void buckrog_line(int y)
{
	static const uint8_t plb_end[16] = { 0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 2 };
	uint16_t *dest = s_bm + y * SCR_W;
	const uint8_t *pr5194 = s_prom, *pr5198 = s_prom + 0x500, *pr5199 = s_prom + 0x700;
	uint8_t fore[256];
	fg_line(y, fore);
	prepare_sprites(y, s_prom + 0x100, 0);
	const unsigned any = subroc_line_sprites(plb_end);
	const uint8_t *stars = s_bitmap_ram + y * 256;
	const uint8_t *bgc = s_bgcol + (y | ((t->mov & 0x1f) << 8));
	int bgpal = *bgc;
	bgpal = (bgpal & 0xc0) | ((bgpal & 0x30) << 4) | ((bgpal & 0x0f) << 2);
	const uint8_t *fb = pr5198 + ((t->fchg & 0x03) << 7);
	const uint8_t *obj = pr5199 + ((t->obch & 0x07) << 7);
	for (int xx = 0; xx < 256; xx++) {
		const uint8_t foreraw = fore[((pr5194[((xx >> 3) - 1) & 0x1f] << 3) | (xx & 7)) & 0xff];
		const uint8_t forebits = fb[(foreraw & 0x03) | ((foreraw & 0xf8) >> 1)];
		const uint8_t star = stars[xx];
		const unsigned pb0 = any ? s_lplb[xx * 2] : 0, pb1 = any ? s_lplb[xx * 2 + 1] : 0;
		if (!(pb0 | pb1)) {   // (no PLB bit: the mux is 0xf, both half pixels are the same)
			int palbits;
			if (!(forebits & 0x80) || !(forebits & 0x40))
				palbits = ((forebits & 0x3c) << 2) | ((forebits & 0x06) << 1) | (forebits & 0x01);
			else if (star)
				palbits = 0xff;
			else
				palbits = bgpal;
			dest[xx * 2] = (uint16_t)palbits;
			dest[xx * 2 + 1] = (uint16_t)palbits;
			continue;
		}
		for (int ix = 0; ix < 2; ix++) {
			const uint32_t sprbits = s_lsb[xx * 2 + ix];
			const unsigned plb = ix ? pb1 : pb0;
			// (an LS148: the first set bit of PLB0-7 from bit 0; none: 0xf)
			const uint8_t mux = plb ? (uint8_t)__builtin_ctz(plb) : 0xf;
			const uint8_t cd = cd_bits(sprbits, mux);
			int palbits;
			if (!(forebits & 0x80))
				palbits = ((forebits & 0x3c) << 2) | ((forebits & 0x06) << 1) | (forebits & 0x01);
			else if (!(mux & 0x08))
				palbits = obj[(cd & 0x0f) | ((mux & 0x07) << 4)];
			else if (!(forebits & 0x40))
				palbits = ((forebits & 0x3c) << 2) | ((forebits & 0x06) << 1) | (forebits & 0x01);
			else if (star)
				palbits = 0xff;
			else
				palbits = bgpal;
			dest[xx * 2 + ix] = (uint16_t)palbits;
		}
	}
}

static void draw_line(int y)
{
	switch (s_m) {
	case M_TURBO: turbo_line(y); break;
	case M_SUBROC: subroc_line(y); break;
	default: buckrog_line(y); break;
	}
}

// MAME's screen_device::update_partial(scanline): the lines from the last one drawn up to scanline
static void update_partial(int scanline)
{
	if (scanline < t->last_scan)
		return;
	const int top = t->last_scan, bottom = scanline < SCR_H - 1 ? scanline : SCR_H - 1;
	if (top > bottom)
		return;
	const unsigned pa = rbx_prof_enter(TB_PA_LINES);
	for (int i = 0; i < t->nfgd; i++) {   // (the tiles written since the last draw)
		const int o = t->fgd_list[i];
		t->fgc[o] = t->videoram[o];
		t->fgd[o] = 0;
	}
	t->nfgd = 0;
	for (int y = top; y <= bottom; y++)
		draw_line(y);
	t->last_scan = scanline + 1;
	rbx_prof_leave(pa);
}

static int vpos(unsigned long cyc)   // (the frame starts at the vblank, line VBSTART)
{
	const unsigned long d = cyc - t->frame_base;
	return (int)((d / LINE_CYC + VBSTART) % VTOTAL);
}
static void update_now(void) { update_partial(vpos(s_z.cyc)); }

// MAME: the write, the screen drawn up to the beam, then the tile marked dirty (it shows its old graphics until the
// next draw unless it was already dirty)
static void vram_w(int o, uint8_t v)
{
	t->videoram[o] = v;
	if (o < 0x400) {
		update_now();
		if (!t->fgd[o]) {
			t->fgd[o] = 1;
			t->fgd_list[t->nfgd++] = (uint16_t)o;
		}
	}
}

// ---- memory ----
static uint8_t turbo_read(void *u, uint16_t a)
{
	(void)u;
	if ((a & 0xf800) == 0xa000) {
		const int o = a & 0xff;
		return t->spriteram[(o & 0x07) | ((o & 0xf0) >> 1)];
	}
	if (a >= 0xf800) {
		switch (a & 0x0700) {
		case 0x000: case 0x100: case 0x200: case 0x300:
			return i8255_read(&s_ppi[(a >> 8) & 3], a & 3);
		case 0x400: return i8279_read(&s_kbd, a & 1, s_z.cyc);
		case 0x500: {
			uint8_t v = port8(P_IN0);
			return (uint8_t)((v & ~0x04) | (t->gear ? 0x04 : 0));
		}
		case 0x600:
			update_now();
			return (uint8_t)((port8(P_DSW3) & 0xf0) | (t->collision & 0x0f));
		}
	}
	return 0;
}

static void turbo_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (a >> 11) {
	case 0x14: {   // a000: sprite RAM
		const int o = a & 0xff;
		t->spriteram[(o & 0x07) | ((o & 0xf0) >> 1)] = v;
		break;
	}
	case 0x15:     // a800: the LS259 (coin meters, start lamp)
		if ((a & 7) == 3) t->lamp = v & 1;
		break;
	case 0x16: t->spritepos[a & 0x3ff] = v; break;
	case 0x17: t->last_analog = port8(P_DIAL); break;
	case 0x1c:
		vram_w(a & 0x7ff, v);
		break;
	case 0x1d: update_now(); t->collision = 0; break;
	case 0x1e: t->ram[a & 0x7ff] = v; break;
	case 0x1f:
		switch (a & 0x0700) {
		case 0x000: case 0x100: case 0x200: case 0x300:
			i8255_write(&s_ppi[(a >> 8) & 3], a & 3, v);
			break;
		case 0x400: i8279_write(&s_kbd, a & 1, v, s_z.cyc); break;
		}
		break;
	}
}

static uint8_t subroc_read(void *u, uint16_t a)
{
	(void)u;
	switch (a >> 11) {
	case 0x15:
		switch (a & 3) {
		case 0: return port8(P_IN0) & 0x0c;
		case 1: return port8(P_IN1);
		case 2: return port8(P_DSW2);
		default: return port8(P_DSW3);
		}
	case 0x1d: return i8255_read(&s_ppi[0], a & 3);
	case 0x1e: return i8255_read(&s_ppi[1], a & 3);
	case 0x1f: return i8279_read(&s_kbd, a & 1, s_z.cyc);
	}
	return 0;
}

static void subroc_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (a >> 11) {
	case 0x14:
		if (a & 0x400) t->spriteram[a & 0x3ff] = v;
		else t->spritepos[a & 0x3ff] = v;
		break;
	case 0x16: t->ram[a & 0x7ff] = v; break;
	case 0x1c:
		vram_w(a & 0x7ff, v);
		break;
	case 0x1d: i8255_write(&s_ppi[0], a & 3, v); break;
	case 0x1e: i8255_write(&s_ppi[1], a & 3, v); break;
	case 0x1f: i8279_write(&s_kbd, a & 1, v, s_z.cyc); break;
	}
}

static void sub_to(unsigned long end);
static uint8_t buckrog_read(void *u, uint16_t a)
{
	(void)u;
	switch (a >> 11) {
	case 0x19:
		if ((long)(s_z.cyc - 3 - t->target) >= 0)   // (MAME's main CPU stops before a read at the slice's end)
			sub_to(t->target);
		return i8255_read(&s_ppi[0], a & 3);
	case 0x1a: return i8255_read(&s_ppi[1], a & 3);
	case 0x1b: return i8279_read(&s_kbd, a & 1, s_z.cyc);
	case 0x1d: {
		const uint8_t d1 = port8(P_DSW1), d2 = port8(P_DSW2);
		switch (a & 3) {
		case 0: {
			uint8_t v = port8(P_IN0) & 0xf8;
			if (!(d2 & 0x02)) {   // (accel by pedal: bits 4-5 its Gray code, else the fast / slow buttons)
				const uint8_t p = port8(P_PEDAL);
				v = (uint8_t)((v & ~0x30) | (((p >> 6) ^ (p >> 7) ^ 3) & 3) << 4);
			}
			return v;
		}
		case 1: return port8(P_IN1);
		case 2:
			return (uint8_t)(((d1 >> 6) & 1) << 3 | ((d1 >> 4) & 1) << 2 | ((d1 >> 3) & 1) << 1 | (d1 & 1) |
			                 (((d2 >> 6) & 1) << 3 | ((d2 >> 4) & 1) << 2 | ((d2 >> 3) & 1) << 1 | (d2 & 1)) << 4);
		default:
			return (uint8_t)(((d1 >> 7) & 1) << 3 | ((d1 >> 5) & 1) << 2 | ((d1 >> 2) & 1) << 1 | ((d1 >> 1) & 1) |
			                 (((d2 >> 7) & 1) << 3 | ((d2 >> 5) & 1) << 2 | ((d2 >> 2) & 1) << 1 | ((d2 >> 1) & 1)) << 4);
		}
	}
	}
	return 0;
}

static void buckrog_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	switch (a >> 11) {
	case 0x18:
		vram_w(a & 0x7ff, v);
		break;
	case 0x19:   // (synchronized: the sub CPU catches up first, its IRQ follows port C)
		sub_to(s_z.cyc);
		i8255_write(&s_ppi[0], a & 3, v);
		break;
	case 0x1a: i8255_write(&s_ppi[1], a & 3, v); break;
	case 0x1b: i8279_write(&s_kbd, a & 1, v, s_z.cyc); break;
	case 0x1c:
		if (a & 0x400) t->spriteram[a & 0x3ff] = v;
		else t->spritepos[a & 0x3ff] = v;
		break;
	case 0x1f: t->ram[a & 0x7ff] = v; break;
	}
}

static uint8_t sub_read(void *u, uint16_t a) { (void)u; return a >= 0xe000 ? t->sram[a & 0x7ff] : 0; }
static void sub_write(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a < 0xe000)
		s_bitmap_ram[a] = v & 1;
	else
		t->sram[a & 0x7ff] = v;
}
static uint8_t sub_port_in(z80 *z, uint8_t p)
{
	(void)p;
	if ((long)(z->cyc - 4 - t->sub_end) >= 0) {   // (past the run's end: MAME reads it in the next run, after the main CPU)
		t->ack_pending = 1;
		t->ack_time = z->cyc - 4;
	} else
		i8255_pc6_w(&s_ppi[0], 0);   // (the ACK)
	return t->command;
}

// ---- the panel ----
static void put_px(int x, int y, uint16_t c)   // (panel coordinates as shown)
{
	if (s_m == M_TURBO) {   // (ROT270: the panel is the native rows above the game, its x the native row)
		if (x < 0 || x >= s_pan_h || y < 0 || y >= SCR_W)
			return;
		rbx_video.bitmap[x * rbx_video.pitch + (SCR_W - 1 - y)] = c;
	} else {
		if (x < 0 || x >= SCR_W || y < 0 || y >= s_pan_h)
			return;
		rbx_video.bitmap[(SCR_H + y) * rbx_video.pitch + x] = c;
	}
}
static void rect(int x0, int y0, int w, int h, uint16_t c)
{
	for (int y = y0; y < y0 + h; y++)
		for (int x = x0; x < x0 + w; x++)
			put_px(x, y, c);
}
static void draw_digit(int x, int y, int w, int h, int th, uint8_t seg, uint16_t on, uint16_t off)
{
	const int m = h / 2;
	rect(x + th, y, w - 2 * th, 1, (seg & 0x01) ? on : off);                // a
	rect(x + w - th, y + 1, th, m - 1, (seg & 0x02) ? on : off);           // b
	rect(x + w - th, y + m + 1, th, h - m - 2, (seg & 0x04) ? on : off);   // c
	rect(x + th, y + h - 1, w - 2 * th, 1, (seg & 0x08) ? on : off);       // d
	rect(x, y + m + 1, th, h - m - 2, (seg & 0x10) ? on : off);            // e
	rect(x, y + 1, th, m - 1, (seg & 0x20) ? on : off);                    // f
	rect(x + th, y + m, w - 2 * th, 1, (seg & 0x40) ? on : off);           // g
}

#define PAN_BG (s_npal)
#define PAN_OFF (s_npal + 1)
#define PAN_RED (s_npal + 2)
#define PAN_YEL (s_npal + 3)
#define PAN_BLUE (s_npal + 4)
#define PAN_WHITE (s_npal + 5)

static void draw_panel(void)
{
	const uint8_t *d = s_pan.digits;
	if (s_m == M_TURBO) {
		rect(0, 0, s_pan_h, SCR_W, (uint16_t)PAN_BG);
		static const uint8_t best[5][5] = { { 26, 25, 24, 23, 22 }, { 21, 20, 19, 18, 17 }, { 16, 15, 14, 13, 12 },
		                                    { 11, 10, 9, 8, 7 }, { 6, 5, 4, 3, 2 } };
		static const uint8_t score[5] = { 31, 30, 29, 28, 27 };
		rect(2, 4, s_pan_h - 4, 1, (uint16_t)PAN_BLUE);
		for (int r = 0; r < 5; r++)
			for (int i = 0; i < 5; i++)
				draw_digit(4 + i * 9, 10 + r * 18, 7, 13, 1, d[best[r][i]], (uint16_t)PAN_RED, (uint16_t)PAN_OFF);
		rect(2, 102, s_pan_h - 4, 1, (uint16_t)PAN_BLUE);
		for (int i = 0; i < 5; i++)
			draw_digit(4 + i * 9, 110, 7, 13, 1, d[score[i]], (uint16_t)PAN_YEL, (uint16_t)PAN_OFF);
		rect(2, 130, s_pan_h - 4, 1, (uint16_t)PAN_BLUE);
		// RPM (the accelerator, 0..63) and speed (0..15) bars
		const int w = s_pan_h - 8;
		rect(4, 138, w, 5, (uint16_t)PAN_OFF);
		rect(4, 138, (s_pan.accel & 0x3f) * w / 63, 5, (uint16_t)PAN_RED);
		rect(4, 148, w, 5, (uint16_t)PAN_OFF);
		rect(4, 148, (s_pan.speed & 0x0f) * w / 15, 5, (uint16_t)PAN_WHITE);
		// the gear: L / H
		draw_digit(4, 160, 7, 13, 1, s_pan.gear ? 0x76 : 0x38, (uint16_t)PAN_YEL, (uint16_t)PAN_OFF);
		return;
	}
	rect(0, 0, SCR_W, s_pan_h, (uint16_t)PAN_BG);
	if (s_m == M_BUCKROG) {
		static const uint8_t groups[6][5] = { { 4, 3, 2, 1, 0 }, { 9, 8, 7, 6, 5 }, { 14, 13, 12, 11, 10 },
		                                      { 19, 18, 17, 16, 15 }, { 24, 23, 22, 21, 20 }, { 29, 28, 27, 26, 25 } };
		for (int g = 0; g < 6; g++)
			for (int i = 0; i < 5; i++)
				draw_digit(4 + g * 84 + i * 15, 3, 12, 11, 2, d[groups[g][i]], g ? (uint16_t)PAN_RED : (uint16_t)PAN_YEL,
				           (uint16_t)PAN_OFF);
		return;
	}
	static const uint8_t groups[4][6] = { { 4, 5, 2, 3, 0, 1 }, { 10, 11, 8, 9, 6, 7 }, { 16, 17, 14, 15, 12, 13 },
	                                      { 22, 23, 20, 21, 18, 19 } };
	for (int g = 0; g < 4; g++)
		for (int i = 0; i < 6; i++)
			draw_digit(16 + g * 124 + i * 15, 3, 12, 11, 2, d[groups[g][i]], g ? (uint16_t)PAN_RED : (uint16_t)PAN_YEL,
			           (uint16_t)PAN_OFF);
}

static void tb_render(void)
{
	memcpy(rbx_video.palette, s_pal, sizeof(uint32_t) * (size_t)(s_npal + 6));
	const int pitch = rbx_video.pitch;
	const int y0 = s_m == M_TURBO ? s_pan_h : 0;
	for (int y = 0; y < SCR_H; y++) {
		uint16_t *d = rbx_video.bitmap + (y0 + y) * pitch;
		const uint16_t *s = s_snap + y * SCR_W;
		if (s_m == M_SUBROC)   // (ORIENTATION_FLIP_X)
			for (int x = 0; x < SCR_W; x++)
				d[x] = s[SCR_W - 1 - x];
		else
			memcpy(d, s, SCR_W * sizeof(uint16_t));
	}
	draw_panel();
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap, s_bm, (size_t)SCR_W * SCR_H * sizeof(uint16_t));
	memcpy(s_pan.digits, t->digits, sizeof(s_pan.digits));
	s_pan.accel = t->accel;
	s_pan.speed = t->speed;
	s_pan.gear = t->gear;
	s_pan.lamp = t->lamp;
	rbx_video_frame_done();
}

// ---- frame ----
static void inputs(void)
{
	if (s_m == M_TURBO) {
		const uint8_t p = port8(P_PEDAL);
		if (s_port[P_IN0] >= 0)
			rbx_port_custom(s_port[P_IN0], 0x03, (uint32_t)(((p >> 6) ^ (p >> 7) ^ 3) & 3));
		const uint8_t g = (port8(P_IN0) >> 2) & 1;   // (the gear shift: PORT_TOGGLE)
		if (g && !t->gear_last)
			t->gear ^= 1;
		t->gear_last = g;
	}
}

static void audio_line(void)
{
	rbx_prof_set(TB_PA_SOUND);
	const int n = rbx_line_cycles(&t->frac_samp, SAMP_RATE, FRAME_MHZ, VTOTAL);
	for (int i = 0; i < n; i++)
		rbx_audio_put(samp_mix());
}

// MAME checks the INT line before an instruction: a line raised between runs is taken before the next one
static void run_cpu(z80 *z, unsigned long end, int *line, int hold)
{
	if (*line && !z80_after_ei(z)) {
		z80_check_interrupts(z, 1);
		if (hold && !z->int_pending)
			*line = 0;
	}
	z80_run(z, end, line, hold);
}

static void single_frame(void)
{
	const unsigned long fb = t->frame_base;
	for (int r = 0; r < VTOTAL; r++) {
		if (VBSTART + r == VTOTAL)   // (line 0: the partial updates start over)
			t->last_scan = 0;
		rbx_prof_set(TB_PA_MAIN);
		run_cpu(&s_z, fb + (unsigned long)(r + 1) * LINE_CYC, &t->irq, 1);
		audio_line();
	}
}

// Buck Rogers: MAME's scheduler, slices of the 1/600 s quantum from the base time, cut at the timers (line 0, the
// i8279's scan, the sound update, the vblank); the main CPU first, then the sub CPU. The main CPU's PPI 0 writes let
// the sub CPU catch up first (synchronize); an access at or past a slice's end waits for the next slice (MAME's Z80
// stops between machine cycles)
static void sub_to(unsigned long end)
{
	if (t->ack_pending && (long)(end - t->ack_time) > 0) {
		t->ack_pending = 0;
		i8255_pc6_w(&s_ppi[0], 0);
	}
	if ((long)(s_sz.cyc - end) < 0) {
		t->sub_end = end;
		run_cpu(&s_sz, end, &t->sub_irq, 0);
	}
}

static void dual_frame(void)
{
	const unsigned long fb = t->frame_base, fe = fb + FRAME_CYC, l0 = fb + (VTOTAL - VBSTART) * LINE_CYC;
	int line = 0;
	while ((long)(t->base - fe) < 0) {
		unsigned long target = t->base + QUANTUM;
		if ((long)(fe - target) < 0) target = fe;
		if ((long)(l0 - t->base) > 0 && (long)(l0 - target) < 0) target = l0;
		if ((long)(s_kbd.next - t->base) > 0 && (long)(s_kbd.next - target) < 0) target = s_kbd.next;
		if ((long)(t->snd_next - target) < 0) target = t->snd_next;
		t->target = target;
		rbx_prof_set(TB_PA_MAIN);
		if ((long)(s_z.cyc - target) < 0)
			run_cpu(&s_z, target, &t->irq, 1);
		rbx_prof_set(TB_PA_SUB);
		sub_to(target);
		t->base = target;
		if (t->base == l0)
			t->last_scan = 0;
		if (t->base == t->snd_next)
			t->snd_next += SND_TICK;
		rbx_prof_set(TB_PA_KBD);
		i8279_run_to(&s_kbd, t->base);
		while (line < VTOTAL && (long)(t->base - (fb + (unsigned long)(line + 1) * LINE_CYC)) >= 0) {
			audio_line();
			line++;
		}
	}
}

static void tb_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	inputs();
	if (s_m == M_BUCKROG)
		dual_frame();
	else
		single_frame();
	t->frame_base += FRAME_CYC;
	rbx_prof_set(TB_PA_KBD);
	i8279_run_to(&s_kbd, t->frame_base);
	update_partial(SCR_H - 1);   // (the vblank: the rest of the screen)
	rbx_prof_set(TB_PA_COPY);
	vblank_capture();
	rbx_prof_set(RBX_PA_DRIVER);
	t->irq = 1;   // (irq0_line_hold)
}

// ---- init / reset ----
static void cpu_setup(void)
{
	z80_init(&s_z);
	s_z.read_byte = s_m == M_TURBO ? turbo_read : s_m == M_SUBROC ? subroc_read : buckrog_read;
	s_z.write_byte = s_m == M_TURBO ? turbo_write : s_m == M_SUBROC ? subroc_write : buckrog_write;
	s_z.read_map = s_map;
	s_z.op_rom = s_op;
	s_z.int_data = 0xff;
	if (s_m == M_BUCKROG) {
		z80_init(&s_sz);
		s_sz.read_byte = sub_read;
		s_sz.write_byte = sub_write;
		s_sz.port_in = sub_port_in;
		s_sz.read_map = s_smap;
		s_sz.int_data = 0xff;
	}
	rbx_cheat_prefer_cpu(&s_z);   // (the cheats reach the main Z80)
}

static void map_page(int first, int n, uint8_t *mem, int size)
{
	for (int p = 0; p < n; p++)
		s_map[first + p] = mem + (p * 256) % size;
}

static void map_setup(void)
{
	memset(s_map, 0, sizeof(s_map));
	memset(s_smap, 0, sizeof(s_smap));
	if (s_m == M_TURBO) {
		for (int p = 0; p < 0x60; p++) s_map[p] = s_rom + p * 256;
		map_page(0xb0, 8, t->spritepos, 0x400);
		map_page(0xe0, 8, t->videoram, 0x800);
		map_page(0xf0, 8, t->ram, 0x800);
	} else if (s_m == M_SUBROC) {
		for (int p = 0; p < 0xa0; p++) s_map[p] = s_rom + p * 256;
		map_page(0xa0, 4, t->spritepos, 0x400);
		map_page(0xa4, 4, t->spriteram, 0x400);
		map_page(0xb0, 8, t->ram, 0x800);
		map_page(0xe0, 8, t->videoram, 0x800);
	} else {
		for (int p = 0; p < 0x80; p++) s_map[p] = s_rom + p * 256;
		map_page(0xc0, 8, t->videoram, 0x800);
		map_page(0xe0, 4, t->spritepos, 0x400);
		map_page(0xe4, 4, t->spriteram, 0x400);
		map_page(0xf8, 8, t->ram, 0x800);
		for (int p = 0; p < 0x20; p++) s_smap[p] = s_srom + p * 256;
		for (int p = 0xe0; p < 0x100; p++) s_smap[p] = t->sram + (p & 7) * 256;
	}
}

static uint8_t ppi_zero(void *u) { (void)u; return 0; }

static void ppi_setup(void)
{
	memset(s_ppi, 0, sizeof(s_ppi));
	for (int i = 0; i < 4; i++) {
		s_ppi[i].in_pa = s_ppi[i].in_pb = s_ppi[i].in_pc = ppi_zero;
		s_ppi[i].tri_pa = s_ppi[i].tri_pb = s_ppi[i].tri_pc = 0;
	}
	if (s_m == M_TURBO) {
		s_nppi = 4;
		s_ppi[0].out_pa = tb_ppi0a_w; s_ppi[0].out_pb = tb_ppi0b_w; s_ppi[0].out_pc = tb_ppi0c_w;
		s_ppi[1].out_pa = tb_ppi1a_w; s_ppi[1].out_pb = tb_ppi1b_w; s_ppi[1].out_pc = tb_ppi1c_w;
		s_ppi[2].out_pa = turbo_sound_a_w; s_ppi[2].out_pb = turbo_sound_b_w; s_ppi[2].out_pc = turbo_sound_c_w;
		s_ppi[3].in_pa = tb_analog_r; s_ppi[3].in_pb = tb_dsw2_r; s_ppi[3].out_pc = tb_ppi3c_w;
	} else if (s_m == M_SUBROC) {
		s_nppi = 2;
		s_ppi[0].out_pa = sr_ppi0a_w; s_ppi[0].out_pb = sr_ppi0b_w; s_ppi[0].out_pc = sr_ppi0c_w;
		s_ppi[1].out_pa = subroc_sound_a_w; s_ppi[1].out_pb = subroc_sound_b_w; s_ppi[1].out_pc = subroc_sound_c_w;
	} else {
		s_nppi = 2;
		s_ppi[0].out_pa = br_ppi0a_w; s_ppi[0].out_pb = br_ppi0b_w; s_ppi[0].out_pc = br_ppi0c_w;
		s_ppi[1].out_pa = buckrog_sound_a_w; s_ppi[1].out_pb = buckrog_sound_b_w; s_ppi[1].out_pc = br_ppi1c_w;
	}
	memset(&s_kbd, 0, sizeof(s_kbd));
	s_kbd.in_rl = kbd_rl;
	s_kbd.out_sl = kbd_sl;
	s_kbd.out_disp = kbd_disp;
	s_kbd.clock = KBD_HZ;
	s_kbd.cpu_hz = CPU_HZ;
}

static void tb_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct tb_state, state_end));
	for (int i = 0; i < NCH; i++) {
		t->ch[i].idx = -1;
		t->ch[i].vol = 1.0f;
	}
	if (s_bitmap_ram)
		memset(s_bitmap_ram, 0, 0xe000);
	memset(s_bm, 0, (size_t)SCR_W * SCR_H * sizeof(uint16_t));
	cpu_setup();
	ppi_setup();
	for (int i = 0; i < s_nppi; i++)
		i8255_reset(&s_ppi[i]);
	i8279_reset(&s_kbd, 0);
	t->last_scan = SCR_H;   // (MAME's time 0 is the vblank: nothing to draw before line 0)
	t->snd_next = SND_TICK;
}

static void tb_exit(void)
{
	rbx_video_wait_idle();
	for (int i = 0; i < NSAMP; i++) {
		free(s_samp[i]);
		s_samp[i] = NULL;
	}
	free(s_op); s_op = NULL;
	free(s_bm); s_bm = NULL;
	free(s_snap); s_snap = NULL;
	free(s_fg); s_fg = NULL;
	free(s_bitmap_ram); s_bitmap_ram = NULL;
	free(t); t = NULL;
}

// MAME compute_resistor_weights(0, 255, -1.0, ...): the networks' weights, scaled so that the greatest gives 255
static void res_weights(const int *res[3], const int n[3], int pulldown, double w[3][4])
{
	double max = 0;
	for (int k = 0; k < 3; k++) {
		double sum = 0;
		for (int i = 0; i < n[k]; i++) {
			double r0 = 1.0 / pulldown, r1 = 1.0 / 1e12;
			for (int j = 0; j < n[k]; j++) {
				if (j == i) r1 += 1.0 / res[k][j];
				else r0 += 1.0 / res[k][j];
			}
			r0 = 1.0 / r0;
			r1 = 1.0 / r1;
			w[k][i] = 255.0 * r0 / (r1 + r0);
			sum += w[k][i];
		}
		if (max < sum) max = sum;
	}
	const double scale = 255.0 / max;
	for (int k = 0; k < 3; k++)
		for (int i = 0; i < n[k]; i++)
			w[k][i] *= scale;
}
static int comb3(const double *w, int b0, int b1, int b2) { return (int)(w[0] * b0 + (w[1] * b1 + w[2] * b2) + 0.5); }

static void palette_setup(void)
{
	double w[3][4];
	if (s_m == M_BUCKROG) {
		static const int r1[3] = { 1000, 500, 250 }, r2[4] = { 2200, 1000, 500, 250 };
		const int *res[3] = { r1, r1, r2 };
		static const int n[3] = { 3, 3, 4 };
		res_weights(res, n, 1000, w);
		s_npal = 1024;
		for (int i = 0; i < 1024; i++) {
			const int r = comb3(w[0], i & 1, (i >> 1) & 1, (i >> 2) & 1);
			const int g = comb3(w[1], (i >> 3) & 1, (i >> 4) & 1, (i >> 5) & 1);
			const int b = (int)(w[2][0] * ((i >> 8) & 1) + (w[2][1] * ((i >> 9) & 1) + (w[2][2] * ((i >> 6) & 1) +
			                    w[2][3] * ((i >> 7) & 1))) + 0.5);
			s_pal[i] = (uint32_t)(r << 16 | g << 8 | b);
		}
	} else {
		static const int r1[3] = { 1000, 470, 220 }, r2[2] = { 470, 220 };
		const int *res[3] = { r1, r1, r2 };
		static const int n[3] = { 3, 3, 2 };
		res_weights(res, n, 470, w);
		s_npal = 256;
		for (int i = 0; i < 256; i++) {
			const int r = comb3(w[0], i & 1, (i >> 1) & 1, (i >> 2) & 1);
			const int g = comb3(w[1], (i >> 3) & 1, (i >> 4) & 1, (i >> 5) & 1);
			const int b = (int)(w[2][0] * ((i >> 6) & 1) + w[2][1] * ((i >> 7) & 1) + 0.5);
			s_pal[i] = (uint32_t)(r << 16 | g << 8 | b);
		}
	}
	s_pal[s_npal + 0] = 0x000000;   // (panel: background, unlit segment, red, yellow, blue, white)
	s_pal[s_npal + 1] = 0x2a0606;
	s_pal[s_npal + 2] = 0xff1a26;
	s_pal[s_npal + 3] = 0xe6e626;
	s_pal[s_npal + 4] = 0x1a80e6;
	s_pal[s_npal + 5] = 0xe6e6e6;
}

static void turbo_rom_decode(uint8_t *rom)
{
	static const uint8_t xortable[4][32] = {
		{ 0x00,0x44,0x0c,0x48,0x00,0x44,0x0c,0x48, 0xa0,0xe4,0xac,0xe8,0xa0,0xe4,0xac,0xe8,
		  0x60,0x24,0x6c,0x28,0x60,0x24,0x6c,0x28, 0xc0,0x84,0xcc,0x88,0xc0,0x84,0xcc,0x88 },
		{ 0x00,0x44,0x18,0x5c,0x14,0x50,0x0c,0x48, 0x28,0x6c,0x30,0x74,0x3c,0x78,0x24,0x60,
		  0x60,0x24,0x78,0x3c,0x74,0x30,0x6c,0x28, 0x48,0x0c,0x50,0x14,0x5c,0x18,0x44,0x00 },
		{ 0x00,0x00,0x28,0x28,0x90,0x90,0xb8,0xb8, 0x28,0x28,0x00,0x00,0xb8,0xb8,0x90,0x90,
		  0x00,0x00,0x28,0x28,0x90,0x90,0xb8,0xb8, 0x28,0x28,0x00,0x00,0xb8,0xb8,0x90,0x90 },
		{ 0x00,0x14,0x88,0x9c,0x30,0x24,0xb8,0xac, 0x24,0x30,0xac,0xb8,0x14,0x00,0x9c,0x88,
		  0x48,0x5c,0xc0,0xd4,0x78,0x6c,0xf0,0xe4, 0x6c,0x78,0xe4,0xf0,0x5c,0x48,0xd4,0xc0 },
	};
	static const int findtable[24] = { 0,1,0,1, 2,1,2,1, 3,1,3,1, 3,1,3,1, 0,1,0,1, 2,1,2,1 };
	for (int offs = 0; offs < 0x6000; offs++) {
		const uint8_t src = rom[offs];
		const int i = findtable[offs >> 10];
		int j = src >> 2;
		if (src & 0x80) j ^= 0x3f;
		rom[offs] = src ^ xortable[i][j];
	}
}

static int tb_init(const rbx_game *g)
{
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	if (!strcmp(mach, "turbo")) s_m = M_TURBO;
	else if (!strcmp(mach, "subroc3d")) s_m = M_SUBROC;
	else if (!strcmp(mach, "buckroge") || !strcmp(mach, "buckrogu")) s_m = M_BUCKROG;
	else return -1;
	s_enc = !strcmp(mach, "buckroge");
	uint32_t fgs = 0, rs = 0, bgs = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_spr = rbx_region("sprites", &s_spr_size);
	const uint8_t *fg = rbx_region("fgtiles", &fgs);
	s_prom = rbx_region("proms", &s_prom_size);
	const uint32_t need_rom = s_m == M_TURBO ? 0x6000 : s_m == M_SUBROC ? 0xa000 : 0x8000;
	const uint32_t need_spr = s_m == M_TURBO ? 0x20000 : 0x40000;
	const uint32_t need_prom = s_m == M_TURBO ? 0x1000 : s_m == M_SUBROC ? 0x940 : 0xb00;
	int ok = s_rom && s_rom_size >= need_rom && s_spr && s_spr_size >= need_spr && fg && fgs >= 0x1000 && s_prom &&
	         s_prom_size >= need_prom;
	if (s_m == M_TURBO) {
		s_road = rbx_region("road", &rs);
		ok = ok && s_road && rs >= 0x4800;
	} else if (s_m == M_BUCKROG) {
		s_srom = rbx_region("subcpu", &s_srom_size);
		s_bgcol = rbx_region("bgcolor", &bgs);
		ok = ok && s_srom && s_srom_size >= 0x2000 && s_bgcol && bgs >= 0x2000;
	}
	if (!ok) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	rbx_prof_name(RBX_PA_DRV, s_tb_pa_names, TB_PA_END - RBX_PA_DRV);
	t = calloc(1, sizeof(*t));
	s_bm = calloc((size_t)SCR_W * SCR_H, sizeof(uint16_t));
	s_snap = calloc((size_t)SCR_W * SCR_H, sizeof(uint16_t));
	s_fg = calloc(256, 64);
	if (s_m == M_BUCKROG)
		s_bitmap_ram = calloc(1, 0xe000);
	if (!t || !s_bm || !s_snap || !s_fg || (s_m == M_BUCKROG && !s_bitmap_ram)) {
		rbx_fail("%s: out of memory", g->set);
		tb_exit();
		return -1;
	}
	// decryption
	if (s_m == M_TURBO && !strcmp(init, "turbo_enc"))
		turbo_rom_decode(s_rom);
	if (s_enc) {
		s_op = calloc(1, 0x10000);
		if (!s_op || segacrpt_decode("315-5014", s_rom, s_op)) {
			rbx_fail("%s: decryption failed", g->set);
			tb_exit();
			return -1;
		}
	}
	if (s_m == M_TURBO) {   // (the colour tables: by PR1118, emptied for this game's PROMs)
		for (int i = 0; i < 256; i++)
			s_fcode[i] = (uint8_t)(((i & 0x80) >> 3) | (s_prom[0x100 + i] & 0x0f));
		memset(s_lut_key, 0, sizeof(s_lut_key));
	}
	// the characters (gfx_8x8x2_planar)
	for (int c = 0; c < 256; c++)
		for (int y = 0; y < 8; y++) {
			const uint8_t p0 = fg[c * 8 + y], p1 = fg[0x800 + c * 8 + y];
			for (int x = 0; x < 8; x++)
				s_fg[c * 64 + y * 8 + x] = (uint8_t)(((p1 >> (7 - x)) & 1) << 1 | ((p0 >> (7 - x)) & 1));
		}
	// the sprite X steps (Turbo: VR1 = 31, VR2 = 91 as MAME's adjusters)
	for (int i = 0; i < 256; i++)
		s_xstep[i] = s_m == M_TURBO ? sprite_xscale((uint8_t)i, 1.0e3 * 31 / 100.0, 1.0e3 * 91 / 100.0, 100e-12)
		           : s_m == M_SUBROC ? sprite_xscale((uint8_t)i, 1.2e3, 1.2e3, 220e-12)
		           : sprite_xscale((uint8_t)i, 1.2e3, 820, 220e-12);
	palette_setup();
	// sound
	static const char *const turbo_names[] = { "01", "02", "03", "04", "05", "06", "skidding", "idle", "ambulanc", NULL };
	static const char *const subroc_names[] = { "01", "02", "03", "04", "05", "06", "07", "08", "09", "11", "12", NULL };
	static const char *const buckrog_names[] = { "alarm0", "alarm1", "alarm2", "alarm3", "exp", "fire", "rebound", "hit",
	                                             "shipsnd1", "shipsnd2", "shipsnd3", NULL };
	const char *const *names = s_m == M_TURBO ? turbo_names : s_m == M_SUBROC ? subroc_names : buckrog_names;
	rbx_zip *z = rbx_samples_open(s_m == M_TURBO ? "turbo" : s_m == M_SUBROC ? "subroc3d" : "buckrog");
	for (int i = 0; names[i] && i < NSAMP; i++)
		s_samp[i] = z ? rbx_sample_load(z, names[i], SAMP_RATE, &s_samp_len[i]) : NULL;
	if (z)
		rbx_zip_close(z);
	for (int i = 0; i < NSAMP; i++)
		if (s_samp[i] && !s_samp_len[i]) {
			free(s_samp[i]);
			s_samp[i] = NULL;
		}
	static const char *const pn[P_NPORTS] = { "IN0", "IN1", "DSW1", "DSW2", "DSW3", "DIAL", "PEDAL" };
	for (int i = 0; i < P_NPORTS; i++)
		s_port[i] = rbx_port_find(pn[i]);
	s_pan_w = SCR_W;
	s_pan_h = s_m == M_TURBO ? 56 : 17;
	if (rbx_audio_setup(SAMP_RATE) || rbx_video_setup(SCR_W, SCR_H + s_pan_h, s_npal + 6)) {
		rbx_fail("%s: out of memory", g->set);
		tb_exit();
		return -1;
	}
	map_setup();
	tb_reset();
	return 0;
}

static int tb_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = rbx_state_io(ctx, "tb", t, (uint32_t)offsetof(struct tb_state, state_end));
	z80 z = s_z, sz = s_sz;
	rc |= rbx_state_io(ctx, "tb_z80", &z, sizeof(z));
	if (s_m == M_BUCKROG) {
		rc |= rbx_state_io(ctx, "tb_sub", &sz, sizeof(sz));
		rc |= rbx_state_io(ctx, "tb_bitmap", s_bitmap_ram, 0xe000);
	}
	for (int i = 0; i < s_nppi; i++)
		rc |= rbx_state_io(ctx, "tb_ppi", (uint8_t *)&s_ppi[i] + I8255_STATE_OFFSET, (uint32_t)I8255_STATE_SIZE);
	rc |= rbx_state_io(ctx, "tb_kbd", (uint8_t *)&s_kbd + I8279_STATE_OFFSET, (uint32_t)I8279_STATE_SIZE);
	if (!rc && load) {
		z.read_byte = s_z.read_byte; z.write_byte = s_z.write_byte; z.port_in = NULL; z.port_out = NULL;
		z.userdata = NULL; z.read_map = s_map; z.op_rom = s_op;
		s_z = z;
		if (s_m == M_BUCKROG) {
			sz.read_byte = sub_read; sz.write_byte = sub_write; sz.port_in = sub_port_in; sz.port_out = NULL;
			sz.userdata = NULL; sz.read_map = s_smap; sz.op_rom = NULL;
			s_sz = sz;
		}
		for (int i = 0; i < NCH; i++)
			if (t->ch[i].idx >= NSAMP || (t->ch[i].idx >= 0 && !s_samp[t->ch[i].idx]))
				t->ch[i].idx = -1;
	}
	return rc ? -1 : 0;
}
static int tb_save(void *ctx) { return tb_state(ctx, 0); }
static int tb_load(void *ctx) { return tb_state(ctx, 1); }

static int tb_supported(const char *machine)
{
	const size_t n = strcspn(machine, ":");
	static const char *const ms[] = { "turbo", "subroc3d", "buckroge", "buckrogu" };
	for (int i = 0; i < 4; i++)
		if (strlen(ms[i]) == n && !strncmp(machine, ms[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_turbo = { "Sega Z80-3D", tb_init, tb_exit, tb_reset, tb_frame, tb_save, tb_load, tb_supported,
                                   tb_render, NULL };
