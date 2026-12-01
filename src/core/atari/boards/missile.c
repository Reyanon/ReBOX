/*  Atari Missile Command. Ported from MAME src/mame/atari/missile.cpp (BSD-3-Clause, copyright-holders: Ray Kurtz,
    Aaron Giles).
    A 6502 at 1.25 MHz (0.625 MHz from line 224 to the frame's end), 16 KB of RAM that is the 2 bpp bitmap too (the
    bottom 32 lines with a third bit), MADSEL: the access five clocks after an opcode fetch of (zp,x) form goes to the
    bitmap's pixel at that address (writes a pixel, reads its bits); the IRQ pin follows its timer only at the opcode
    fetches (sync_cb). A POKEY (its ALLPOT the R8 switches), 8 colours from RAM, a trackball. 256 x 231 of 320 x 256
    at 5 MHz; the screen drawn 32 lines at a time (MAME's partial update at the IRQ timer).
    Not done: the POKEY's RC output filter; the bootlegs without a POKEY (missilea / missileb machines), flip screen.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "../../sound/pokey.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define VIS_W 256
#define VIS_Y0 25
#define VIS_H (256 - VIS_Y0)
#define LINES 256
#define FRAME_MHZ 61035            // 5 MHz / (320 x 256)

static uint8_t *s_rom, *s_prom;
static uint32_t s_rom_size, s_prom_size;
static int s_port_in0, s_port_in1, s_port_r10, s_port_r8, s_track[4];

static struct mi_state {
	uint8_t vram[0x4000];
	uint8_t pal[8];
	uint8_t irq_state, irq_pin, ctrld, flip;
	int64_t madsel_last;
	int64_t snd_done;
	uint32_t frame;
	uint8_t state_end;
} *s_bp;
#define b (*s_bp)
static m6502_t s_cpu;
static pokey_t s_pokey;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static int16_t *s_tmp;
static int s_line, s_next_line;
static uint8_t *s_lbuf;           // the screen's pens (3 bits), drawn 32 lines at a time
static struct {
	uint8_t lbuf[VIS_W * 256];
	uint8_t pal[8];
} *s_snap;

// ---- the sound chip run to the CPU's clock ----
static void snd_sync(void)
{
	const int64_t now = s_cpu.cycles;
	if (now <= b.snd_done)
		return;
	const uint32_t clocks = (uint32_t)(now - b.snd_done);
	b.snd_done = now;
	const int k = pokey_advance(&s_pokey, clocks, s_tmp, s_mix_cap - s_mix_n);
	for (int j = 0; j < k; j++)
		s_mix[s_mix_n + j] += s_tmp[j];
	s_mix_n += k;
}

// ---- MADSEL and the bitmap's special accesses ----
static int get_madsel(void)
{
	if (b.madsel_last) {
		const int madsel = (s_cpu.cycles - b.madsel_last) == 5;
		if (madsel)
			b.madsel_last = 0;
		return madsel;
	}
	return 0;
}
static uint32_t bit3_addr(uint32_t pixaddr)
{
	return ((pixaddr & 0x0800) >> 1) | ((~pixaddr & 0x0800) >> 2) | ((pixaddr & 0x07f8) >> 2) | ((pixaddr & 0x1000) >> 12);
}
static void vram_mad_w(uint16_t offset, uint8_t data)
{
	static const uint8_t lookup[4] = { 0x00, 0x0f, 0xf0, 0xff };
	uint32_t a = offset >> 2;
	uint8_t mask = s_prom[(offset & 7) | 0x10];
	b.vram[a] = (uint8_t)((b.vram[a] & mask) | (lookup[data >> 6] & ~mask));
	if ((offset & 0xe000) == 0xe000) {
		a = bit3_addr(offset);
		const uint8_t d = (uint8_t)-((data >> 5) & 1);
		mask = s_prom[(offset & 7) | 0x18];
		b.vram[a] = (uint8_t)((b.vram[a] & mask) | (d & ~mask));
		s_cpu.cycles++;   // (adjust_icount(-1))
	}
}
static uint8_t vram_mad_r(uint16_t offset)
{
	uint8_t result = 0xff;
	uint32_t a = offset >> 2;
	const uint8_t d = (uint8_t)(b.vram[a] & (0x11 << (offset & 3)));
	if ((d & 0xf0) == 0) result &= (uint8_t)~0x80;
	if ((d & 0x0f) == 0) result &= (uint8_t)~0x40;
	if ((offset & 0xe000) == 0xe000) {
		a = bit3_addr(offset);
		if ((b.vram[a] & (1 << (offset & 7))) == 0)
			result &= (uint8_t)~0x20;
		s_cpu.cycles++;
	}
	return result;
}

// ---- the 6502 (trampoline_map: every access checks MADSEL first) ----
static uint8_t portv(int p) { return p >= 0 ? (uint8_t)rbx_port_read(p) : 0xff; }
static uint8_t allpot(void *ctx) { (void)ctx; return portv(s_port_r8); }
static uint8_t map_r(uint16_t a)
{
	a &= 0x7fff;
	if (a < 0x4000) return b.vram[a];
	if (a >= 0x5000) return s_rom[a];
	if ((a & 0xf800) == 0x4000) {
		snd_sync();
		return pokey_read(&s_pokey, a & 0x0f);
	}
	switch (a & 0xff00) {
	case 0x4800:   // trackball_r
		if (b.ctrld) {
			const int t = b.flip ? 2 : 0;
			return (uint8_t)(((portv(s_track[t + 1]) << 4) & 0xf0) | (portv(s_track[t]) & 0x0f));
		}
		return portv(s_port_in0);
	case 0x4900: {   // IN1: bit 7 the vblank (v < 24)
		if (s_port_in1 >= 0)
			rbx_port_custom(s_port_in1, 0x80, s_line < 24 ? 0x80 : 0);
		return portv(s_port_in1);
	}
	case 0x4a00: return portv(s_port_r10);
	}
	return 0xff;
}
static void map_w(uint16_t a, uint8_t v)
{
	a &= 0x7fff;
	if (a < 0x4000) { b.vram[a] = v; return; }
	if ((a & 0xf800) == 0x4000) {
		snd_sync();
		pokey_write(&s_pokey, a & 0x0f, v);
		return;
	}
	switch (a & 0xff00) {
	case 0x4800:   // output_w
		b.ctrld = v & 1;
		b.flip = (uint8_t)((~v & 0x40) != 0);
		break;
	case 0x4b00: b.pal[a & 7] = v; break;
	case 0x4d00: b.irq_state = 0; break;   // irqack_w
	}
}
static uint8_t cpu_read(void *ctx, uint16_t a)
{
	(void)ctx;
	if (get_madsel())
		return vram_mad_r(a);
	const uint8_t v = map_r(a);
	if (!b.irq_pin && (v & 0x1f) == 0x01 && s_cpu.sync)   // load_madsel
		b.madsel_last = s_cpu.cycles;
	return v;
}
static void cpu_write(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (get_madsel())
		vram_mad_w(a, v);
	else
		map_w(a, v);
}
static void sync_w(void *ctx)   // the IRQ pin follows the timer's state at the opcode fetches
{
	(void)ctx;
	if (b.irq_state != b.irq_pin) {
		b.irq_pin = b.irq_state;
		m6502_set_irq(&s_cpu, b.irq_pin);
	}
}

// ---- the screen ----
static void draw_lines(int y0, int y1)   // (screen lines y0 .. y1 - 1, not flipped)
{
	for (int y = y0; y < y1; y++) {
		uint8_t *d = s_lbuf + y * VIS_W;
		const uint8_t *src = &b.vram[y * 64];
		const uint8_t *src3 = y >= 224 ? &b.vram[bit3_addr((uint32_t)y << 8)] : NULL;
		for (int x = 0; x < VIS_W; x++) {
			uint8_t pix = (uint8_t)(src[x / 4] >> (x & 3));
			pix = (uint8_t)(((pix >> 2) & 4) | ((pix << 1) & 2));
			if (src3)
				pix |= (uint8_t)((src3[(x / 8) * 2] >> (x & 7)) & 1);
			d[x] = pix;
		}
	}
}
static void partial(int upto)
{
	if (upto > LINES)
		upto = LINES;
	if (upto > s_next_line) {
		draw_lines(s_next_line, upto);
		s_next_line = upto;
	}
}
static void mi_render(void)
{
	for (int i = 0; i < 8; i++) {   // palette_w: pal1bit of the inverted bits 3, 2, 1
		const uint8_t d = (uint8_t)~s_snap->pal[i];
		rbx_video.palette[i] = (uint32_t)((((d >> 3) & 1) ? 0xff0000 : 0) | (((d >> 2) & 1) ? 0x00ff00 : 0) | (((d >> 1) & 1) ? 0xff : 0));
	}
	uint16_t *bm = rbx_video.bitmap;
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = bm + y * rbx_video.pitch;
		const uint8_t *s = s_snap->lbuf + (y + VIS_Y0) * VIS_W;
		for (int x = 0; x < VIS_W; x++)
			d[x] = s[x];
	}
}

// ---- the frame ----
static void mi_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	int64_t target = s_cpu.cycles;
	for (int line = 0; line < LINES; line++) {
		s_line = line;
		if ((line & 31) == 0) {   // clock_irq: the state from bit 5 of the line, the screen drawn up to it
			b.irq_state = (uint8_t)((~line >> 5) & 1);
			partial(line);
		}
		target += line >= 224 ? 40 : 80;   // (MASTER_CLOCK / 16 from line 224: adjust_cpu_speed)
		m6502_run_until(&s_cpu, target);
	}
	partial(LINES);
	rbx_video_wait_idle();
	memcpy(s_snap->lbuf, s_lbuf, sizeof(s_snap->lbuf));
	memcpy(s_snap->pal, b.pal, sizeof(b.pal));
	rbx_video_frame_done();
	s_next_line = 0;
	snd_sync();
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	b.frame++;
}

static void mi_reset(void)
{
	memset(&b, 0, offsetof(__typeof__(b), state_end));
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = cpu_read;
	s_cpu.write = cpu_write;
	s_cpu.sync_w = sync_w;
	m6502_reset(&s_cpu);
	pokey_reset(&s_pokey);
	s_next_line = 0;
	s_mix_n = 0;
}

static void mi_exit(void)
{
	free(s_mix);
	s_mix = NULL;
	free(s_tmp);
	s_tmp = NULL;
	free(s_lbuf);
	s_lbuf = NULL;
	free(s_snap);
	s_snap = NULL;
	free(s_bp);
	s_bp = NULL;
}

static int mi_init(const rbx_game *g)
{
	if (!s_bp && !(s_bp = (struct mi_state *)calloc(1, sizeof(*s_bp)))) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_prom = rbx_region("proms", &s_prom_size);
	if (!s_rom || s_rom_size < 0x8000 || !s_prom || s_prom_size < 0x20) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_r10 = rbx_port_find("R10");
	s_port_r8 = rbx_port_find("R8");
	static const char *const tn[4] = { "TRACK0_X", "TRACK0_Y", "TRACK1_X", "TRACK1_Y" };
	for (int i = 0; i < 4; i++)
		s_track[i] = rbx_port_find(tn[i]);
	pokey_init(&s_pokey, 1250000);
	s_pokey.allpot_r = allpot;
	const uint32_t rate = pokey_rate(&s_pokey);
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	s_tmp = (int16_t *)calloc((size_t)s_mix_cap, sizeof(int16_t));
	s_lbuf = (uint8_t *)calloc(VIS_W * 256, 1);
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_mix || !s_tmp || !s_lbuf || !s_snap || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, 8)) {
		rbx_fail("%s: out of memory", g->set);
		mi_exit();
		return -1;
	}
	mi_reset();
	return 0;
}

static int mi_state(void *ctx, int load)
{
	m6502_t c = s_cpu;
	int rc = 0;
	rc |= rbx_state_io(ctx, "m6502", &c, (uint32_t)offsetof(m6502_t, cycles) + sizeof(c.cycles));
	rc |= rbx_state_io(ctx, "missile", &b, (uint32_t)offsetof(__typeof__(b), state_end));
	rc |= pokey_state(&s_pokey, ctx, load, "pokey");
	if (!rc && load) {
		memcpy(&s_cpu, &c, offsetof(m6502_t, cycles) + sizeof(c.cycles));
		s_next_line = 0;
	}
	return rc ? -1 : 0;
}

static int mi_save(void *ctx) { return mi_state(ctx, 0); }
static int mi_load(void *ctx) { return mi_state(ctx, 1); }
static int mi_supported(const char *machine) { return !strcmp(machine, "missile"); }

const rbx_driver rbx_drv_missile = { "Atari Missile Command", mi_init, mi_exit, mi_reset, mi_frame, mi_save, mi_load,
                                     mi_supported, mi_render, NULL };
