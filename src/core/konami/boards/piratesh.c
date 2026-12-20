/*  Konami Pirate Ship (a medal game). Ported from MAME src/mame/konami/piratesh.cpp (BSD-3-Clause, copyright-holders:
    R. Belmont) and the devices it uses (k053250_ps.cpp: Olivier Galibert; k053252.cpp: Luca Elia, David Haywood;
    k053246_k053247_k055673.cpp, k054156_k054157_k056832.cpp: David Haywood; src/devices/machine/ticket.cpp: Aaron
    Giles). A 68000 at 16 MHz, the K056832 tilemaps (4 bpp, the Pirate Ship layout), the K055673 sprites (its PS layout),
    the K053250 road layer (the Pirate Ship version), the K055555 for the layers' order and enables only, the K053252
    CCU, a battery-backed RAM, a ticket dispenser and a hopper, the helm (a quadrature dial), a K054539 on the main CPU's
    bus with its timer as IRQ 4. MAME's screen update into a bitmap_rgb32 (konamigx_v.c's pre-GX RGB mode).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/k054539.h"
#include "../video/k056832.h"
#include "../video/k055673.h"
#include "../video/k053250.h"
#include "konamigx.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAIN_CLOCK 16000000u      // (XTAL(32'000'000) / 2)
#define SND_RATE 48000            // (the K054539 at 18.432 MHz: clock / 384)
#define VIS_H 224
#define VIS_W 385                 // (the CCU's visible area: 40 .. 424, set_offsets(40, 16))
#define NVRAM_SIZE 0x4000         // 080000: the battery-backed RAM (gx.workram's first 16 KB; 084000 the rest)
#define LVC_DMA_CYCLES 5803       // (the K053250's DMA: 256 + 4096 ticks at 12 MHz, in CPU cycles)
#define TICKET_PERIOD 3200000     // (TICKET_DISPENSER / HOPPER: 200 ms in CPU clocks)
#define VBLANK_CYCLES 9600        // (set_vblank_time(600 us): VIDEO_UPDATE_AFTER_VBLANK draws at its end)
#define SND_CAP 2048

// K055555 registers (k055555.h)
enum { K55_PRIINP_0 = 7, K55_PRIINP_3 = 10, K55_PRIINP_6 = 13, K55_PRIINP_7 = 14, K55_INPUT_ENABLES = 45 };
#define K55_INP_SUB2 0x40
#define K55_INP_SUB3 0x80

static uint8_t *s_rom, *s_sprrom;
static uint32_t s_rom_size, s_sprrom_size;
static k053250_t s_lvc;
static k054539_t *s_k539;
static int s_port_in0, s_port_in1, s_port_dsw1, s_port_dsw2, s_port_special, s_port_helm;
static char s_nv_path[512];
static int32_t *s_snd_l, *s_snd_r;   // (the frame's samples)
static int s_snd_n;
static int s_in_exec;   // (inside m68k_execute: the CPU's time from m68k_cycles_run)

typedef struct { uint8_t status, power; int64_t due; } ticket_t;   // (ticket_dispenser_device; due -1: no timer)

static struct {
	uint8_t int_enable, int_status, sound_intck;
	uint16_t control;
	ticket_t tickets, hopper;
	uint8_t lvc_dmairq_on;
	int64_t lvc_due;           // (the K053250's DMA end in CPU cycles, -1: none)
	int64_t cycles_done, snd_done;   // (the CPU's cycles since reset; the K054539's samples rendered since reset)
	int64_t cyc_end;   // (the frame's line ends in absolute cycles: a run's overshoot comes off the next line)
	uint32_t frame;
	uint8_t state_end;
} p;

// ---- the time ----
static inline int64_t now_cycles(void) { return p.cycles_done + (s_in_exec ? m68k_cycles_run() : 0); }

// ---- the interrupts (update_interrupts) ----
static void update_interrupts(void)
{
	m68k_bus_set_line(2, (p.int_status & 2) != 0);   // (INT 1)
	m68k_bus_set_line(4, (p.int_status & 1) != 0);
	m68k_bus_set_line(5, (p.int_status & 4) != 0);
}

// ---- the K054539, rendered up to the CPU's time (its timer the sound IRQ) ----
static void k054539_timer(void *user, int state)   // (k054539_nmi_gen: on the rising edge)
{
	(void)user;
	if (!p.sound_intck && state && (p.int_enable & 1)) {
		p.int_status |= 1;
		update_interrupts();
	}
	p.sound_intck = (uint8_t)state;
}

static void snd_sync(void)
{
	const int64_t target = now_cycles() * SND_RATE / MAIN_CLOCK;
	int n = (int)(target - p.snd_done);
	if (n <= 0)
		return;
	if (s_snd_n + n > SND_CAP)
		n = SND_CAP - s_snd_n;
	if (n > 0)
		k054539_render(s_k539, s_snd_l + s_snd_n, s_snd_r + s_snd_n, n);
	s_snd_n += n > 0 ? n : 0;
	p.snd_done = target;
}

// ---- the ticket dispenser and the hopper (ticket_dispenser_device) ----
static void ticket_motor(ticket_t *t, int state, int hopper)
{
	if (state && !t->power) {
		t->due = now_cycles() + TICKET_PERIOD;
		t->power = 1;
		t->status = 0;
	} else if (!state && t->power) {
		if (!hopper || !t->status)
			t->due = -1;
		t->power = 0;
	}
}
static void ticket_tick(ticket_t *t, int hopper)   // (update_output_state)
{
	if (t->due < 0 || p.cycles_done < t->due)
		return;
	if (t->power) {
		t->status ^= 1;
		t->due += TICKET_PERIOD;
	} else {
		if (hopper)
			t->status ^= 1;
		t->due = -1;
	}
}

// ---- the K053250's DMA IRQ (k053250ps_device::vblank_w, dmairq_r) ----
static void lvc_update(void)
{
	if (p.lvc_due >= 0 && now_cycles() >= p.lvc_due) {
		p.lvc_due = -1;
		p.lvc_dmairq_on = 1;
	}
}

// ---- the K053252 CCU (as mystwarr.c: the screen timing it programs) ----
static void ccu_res_change(void)
{
	gx_ccu_t *c = &gx.ccu;
	const int vis_h = c->vc - c->vfp - c->vbp - c->vsw;
	if (c->hc && c->vc && c->hbp && c->hfp && c->vbp && c->vfp && c->hsw && c->vsw && vis_h > 0 && 16 + vis_h <= c->vc) {
		c->lines = c->vc;
		c->line_clocks = c->hc;
		c->clock = gx.ccu_clock;
		c->vis_y0 = 16;   // (set_offsets(40, 16))
		c->vis_y1 = 16 + vis_h - 1;
	}
}

static void ccu_w(int r, uint8_t data)
{
	gx_ccu_t *c = &gx.ccu;
	c->regs[r & 15] = data;
	switch (r & 15) {
	case 0x00: case 0x01: c->hc = ((c->regs[0] << 8 | c->regs[1]) & 0x3ff) + 1; ccu_res_change(); break;
	case 0x02: case 0x03: c->hfp = (c->regs[2] << 8 | c->regs[3]) & 0x1ff; ccu_res_change(); break;
	case 0x04: case 0x05: c->hbp = (c->regs[4] << 8 | c->regs[5]) & 0x1ff; ccu_res_change(); break;
	case 0x08: case 0x09: c->vc = ((c->regs[8] << 8 | c->regs[9]) & 0x1ff) + 1; ccu_res_change(); break;
	case 0x0a: c->vfp = c->regs[0x0a]; ccu_res_change(); break;
	case 0x0b: c->vbp = c->regs[0x0b] + 1; ccu_res_change(); break;
	case 0x0c: c->vsw = ((c->regs[0x0c] & 0xf0) >> 4) + 1; c->hsw = (c->regs[0x0c] & 0x0f) + 1; ccu_res_change(); break;
	}
}

static uint8_t ccu_r(int r)
{
	r &= 15;
	if (r == 0x0e || r == 0x0f) {   // (VCT read-back)
		const int v = gx.line - gx.ccu.vc;
		return (uint8_t)(r == 0x0e ? (v >> 8) & 1 : v & 0xff);
	}
	return gx.ccu.regs[r];
}

// ---- the video callbacks and the screen update ----
static uint8_t s_vs55555[0x80];   // (the K055555 at the capture)
static const int s_layer_colorbase[4] = { 0, 2, 4, 6 };   // (video_start: "These come from the 055555")

static void tile_cb(int layer, int *code, int *color, int *flip, int *category)
{
	(void)code;
	(void)flip;
	(void)category;
	*color = (s_layer_colorbase[layer & 3] << 4) + (*color >> 2);
}

static void sprite_cb(int *code, int *color, int *primask)
{
	(void)code;
	*color &= 0x001f;
	*primask = 0;   // (sprites over everything)
}

static void capture(void) { memcpy(s_vs55555, gx.k55555, sizeof(s_vs55555)); }

static void draw(void)   // (screen_update)
{
	static const int pris[4] = { K55_PRIINP_0, K55_PRIINP_3, K55_PRIINP_6, K55_PRIINP_7 };
	int layers[4], layerpri[4];
	for (int i = 0; i < 4; i++) {
		layers[i] = i;
		layerpri[i] = s_vs55555[pris[i]];
	}
	for (int a = 0; a < 3; a++)   // (konami_sortlayers4: swapped when pri[a] <= pri[b])
		for (int b = a + 1; b < 4; b++)
			if (layerpri[a] <= layerpri[b]) {
				int t = layerpri[a]; layerpri[a] = layerpri[b]; layerpri[b] = t;
				t = layers[a]; layers[a] = layers[b]; layers[b] = t;
			}
	gx_pre_fill();   // (black: the K054338 is not on the bus)
	const int input_enables = s_vs55555[K55_INPUT_ENABLES];
	if (input_enables & K55_INP_SUB3)
		gx_pre_lvc(0x20, 2);
	for (int i = 0; i < 4; i++)
		if (input_enables & (1 << layers[i]))   // (K55_INP_VRAM_A << layer)
			gx_pre_tilemap(layers[i], 1 << i);
	if (input_enables & K55_INP_SUB2)
		gx_pre_sprites();
}

// ---- the ROM readbacks ----
static uint16_t vrom_r(uint32_t offset)   // (K056832_rom_r, k056832_device::piratesh_rom_r)
{
	const k056832_t *k = &gx.k56832;
	const uint32_t addr = 0x2000u * (uint32_t)k->cur_gfx_banks + ((p.control & 2) ? 0x1000 : 0) + offset;
	return (uint16_t)((addr + 1 < k->rom_size ? k->rom[addr + 1] : 0) | (addr < k->rom_size ? k->rom[addr] : 0) << 8);
}

static uint16_t sprite_rom_r(int offset)   // (k055673_ps_rom_word_r)
{
	const uint8_t *r = gx.k55673.kx46_regs;
	const uint32_t romofs = (uint32_t)r[6] << 16 | (uint32_t)r[7] << 8 | r[4];
	const uint32_t fin = romofs * 2 + (uint32_t)((offset & 4) >> 1) * 2 + (uint32_t)(offset & 1);
	return (uint16_t)((fin + 2 < s_sprrom_size ? s_sprrom[fin + 2] : 0) | (fin < s_sprrom_size ? s_sprrom[fin] : 0) << 8);
}

// ---- the main CPU's bus ----
static uint16_t main_r16(uint32_t a)
{
	a &= 0xffffff;
	if (a >= 0x400000 && a < 0x400010) {
		switch (a & 0xf) {
		case 0x0: return (uint16_t)rbx_port_read(s_port_in0);
		case 0x2: {   // (the ticket's and the hopper's lines active low, the helm's quadrature)
			const uint32_t dx = rbx_port_read(s_port_helm) & 0xff;
			const uint32_t xa = ((dx + 1) & 7) <= 3, xb = (dx & 7) <= 3;
			uint32_t v = rbx_port_read(s_port_in1) & ~0x1e00u;
			v |= p.tickets.status ? 0 : 0x200;
			v |= p.hopper.status ? 0 : 0x400;
			return (uint16_t)(v | (xb << 1 | xa) << 11);
		}
		case 0x4: return (uint16_t)rbx_port_read(s_port_dsw1);
		case 0x6: return (uint16_t)rbx_port_read(s_port_dsw2);
		case 0x8: {   // (SPECIAL: the K053250's dmairq_r, the battery's alarms clear)
			lvc_update();
			uint32_t v = rbx_port_read(s_port_special) & ~0x0d00u;
			return (uint16_t)(v | (p.lvc_dmairq_on ? 0 : 0x100) | 0x0c00);
		}
		}
		return 0;
	}
	if (a >= 0x100000 && a < 0x100020)   // (the CCU: umask 00ff)
		return ccu_r((int)((a - 0x100000) >> 1));
	if (a >= 0x290000 && a < 0x290010)
		return sprite_rom_r((int)((a - 0x290000) >> 1));
	if (a >= 0x2a0000 && a < 0x2a1000)
		return k055673_ram_r(&gx.k55673, (int)((a - 0x2a0000) >> 1));
	if (a >= 0x2b0000 && a < 0x2b0010)
		return k053250_reg_r(&s_lvc, (int)((a - 0x2b0000) >> 1));
	if (a >= 0x500000 && a < 0x510000)
		return vrom_r((a - 0x500000) >> 1);
	if (a >= 0x580000 && a < 0x582000)
		return k053250_rom_r(&s_lvc, (int)((a - 0x580000) >> 1));
	if (a >= 0x600000 && a < 0x600500) {   // (the K054539: umask ff00)
		snd_sync();
		return (uint16_t)(k054539_read(s_k539, (a - 0x600000) >> 1) << 8);
	}
	if (a >= 0x680000 && a < 0x682000)
		return k056832_ram_word_r(&gx.k56832, (int)((a - 0x680000) >> 1));
	if (a >= 0x700000 && a < 0x704000)
		return k053250_ram_r(&s_lvc, (int)((a - 0x700000) >> 1));
	return 0;
}
static uint8_t main_r8(uint32_t a)
{
	const uint16_t w = main_r16(a & ~1u);
	return (uint8_t)((a & 1) ? w : w >> 8);
}

static void main_w16m(uint32_t a, uint16_t v, uint16_t mask)
{
	a &= 0xffffff;
	if (a >= 0x100000 && a < 0x100020) {
		if (mask & 0x00ff)
			ccu_w((int)((a - 0x100000) >> 1), (uint8_t)v);
	} else if (a >= 0x180000 && a < 0x180040)
		k056832_word_w(&gx.k56832, (int)((a - 0x180000) >> 1), v, mask);
	else if (a >= 0x280000 && a < 0x280008) {   // (k053246_w: a byte register on each lane)
		if (mask & 0xff00) k055673_k053246_w(&gx.k55673, (int)(a - 0x280000), (uint8_t)(v >> 8));
		if (mask & 0x00ff) k055673_k053246_w(&gx.k55673, (int)(a - 0x280000) + 1, (uint8_t)v);
	} else if (a >= 0x290010 && a < 0x290020)
		k055673_reg_word_w(&gx.k55673, (int)((a - 0x290010) >> 1), v, mask);
	else if (a >= 0x2a0000 && a < 0x2a1000)
		k055673_ram_w(&gx.k55673, (int)((a - 0x2a0000) >> 1), v, mask);
	else if (a >= 0x2b0000 && a < 0x2b0010)
		k053250_reg_w(&s_lvc, (int)((a - 0x2b0000) >> 1), v, mask, (int)p.frame);
	else if (a >= 0x300000 && a < 0x300100)   // (K055555_word_w)
		gx.k55555[(a - 0x300000) >> 1] = (uint8_t)(mask == 0x00ff ? v : v >> 8);
	else if (a >= 0x400000 && a < 0x400018) {
		switch (a & 0x1f) {
		case 0x10:   // (control2_w: the interrupts' enables, 0 clears)
			p.int_enable = (uint8_t)((v >> 11) & 7);
			p.int_status &= p.int_enable;
			update_interrupts();
			break;
		case 0x14:   // (control3_w: the 056832's ROM bank, the ticket dispenser, the hopper)
			ticket_motor(&p.tickets, (v & 0x0010) != 0, 0);
			ticket_motor(&p.hopper, (v & 0x0020) != 0, 1);
			p.control = v;
			break;
		}
	} else if (a >= 0x600000 && a < 0x600500) {
		if (mask & 0xff00) {
			snd_sync();
			k054539_write(s_k539, (a - 0x600000) >> 1, (uint8_t)(v >> 8));
		}
	} else if (a >= 0x680000 && a < 0x682000)
		k056832_ram_word_w(&gx.k56832, (int)((a - 0x680000) >> 1), v, mask);
	else if (a >= 0x700000 && a < 0x704000)
		k053250_ram_w(&s_lvc, (int)((a - 0x700000) >> 1), v, mask);
}
static void main_w16(uint32_t a, uint16_t v) { main_w16m(a, v, 0xffff); }
static void main_w8(uint32_t a, uint8_t v)   // (the 68000 drives a byte on both lanes)
{
	main_w16m(a & ~1u, (uint16_t)(v << 8 | v), (a & 1) ? 0x00ff : 0xff00);
}

// ---- init / frame ----
static void ps_exit(void);
static void ps_reset(void);

static int ps_init(const rbx_game *g)
{
	uint32_t pcm_size, tile_size, lvc_size;
	s_rom = rbx_region("maincpu", &s_rom_size);
	const uint8_t *pcm = rbx_region("k054539", &pcm_size);
	const uint8_t *tiles = rbx_region("k056832", &tile_size);
	const uint8_t *lvc = rbx_region("k053250", &lvc_size);
	s_sprrom = rbx_region("k055673", &s_sprrom_size);
	if (!s_rom || !pcm || !tiles || !lvc || !s_sprrom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	memset(&gx, 0, sizeof(gx));
	memset(&p, 0, sizeof(p));
	memset(s_vs55555, 0, sizeof(s_vs55555));
	s_snd_n = 0;
	s_in_exec = 0;
	gx.pal_entries = 2048;
	gx.pal_bgrx = 1;
	gx.tilecb = GX_TILECB_PRE;
	gx.mixmode = GX_MIXMODE_PRE;
	gx.pre_rgb = 1;
	gx.pre_bands = 4;   // (the drawing in four bands: gx_render_help)
	gx.pre_tilecb = tile_cb;
	gx.pre_sprcb = sprite_cb;
	gx.pre_capture = capture;
	gx.pre_draw = draw;
	gx.pre_screen_w = 512;
	k056832_init(&gx.k56832, tiles, tile_size, K056832_BPP_4PS, 1, 0);
	k055673_init(&gx.k55673, s_sprrom, s_sprrom_size, K055673_LAYOUT_PS, -60, 24);
	if (k053250_init(&s_lvc, lvc, lvc_size, -16, 0)) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	k053250_set_ps(&s_lvc);
	gx.k53250 = &s_lvc;
	gx_video_set_area(40, VIS_W);
	// the screen before the CCU sets it: set_raw(6 MHz, 384, ..., 264, ...) with set_size(64*8, 32*8): 256 lines in the
	// raw screen's frame (59.19 Hz, as the CCU's 8 MHz x 512 x 264), the vblank from line 240
	gx.ccu_clock = MAIN_CLOCK / 2;   // (K053252: XTAL(32'000'000) / 4)
	gx.ccu.lines = 256;
	gx.ccu.line_clocks = 396;   // (384 x 264 / 256)
	gx.ccu.clock = 6000000;
	gx.ccu.vis_y0 = 16;
	gx.ccu.vis_y1 = 239;
	m68k_init();
	m68k_bus_swap16(s_rom, s_rom_size);
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_bus_reset_map();
	m68k_bus_map(0x000000, 0x07ffff, s_rom, s_rom_size < 0x80000 ? s_rom_size : 0x80000, 1, 0);
	m68k_bus_map(0x080000, 0x087fff, gx.workram, 0x8000, 1, 1);   // (the NVRAM and the work RAM)
	m68k_bus_map(0x380000, 0x381fff, gx.palram, 0x2000, 1, 1);
	m68k_bus.read8 = main_r8;
	m68k_bus.read16 = main_r16;
	m68k_bus.write8 = main_w8;
	m68k_bus.write16 = main_w16;
	s_k539 = (k054539_t *)calloc(1, sizeof(*s_k539));
	s_snd_l = (int32_t *)calloc(SND_CAP, sizeof(int32_t));
	s_snd_r = (int32_t *)calloc(SND_CAP, sizeof(int32_t));
	if (!s_k539 || !s_snd_l || !s_snd_r) {
		rbx_fail("%s: out of memory", g->set);
		ps_exit();
		return -1;
	}
	k054539_init(s_k539, pcm, pcm_size);
	s_k539->timer_cb = k054539_timer;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw1 = rbx_port_find("DSW1");
	s_port_dsw2 = rbx_port_find("DSW2");
	s_port_special = rbx_port_find("SPECIAL");
	s_port_helm = rbx_port_find("HELM");
	if (rbx_audio_setup_stereo(SND_RATE) || rbx_video_setup(VIS_W, VIS_H, 0x10000) || gx_video_init()) {
		rbx_fail("%s: out of memory", g->set);
		ps_exit();
		return -1;
	}
	for (int i = 0; i < 0x10000; i++) {   // (the bitmap: RGB 565)
		const int r = (i >> 11) & 31, gg = (i >> 5) & 63, b = i & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (gg << 2 | gg >> 4) << 8 | (b << 3 | b >> 2));
	}
	for (int l = 0; l < 4; l++)   // (video_start: no layer offsets, the GX's set_layer_offs under #if 0)
		k056832_set_layer_offs(&gx.k56832, l, 0, 0);
	s_nv_path[0] = 0;
	{   // (the NVRAM, kept between runs; DEFAULT_ALL_0)
		extern const char *rbx_nvram_dir(void);
		const char *dir = rbx_nvram_dir();
		if (dir) {
			snprintf(s_nv_path, sizeof(s_nv_path), "%s%s.nv", dir, g->set);
			FILE *f = fopen(s_nv_path, "rb");
			if (f) {
				if (fread(gx.workram, 1, NVRAM_SIZE, f) != NVRAM_SIZE)
					memset(gx.workram, 0, NVRAM_SIZE);
				fclose(f);
			}
		}
	}
	ps_reset();
	return 0;
}

static void ps_exit(void)
{
	if (s_nv_path[0]) {
		FILE *f = fopen(s_nv_path, "wb");
		if (f) {
			fwrite(gx.workram, 1, NVRAM_SIZE, f);
			fclose(f);
		}
		s_nv_path[0] = 0;
	}
	gx_video_exit();
	k053250_exit(&s_lvc);
	free(s_k539);
	free(s_snd_l);
	free(s_snd_r);
	s_k539 = NULL;
	s_snd_l = s_snd_r = NULL;
	gx.k53250 = NULL;
}

static void ps_reset(void)
{
	memset(gx.workram + NVRAM_SIZE, 0, 0x4000);   // (the work RAM; the NVRAM kept)
	k053250_reset(&s_lvc);
	p.int_enable = p.int_status = p.sound_intck = 0;
	p.control = 0;
	memset(&p.tickets, 0, sizeof(p.tickets));
	memset(&p.hopper, 0, sizeof(p.hopper));
	p.tickets.due = p.hopper.due = -1;
	p.lvc_dmairq_on = 0;
	p.lvc_due = -1;
	p.cycles_done = p.snd_done = 0;
	p.cyc_end = 0;
	p.frame = 0;
	s_snd_n = 0;
	k054539_reset(s_k539);
	m68k_bus_irq_reset();
	m68k_pulse_reset();
}

// the CPU up to the cycle target, stopping at the K054539's timer (its IRQ on time) and at the screen's update
static void run_to(int64_t target, int64_t capture_at, int *captured)
{
	while (p.cycles_done < target) {
		int64_t stop = target;
		if (!*captured && capture_at > p.cycles_done && capture_at < stop)
			stop = capture_at;
		const int due = k054539_timer_due(s_k539);
		if (due >= 0) {   // (the sample the timer toggles at, in CPU cycles)
			const int64_t c = ((p.snd_done + due) * MAIN_CLOCK + SND_RATE - 1) / SND_RATE;
			if (c > p.cycles_done && c < stop)
				stop = c;
		}
		s_in_exec = 1;
		p.cycles_done += m68k_execute((int)(stop - p.cycles_done));
		s_in_exec = 0;
		snd_sync();
		if (!*captured && p.cycles_done >= capture_at) {
			*captured = 1;
			gx_video_capture();
		}
	}
}

static void ps_frame(void)
{
	const gx_ccu_t *c = &gx.ccu;
	const int lines = c->lines;
	rbx_audio.frame_mhz = (uint32_t)((uint64_t)c->clock * 1000 / ((uint64_t)c->line_clocks * (uint64_t)lines));
	const uint64_t line_cyc_num = (uint64_t)MAIN_CLOCK * (uint64_t)c->line_clocks;
	const int64_t capture_at = p.cyc_end + VBLANK_CYCLES;   // (the frame starts at the vblank)
	int captured = 0;
	for (int line = 0; line < lines; line++) {
		gx.line = (line + c->vis_y1 + 1) % lines;   // (the frame from the vblank start)
		if (gx.line == 240) {   // (interrupt: IRQ2 CCUINT1, the K053250's vblank)
			lvc_update();
			if (p.lvc_dmairq_on)
				p.lvc_dmairq_on = 0;
			p.lvc_due = p.cycles_done + LVC_DMA_CYCLES;
			if (p.int_enable & 2) {
				p.int_status |= 2;
				update_interrupts();
			}
		}
		if (gx.line == 0 && (p.int_enable & 4)) {   // (IRQ5 CCUINT2)
			p.int_status |= 4;
			update_interrupts();
		}
		ticket_tick(&p.tickets, 0);
		ticket_tick(&p.hopper, 1);
		gx.cyc_frac += line_cyc_num;
		const int64_t cyc = (int64_t)(gx.cyc_frac / c->clock);
		gx.cyc_frac -= (uint64_t)cyc * c->clock;
		p.cyc_end += cyc;
		run_to(p.cyc_end, capture_at, &captured);
	}
	if (!captured)
		gx_video_capture();
	for (int i = 0; i < s_snd_n; i++)   // (the speaker's routes at 0.2)
		rbx_audio_put_stereo(s_snd_l[i] / 5, s_snd_r[i] / 5);
	memset(s_snd_l, 0, sizeof(int32_t) * (size_t)s_snd_n);   // (k054539_render adds to them)
	memset(s_snd_r, 0, sizeof(int32_t) * (size_t)s_snd_n);
	s_snd_n = 0;
	p.frame++;
	gx.frame = p.frame;
}

static int ps_state(void *ctx, int load)
{
	uint8_t cpu[1024];
	int rc = 0;
	if ((uint32_t)m68k_context_size() > sizeof(cpu))
		return -1;
	if (!load)
		m68k_get_context(cpu);
	rc |= rbx_state_io(ctx, "ps_cpu", cpu, (uint32_t)m68k_context_size());
	rc |= rbx_state_io(ctx, "ps_bus", &m68k_bus.irq_pending, sizeof(uint32_t) * 2);
	rc |= rbx_state_io(ctx, "gx", &gx, (uint32_t)offsetof(gx_t, state_end));
	rc |= k056832_state(&gx.k56832, ctx, load);
	rc |= k055673_state(&gx.k55673, ctx, load);
	rc |= k053250_state(&s_lvc, ctx, load);
	rc |= rbx_state_io(ctx, "ps", &p, (uint32_t)offsetof(__typeof__(p), state_end));
	rc |= k054539_state(s_k539, ctx, load, "ps_k539_");
	if (!rc && load) {
		m68k_set_context(cpu);
		s_snd_n = 0;
	}
	return rc ? -1 : 0;
}

static int ps_save(void *ctx) { return ps_state(ctx, 0); }
static int ps_load(void *ctx) { return ps_state(ctx, 1); }
static int ps_supported(const char *machine) { return !strcmp(machine, "piratesh"); }

const rbx_driver rbx_drv_piratesh = { "Konami Pirate Ship", ps_init, ps_exit, ps_reset, ps_frame, ps_save, ps_load,
                                      ps_supported, gx_render, gx_render_help };
