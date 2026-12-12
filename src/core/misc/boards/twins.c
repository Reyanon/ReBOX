/*  Ecogames / Electronic Devices Twins and Buena Vision Spider. Ported from MAME 0.289 src/mame/edevices/twins.cpp
    (BSD-3-Clause, copyright-holders: David Haywood, Angelo Salese) and src/devices/video/ramdac.cpp (BSD-3-Clause,
    copyright-holders: Angelo Salese).
    A V30 at 8 MHz (NMI at vblank) drawing into a 320x204 8bpp bitmap (Spider: two, the upper one over the lower one,
    and a "blitter" copying ROM bytes whose parameters are the addresses of the two bus writes after port 0x18 is
    read); 256 colours through a RAMDAC (twins, twinsa, twinsed2) or a 15-bit palette port (twinsed1, Spider); a
    24C02 EEPROM; an AY-3-8910 at 2 MHz reading the two joysticks.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/nec/nec.h"
#include "../../machine/i2cmem.h"
#include "../../sound/ay8910.h"

#include <stddef.h>
#include <stdlib.h>
#include <string.h>

#define CPU_CLOCK 8000000
#define AY_CLOCK 2000000
#define LINES 312
#define VIS_W 320
#define VIS_H 204
#define FRAME_MHZ 50080          // set_raw(8 MHz, 512, 0, 320, 312, 0, 204)

enum { M_TWINS, M_TWINSED1, M_SPIDER };

static int s_mach;
static uint8_t *s_rom;           // ipl (0x100000, little endian)
static uint32_t s_rom_size;
static nec_t s_cpu;
static ay8910_t s_ay;
static i2cmem_t s_eeprom;
static int s_port_p1, s_port_p2;
static int32_t s_mix[4096];
static int s_mix_n;

static struct tw_state {
	uint8_t ram[0x10000];
	uint8_t bg[0x10000], fg[0x10000];   // (16-bit words, little endian)
	uint16_t pal[0x100];
	uint8_t palram[0x400];              // the RAMDAC's
	uint8_t pal_index, int_index, pal_mask;
	uint16_t paloff, vrambank;
	int32_t spritesinit, spriteswidth, spritesaddr;
	int64_t cpu_end;
	uint64_t cpu_frac, ay_frac;
	int nmi;
	uint8_t state_end;
} *t;

static struct { uint8_t bg[VIS_W * VIS_H], fg[VIS_W * VIS_H]; uint32_t rgb[0x100]; } *s_snap;
static uint32_t s_rgb[0x100];

static uint32_t pal5(unsigned r, unsigned g, unsigned b)
{
	return (r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2);
}
static uint32_t pal6(unsigned r, unsigned g, unsigned b)
{
	return (r << 2 | r >> 4) << 16 | (g << 2 | g >> 4) << 8 | (b << 2 | b >> 4);
}

// ---- program space: every write through access_w (Spider's blitter takes the addresses of two writes) ----
static uint8_t *vram_base(void) { return (t->vrambank & 1) ? t->fg : t->bg; }
static void map_vram(void) { nec_map(&s_cpu, 0x10000, 0x20000, vram_base(), NULL); }

static void vram_rmw(uint32_t offset)
{
	uint8_t *v = vram_base();
	for (int i = 0; i < t->spriteswidth; i++) {
		const uint32_t a = ((uint32_t)t->spritesaddr * 2) & 0xffffe;
		if (s_rom[a + 1])
			v[offset * 2 + 1] = s_rom[a + 1];
		if (s_rom[a])
			v[offset * 2] = s_rom[a];
		t->spritesaddr++;
		offset = (offset + 1) & 0x7fff;
	}
}

static void access_w(uint32_t offset, uint16_t data, uint16_t mask)
{
	if (t->spritesinit == 1) {
		t->spritesinit = 2;
		t->spritesaddr = (int32_t)offset;
		return;
	}
	if (t->spritesinit == 2) {
		t->spriteswidth = (int32_t)(offset & 0xff);
		if (!t->spriteswidth)
			t->spriteswidth = 80;
		t->spritesinit = 0;
		return;
	}
	const uint32_t a = offset * 2;
	uint8_t *p;
	if (a < 0x10000)
		p = t->ram + a;
	else if (a < 0x20000)
		p = vram_base() + (a - 0x10000);
	else {
		if (a < 0x30000)
			vram_rmw((a - 0x20000) >> 1);
		return;
	}
	if (mask & 0x00ff)
		p[0] = (uint8_t)data;
	if (mask & 0xff00)
		p[1] = (uint8_t)(data >> 8);
}
static void cpu_write8(uint32_t a, uint8_t v)
{
	a &= 0xfffff;
	if (a & 1)
		access_w(a >> 1, (uint16_t)(v << 8), 0xff00);
	else
		access_w(a >> 1, v, 0x00ff);
}
static void cpu_write16(uint32_t a, uint16_t v) { access_w((a & 0xfffff) >> 1, v, 0xffff); }
static uint8_t cpu_read8(uint32_t a) { (void)a; return 0; }   // (all mapped)
static uint16_t cpu_read16(uint32_t a) { (void)a; return 0; }

// ---- I/O ----
static void ramdac_inc(void)
{
	if (++t->int_index == 3) {
		t->int_index = 0;
		t->pal_index++;
	}
}
static void ramdac_pal_w(uint8_t v)
{
	const unsigned off = t->pal_index | (unsigned)t->int_index << 8, i = off & 0xff;
	t->palram[off] = v & 0x3f;
	s_rgb[i] = pal6(t->palram[i], t->palram[i | 0x100], t->palram[i | 0x200]);
	ramdac_inc();
}
static uint8_t ramdac_pal_r(void)
{
	const uint8_t v = t->palram[t->pal_index | (unsigned)t->int_index << 8];
	ramdac_inc();
	return v;
}
static uint8_t bitrev5(unsigned v) { return (uint8_t)((v & 1) << 4 | (v & 2) << 2 | (v & 4) | (v & 8) >> 2 | (v & 16) >> 4); }

static void io_w(uint32_t p, uint16_t data, uint16_t mask)
{
	p &= 0xfffe;
	if (s_mach == M_TWINS) {
		if (!(mask & 0x00ff))
			return;
		const uint8_t v = (uint8_t)data;
		switch (p) {
		case 0x00: t->pal_index = v; t->int_index = 0; break;
		case 0x02: t->pal_mask = v; break;
		case 0x04: ramdac_pal_w(v); break;
		case 0x08: ay8910_address_w(&s_ay, v); break;
		case 0x10: ay8910_data_w(&s_ay, v); break;
		case 0x18:
			i2cmem_write_scl(&s_eeprom, (data >> 1) & 1);
			i2cmem_write_sda(&s_eeprom, data & 1);
			break;
		}
		return;
	}
	switch (p) {
	case 0x00:
	case 0x02:
		if (mask & 0x00ff)
			ay8910_write(&s_ay, p >> 1, (uint8_t)data);
		break;
	case 0x04:
		i2cmem_write_scl(&s_eeprom, (data >> 1) & 1);
		i2cmem_write_sda(&s_eeprom, data & 1);
		break;
	case 0x06:
		if (s_mach == M_TWINSED1) {   // twins_pal_w
			uint16_t *e = &t->pal[t->paloff];
			*e = (uint16_t)((*e & ~mask) | (data & mask));
			s_rgb[t->paloff] = pal5(bitrev5(*e & 31), bitrev5((*e >> 5) & 31), bitrev5((*e >> 10) & 31));
			t->paloff = (t->paloff + 1) & 0xff;
		}
		break;
	case 0x08:
		if (s_mach == M_SPIDER) {   // spider_pal_w (the first write is not a colour)
			if (t->paloff) {
				uint16_t *e = &t->pal[t->paloff - 1];
				*e = (uint16_t)((*e & ~mask) | (data & mask));
				s_rgb[t->paloff - 1] = pal5(*e & 31, (*e >> 5) & 31, (*e >> 10) & 31);
			}
			if (++t->paloff == 0x101)
				t->paloff = 0;
		}
		break;
	case 0x0e:
		if (s_mach == M_TWINSED1)
			t->paloff = 0;
		break;
	case 0x10:
		if (s_mach == M_SPIDER) {   // (the video RAM bank)
			t->vrambank = (uint16_t)((t->vrambank & ~mask) | (data & mask));
			map_vram();
		}
		break;
	case 0x1c:
		if (s_mach == M_SPIDER)
			memset(t->fg, 0, sizeof(t->fg));
		break;
	}
}
static uint16_t io_r(uint32_t p)
{
	p &= 0xfffe;
	if (s_mach == M_TWINS) {
		switch (p) {
		case 0x04: return ramdac_pal_r();
		case 0x10: return ay8910_data_r(&s_ay);
		case 0x18: return (uint16_t)i2cmem_read_sda(&s_eeprom);
		}
		return 0;
	}
	switch (p) {
	case 0x02: return ay8910_data_r(&s_ay);
	case 0x04: return (uint16_t)i2cmem_read_sda(&s_eeprom);
	case 0x18:
		if (s_mach == M_SPIDER) {
			t->spritesinit = 1;
			return 0xff;
		}
		break;
	case 0x1e:
		if (s_mach == M_SPIDER)
			return 0xff;
		break;
	}
	return 0;
}
static uint8_t cpu_in8(uint32_t p)
{
	const uint16_t v = io_r(p);
	return (uint8_t)(p & 1 ? v >> 8 : v);
}
static uint16_t cpu_in16(uint32_t p) { return io_r(p); }
static void cpu_out8(uint32_t p, uint8_t v)
{
	if (p & 1)
		io_w(p, (uint16_t)(v << 8), 0xff00);
	else
		io_w(p, v, 0x00ff);
}
static void cpu_out16(uint32_t p, uint16_t v) { io_w(p, v, 0xffff); }

static uint8_t ay_port_a(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_p1); }
static uint8_t ay_port_b(void *u) { (void)u; return (uint8_t)rbx_port_read(s_port_p2); }

// ---- video ----
static void tw_render(void)
{
	memcpy(rbx_video.palette, s_snap->rgb, sizeof(s_snap->rgb));
	for (int y = 0; y < VIS_H; y++) {
		uint16_t *d = rbx_video.bitmap + y * rbx_video.pitch;
		const uint8_t *b = s_snap->bg + y * VIS_W, *f = s_snap->fg + y * VIS_W;
		if (s_mach == M_SPIDER)
			for (int x = 0; x < VIS_W; x++)
				d[x] = f[x] ? f[x] : b[x];
		else
			for (int x = 0; x < VIS_W; x++)
				d[x] = b[x];
	}
}

// ---- init / frame ----
static void cpu_setup(void)
{
	nec_init(&s_cpu, NEC_V30, NULL);
	s_cpu.read8 = cpu_read8;
	s_cpu.read16 = cpu_read16;
	s_cpu.write8 = cpu_write8;
	s_cpu.write16 = cpu_write16;
	s_cpu.in8 = cpu_in8;
	s_cpu.in16 = cpu_in16;
	s_cpu.out8 = cpu_out8;
	s_cpu.out16 = cpu_out16;
	nec_map(&s_cpu, 0x00000, 0x10000, t->ram, NULL);
	nec_map(&s_cpu, 0x20000, 0x100000, s_rom + 0x20000, NULL);
	map_vram();
}

static void tw_reset(void)
{
	rbx_video_wait_idle();
	memset(t, 0, offsetof(struct tw_state, state_end));
	t->pal_mask = 0xff;
	memset(s_rgb, 0, sizeof(s_rgb));
	map_vram();
	nec_reset(&s_cpu);
	ay8910_reset(&s_ay);
	i2cmem_reset(&s_eeprom);
	s_mix_n = 0;
}

static void tw_exit(void)
{
	rbx_video_wait_idle();
	if (t)
		i2cmem_nv_save(&s_eeprom);
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static int tw_supported(const char *machine)
{
	return !strcmp(machine, "twins:twins") || !strcmp(machine, "twins:twinsed2") || !strcmp(machine, "twinsed1") ||
	       !strcmp(machine, "spider");
}

static int tw_init(const rbx_game *g)
{
	uint32_t es = 0;
	s_rom = rbx_region("ipl", &s_rom_size);
	uint8_t *eep = rbx_region_opt("i2cmem", &es);
	if (!s_rom || s_rom_size < 0x100000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_mach = !strcmp(g->machine, "spider") ? M_SPIDER : !strcmp(g->machine, "twinsed1") ? M_TWINSED1 : M_TWINS;
	if (!strcmp(g->machine, "twins:twins")) {   // init_twins
		s_rom[0x3497d] = s_rom[0x3497e] = s_rom[0x34986] = s_rom[0x34987] = 0x90;
	} else if (!strcmp(g->machine, "twins:twinsed2")) {   // init_twinsed2
		s_rom[0x349d3] = s_rom[0x349d4] = s_rom[0x349dc] = s_rom[0x349dd] = 0x90;
	}
	t = calloc(1, sizeof(*t));
	s_snap = calloc(1, sizeof(*s_snap));
	ay8910_init(&s_ay, AY8910_TYPE_AY8910, AY_CLOCK, AY8910_LEGACY_OUTPUT, 256, 4, 0);
	s_ay.port_a_read = ay_port_a;
	s_ay.port_b_read = ay_port_b;
	if (!t || !s_snap || rbx_audio_setup(ay8910_rate(&s_ay)) || rbx_video_setup(VIS_W, VIS_H, 0x100)) {
		rbx_fail("%s: out of memory", g->set);
		tw_exit();
		return -1;
	}
	s_port_p1 = rbx_port_find("P1");
	s_port_p2 = rbx_port_find("P2");
	i2cmem_init(&s_eeprom, 0, 8, 0x100);   // I2C_24C02
	i2cmem_default(&s_eeprom, eep, es);
	i2cmem_nv_load(&s_eeprom, g->set);
	cpu_setup();
	tw_reset();
	return 0;
}

static void tw_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	// as MAME's screen, a frame runs from one vblank (line 204) to the next; the NMI line follows the vblank
	for (int i = 0; i < LINES; i++) {
		if (i == LINES - VIS_H && t->nmi) {   // (line 0: the vblank ends)
			t->nmi = 0;
			nec_set_input(&s_cpu, NEC_LINE_NMI, 0);
		}
		t->cpu_end += rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		nec_run_until(&s_cpu, t->cpu_end);
		const uint32_t ac = (uint32_t)rbx_line_cycles(&t->ay_frac, AY_CLOCK, FRAME_MHZ, LINES);
		s_mix_n += ay8910_render(&s_ay, ac, s_mix + s_mix_n, (int)(sizeof(s_mix) / sizeof(s_mix[0])) - s_mix_n);
	}
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	rbx_video_wait_idle();
	memcpy(s_snap->bg, t->bg, sizeof(s_snap->bg));
	memcpy(s_snap->fg, t->fg, sizeof(s_snap->fg));
	memcpy(s_snap->rgb, s_rgb, sizeof(s_rgb));
	rbx_video_frame_done();
	t->nmi = 1;
	nec_set_input(&s_cpu, NEC_LINE_NMI, 1);
}

static int tw_state(void *ctx, int load)
{
	rbx_video_wait_idle();
	static uint8_t cpu[sizeof(nec_t)];
	if (!load)
		memcpy(cpu, &s_cpu, NEC_STATE_SIZE);
	int rc = 0;
	rc |= rbx_state_io(ctx, "nec", cpu, NEC_STATE_SIZE);
	rc |= rbx_state_io(ctx, "twins", t, (uint32_t)offsetof(struct tw_state, state_end));
	rc |= rbx_state_io(ctx, "rgb", s_rgb, sizeof(s_rgb));
	rc |= rbx_state_io(ctx, "ay", &s_ay, ay8910_state_size());
	rc |= i2cmem_state(&s_eeprom, ctx, "eeprom");
	if (!rc && load) {
		memcpy(&s_cpu, cpu, NEC_STATE_SIZE);
		nec_after_load(&s_cpu);
		map_vram();
	}
	return rc ? -1 : 0;
}
static int tw_save(void *ctx) { return tw_state(ctx, 0); }
static int tw_load(void *ctx) { return tw_state(ctx, 1); }

const rbx_driver rbx_drv_twins = { "Electronic Devices Twins", tw_init, tw_exit, tw_reset, tw_frame, tw_save, tw_load,
                                   tw_supported, tw_render, NULL };
