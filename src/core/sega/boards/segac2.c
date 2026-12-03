/*  Sega System C / C2. Ported from MAME src/mame/sega/segac2.cpp and 315_5296.cpp (BSD-3-Clause, copyright-holders:
    David Haywood, Aaron Giles).
    A 68000 at XL2 / 6 (8.95 MHz); the 315-5313 VDP (video/c2_vdp.c) whose Z80 interrupt line gives the 68000's IRQ 6
    (held until taken) and its HINT IRQ 4; the board's own colour RAM (2048 colours in 4 banks; the 315-5296 I/O chip's
    port H and the EPM5032 protection chip choose the palettes, Ribbit / Twin Squash swizzle the addresses); YM3438 at
    XL2 / 7 (IRQ 2, left channel only), the VDP's SN76489 PSG and, on C2, a uPD7759 at 640 kHz with 128 KB banks.
    The frame: 262 lines of 570 cycles at 59.92 Hz, each visible line drawn as it starts (raster effects kept).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m68k_bus.h"
#include "../../cpu/m68k/m68k.h"
#include "../../sound/rbx_ym.h"
#include "../../sound/sn76496.h"
#include "../../sound/upd7759.h"
#include "../video/c2_vdp.h"
#include "segac2_prot.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define XL2 53693175u
#define CPU_CLOCK (XL2 / 6)
#define YM_CLOCK (XL2 / 7)
#define PSG_CLOCK (XL2 / 15)
#define UPD_CLOCK 640000
#define FRAME_MHZ 59922          // XL2 / 10 / 262 / 342
#define LINES 262
#define VIS_W 320          // (H40; H32 frames are 256 wide)
#define VIS_H 224
#define BLACK 0x1800

#define F_NOPROTW 1    // tfrceacb: the protection chip's writes ignored
#define F_ICHIRJBL 2   // ichirjbl: 0x840108 reads 0x00f5
#define F_DDR_F 4      // tfrceacjpb: the I/O direction override 0x0f
extern void (*rbx_m68k_int_hook)(int level);
extern unsigned int m68k_read_memory_16(unsigned int address);

// ---- configuration ----
static int s_prot, s_flags, s_is_c2, s_sound_banks, s_twinsqua;
static uint8_t *s_rom, *s_upd_rom;
static uint32_t s_rom_size, s_upd_size;
static int s_port[6];   // P1, P2, SERVICE, COINAGE, DSW, WHEEL
static sn76496_t s_psg;
static upd7759_t s_upd;
static int32_t *s_mix;
static int s_mix_n, s_mix_cap;
static uint16_t s_lut[C2VDP_IDX_N];   // a line's VDP indices -> colour (0 .. 0x17ff)
static int s_lut_dirty = 1;

// ---- state ----
static struct {
	uint16_t ram[0x8000];      // 0xe00000 (host words)
	uint16_t palram[0x800];
	uint16_t fb[VIS_H * VIS_W];
	int32_t width;
	int32_t bg_lookup[4], sp_lookup[4];
	int32_t palbank, bg_palbase, sp_palbase, alt_pal, display;
	int32_t prot_write, prot_read;
	uint8_t io_latch[8], io_dir, io_cnt, upd_bank, pad;
	int32_t ym_irq;
	uint32_t frame;
	int32_t dial[2];
	uint64_t cpu_frac, ym_frac, psg_frac;
	uint8_t state_end;
} *t;

static struct {
	uint16_t palram[0x800];
	uint16_t fb[VIS_H * VIS_W];
	int width;
} *s_snap;

// ---- palette (MAME palette_r / palette_w / recompute_palette_tables) ----
static void recompute_palette_tables(void)
{
	s_lut_dirty = 1;
	for (int i = 0; i < 4; i++) {
		const int bgpal = 0x000 + t->bg_palbase * 0x40 + i * 0x10;
		const int sppal = 0x100 + t->sp_palbase * 0x40 + i * 0x10;
		if (!t->alt_pal) {
			t->bg_lookup[i] = 0x200 * t->palbank + bgpal;
			t->sp_lookup[i] = 0x200 * t->palbank + sppal;
		} else {
			t->bg_lookup[i] = 0x200 * t->palbank + ((bgpal << 1) & 0x180) + ((~bgpal >> 2) & 0x40) + (bgpal & 0x30);
			t->sp_lookup[i] = 0x200 * t->palbank + ((~sppal << 2) & 0x100) + ((sppal << 2) & 0x80) + ((~sppal >> 2) & 0x40) +
			                  ((sppal >> 2) & 0x20) + (sppal & 0x10);
		}
	}
}

static void lut_build(void)
{
	uint16_t *raw = s_lut + C2VDP_IDX_RAW;
	for (int v = 0; v < 256; v++) {
		const int c = v & 0x0f, p = (v >> 4) & 3;
		switch (v & 0xc0) {
		case C2VDP_SHADOW: raw[v] = (uint16_t)((c | t->bg_lookup[p]) + 0x800); break;
		case C2VDP_BG: raw[v] = (uint16_t)(c | t->bg_lookup[p]); break;
		case C2VDP_SPRITE: raw[v] = (uint16_t)(c | t->sp_lookup[p]); break;
		default: raw[v] = (uint16_t)((c | t->bg_lookup[p]) + 0x1000); break;
		}
	}
	for (int r = 0; r < 8; r++)   // (priority ranks 3 and 6 are sprites, the rest plane / backdrop pixels)
		for (int c = 0; c < 64; c++)
			s_lut[r * 64 + c] = raw[((r == 3 || r == 6) ? C2VDP_SPRITE : C2VDP_BG) | c];
	s_lut_dirty = 0;
}

static int pal_offset(int offset)
{
	offset &= 0x1ff;
	if (t->alt_pal)
		offset = ((offset << 1) & 0x100) | ((offset << 2) & 0x80) | ((~offset >> 2) & 0x40) | ((offset >> 1) & 0x20) | (offset & 0x1f);
	return offset + t->palbank * 0x200;
}
static uint16_t palette_r(int offset) { return t->palram[pal_offset(offset)]; }
static void palette_w(int offset, uint16_t data, uint16_t mask)
{
	const int o = pal_offset(offset);
	t->palram[o] = (uint16_t)((t->palram[o] & ~mask) | (data & mask));
}

// ---- protection / control ----
static uint8_t prot_r(void) { return (uint8_t)(t->prot_read | 0xf0); }
static void prot_w(uint8_t data)
{
	if (s_flags & F_NOPROTW)
		return;
	const int new_sp = (data >> 2) & 3, new_bg = data & 3;
	const int index = (t->prot_write << 4) | t->prot_read;
	t->prot_write = data & 0x0f;
	t->prot_read = c2prot_funcs[s_prot](index);
	if (new_sp != t->sp_palbase || new_bg != t->bg_palbase) {
		t->sp_palbase = new_sp;
		t->bg_palbase = new_bg;
		recompute_palette_tables();
	}
}
static void control_w(uint8_t data)
{
	data &= 0x0f;
	t->display = ~data & 1;
	if (!(data & 2))
		t->prot_write = t->prot_read = 0;
	t->alt_pal = (~data & 4) >> 2;
	recompute_palette_tables();
}

// ---- the 315-5296 I/O ----
static uint8_t port_in(int port)
{
	const int i = port == 0 ? 0 : port == 1 ? 1 : port == 4 ? 2 : port == 5 ? 3 : port == 6 ? 4 : -1;
	if (port == 2)   // D6: the uPD7759's /BUSY
		return (uint8_t)(0xbf | (s_is_c2 ? (upd7759_busy_r(&s_upd) ? 0x40 : 0) : 0x40));
	if (i < 0 || s_port[i] < 0)
		return 0xff;
	if (s_twinsqua && i < 2)
		return (uint8_t)t->dial[i];
	uint8_t v = (uint8_t)rbx_port_read(s_port[i]);
	if (i == 0 && s_port[5] >= 0) {   // wwmarine read_wheel: bits 6-7
		const uint32_t w = rbx_port_read(s_port[5]) & 3;
		v = (uint8_t)((v & 0x3f) | ((w | ((t->frame & 1) * 3)) & 3) << 6);
	}
	return v;
}
static void port_out(int port, uint8_t data)
{
	if (port != 7)
		return;
	const int nb = data & 3;   // port H: the colour RAM's A9-A10, the uPD7759 sample ROM's A17-A18
	if (nb != t->palbank) {
		t->palbank = nb;
		recompute_palette_tables();
	}
	if (s_sound_banks > 1) {
		t->upd_bank = (uint8_t)((data >> 2) & (s_sound_banks - 1));
		s_upd.rom = s_upd_rom + t->upd_bank * 0x20000;
	}
}
static uint8_t io_r(int offset)
{
	offset &= 0x3f;
	const uint8_t dir = (uint8_t)(t->io_dir & ((s_flags & F_DDR_F) ? 0x0f : 0xff));
	if (offset < 8)
		return ((dir >> offset) & 1) ? t->io_latch[offset] : port_in(offset);
	switch (offset) {
	case 0x8: return 'S';
	case 0x9: return 'E';
	case 0xa: return 'G';
	case 0xb: return 'A';
	case 0xc: case 0xe: return t->io_cnt;
	case 0xd: case 0xf: return t->io_dir;
	}
	return 0xff;
}
static void io_w(int offset, uint8_t data)
{
	offset &= 0x3f;
	if (offset < 8) {
		if ((t->io_dir >> offset) & 1)
			port_out(offset, data);
		t->io_latch[offset] = data;
	} else if (offset == 0xe) {
		if (s_is_c2)   // CNT1: the uPD7759's /RESET
			upd7759_reset_w(&s_upd, (data >> 1) & 1);
		t->io_cnt = data;
	} else if (offset == 0xf) {
		for (int i = 0; i < 8; i++)
			if (((t->io_dir ^ data) >> i) & 1)
				port_out(i, ((data >> i) & 1) ? t->io_latch[i] : 0);
		t->io_dir = data;
	}
}

// ---- interrupts ----
static void update_irq(void)
{
	m68k_set_irq(c2vdp_irq6() ? 6 : c2vdp_irq4() ? 4 : t->ym_irq ? 2 : 0);
}
static void int_taken(int level)   // (the HOLD sources dropped when the 68000 takes them)
{
	c2vdp_ack(level);
	update_irq();
}
static void ym_irq(int state)
{
	t->ym_irq = state;
	update_irq();
}

// ---- the 68000 bus ----
static int s_line_cycles;
// the visible lines drawn on the rbx_aux2 worker while the 68000 runs that line (as mdboot.c): the line queued at its
// start is drawn from the VDP and colour state as they are; the emulation waits for it before touching either (a VDP
// access, a write to the board's I/O / palette / protection, the next line, the vblank's copy, the save state)
static volatile int s_rline = -1;
static int s_rpending;
static void draw_line(int line);
static void render_job(void)
{
	const int l = s_rline;
	if (l >= 0) {
		draw_line(l);
		s_rline = -1;
	}
}
static void render_sync(void)
{
	if (s_rpending) {
		rbx_aux2_sync();
		s_rpending = 0;
	}
}
static void vdp_sync(void) { render_sync(); c2vdp_set_line_cycle(m68k_cycles_run(), s_line_cycles); }

static uint8_t board_r8(uint32_t a)
{
	switch ((a >> 18) & 3) {
	case 0: return (a & 0x200) ? 0xff : prot_r();
	case 1:
		if ((s_flags & F_ICHIRJBL) && (a & 0xfffffe) == 0x840108)
			return 0xf5;
		return (a & 0x100) ? rbx_ym_read(0, (a >> 1) & 3) : io_r((int)((a >> 1) & 0x0f));
	case 2: return 0xff;
	default: return (uint8_t)palette_r((int)((a >> 1) & 0x7ff));
	}
}
static void board_w8(uint32_t a, uint8_t d)
{
	switch ((a >> 18) & 3) {
	case 0:
		if (a & 0x200)
			control_w(d);
		else
			prot_w(d);
		break;
	case 1:
		if (a & 0x100)
			rbx_ym_write(0, (a >> 1) & 3, d);
		else
			io_w((int)((a >> 1) & 0x0f), d);
		break;
	case 2:
		if (!(a & 0x100) && s_is_c2) {   // segac2_upd7759_w: the data, then a start pulse
			upd7759_port_w(&s_upd, d);
			upd7759_start_w(&s_upd, 0);
			upd7759_start_w(&s_upd, 1);
		}   // (0x880100: the counter / timer, nothing to do)
		break;
	default: palette_w((int)((a >> 1) & 0x7ff), d, 0x00ff); break;
	}
}

#define IS_VDP(a) (((a) & 0xe700e0) == 0xc00000)

static uint16_t m_read16(uint32_t a)
{
	a &= 0xfffffe;
	if (IS_VDP(a)) {
		vdp_sync();
		return c2vdp_read(a & 0x1f);
	}
	if (a >= 0x800000 && a < 0xa00000) {
		if (((a >> 18) & 3) == 3)
			return palette_r((int)((a >> 1) & 0x7ff));
		if ((s_flags & F_ICHIRJBL) && a == 0x840108)
			return 0x00f5;
		return (uint16_t)(0xff00 | board_r8(a | 1));
	}
	return 0xffff;
}
static uint8_t m_read8(uint32_t a)
{
	a &= 0xffffff;
	if (IS_VDP(a)) {
		const uint16_t w = m_read16(a);
		return (uint8_t)((a & 1) ? w : w >> 8);
	}
	if (a >= 0x800000 && a < 0xa00000) {
		if (((a >> 18) & 3) == 3) {
			const uint16_t w = palette_r((int)((a >> 1) & 0x7ff));
			return (uint8_t)((a & 1) ? w : w >> 8);
		}
		return (a & 1) ? board_r8(a) : 0xff;
	}
	return 0xff;
}
static void m_write16(uint32_t a, uint16_t d)
{
	a &= 0xfffffe;
	if (IS_VDP(a)) {
		vdp_sync();
		c2vdp_write(a & 0x1f, d);
		return;
	}
	if (a >= 0x800000 && a < 0xa00000) {
		render_sync();
		if (((a >> 18) & 3) == 3)
			palette_w((int)((a >> 1) & 0x7ff), d, 0xffff);
		else
			board_w8(a | 1, (uint8_t)d);
	}
}
static void m_write8(uint32_t a, uint8_t d)
{
	a &= 0xffffff;
	if (IS_VDP(a)) {   // (byte writes reach both halves of the VDP's bus)
		vdp_sync();
		c2vdp_write(a & 0x1f, (uint16_t)(d | d << 8));
		return;
	}
	if (a >= 0x800000 && a < 0xa00000) {
		render_sync();
		if (((a >> 18) & 3) == 3)
			palette_w((int)((a >> 1) & 0x7ff), (uint16_t)(d | d << 8), (a & 1) ? 0x00ff : 0xff00);
		else if (a & 1)
			board_w8(a, d);
	}
}

static uint16_t vdp_dma_read(uint32_t a) { return (uint16_t)m68k_read_memory_16(a & 0xfffffe); }
static void psg_write(uint8_t d) { sn76496_write(&s_psg, d); }

// ---- video ----
static inline uint32_t pal5(int v) { return (uint32_t)((v << 3) | (v >> 2)); }
static void c2_render(void)
{
	uint32_t *pal = rbx_video.palette;
	for (int i = 0; i < 0x800; i++) {   // (normal, shadow at + 0x800, highlight at + 0x1000)
		const int w = s_snap->palram[i];
		const int r = ((w << 1) & 0x1e) | ((w >> 12) & 1), g = ((w >> 3) & 0x1e) | ((w >> 13) & 1), b = ((w >> 7) & 0x1e) | ((w >> 14) & 1);
		pal[i] = pal5(r) << 16 | pal5(g) << 8 | pal5(b);
		pal[i + 0x800] = pal5(r >> 1) << 16 | pal5(g >> 1) << 8 | pal5(b >> 1);
		pal[i + 0x1000] = pal5((r >> 1) | 0x10) << 16 | pal5((g >> 1) | 0x10) << 8 | pal5((b >> 1) | 0x10);
	}
	pal[BLACK] = 0;
	rbx_video.width = s_snap->width;
	for (int y = 0; y < VIS_H; y++)
		memcpy(rbx_video.bitmap + y * rbx_video.pitch, s_snap->fb + y * VIS_W, (size_t)s_snap->width * sizeof(uint16_t));
}

static void draw_line(int line)
{
	uint16_t idx[320];
	uint16_t *d = t->fb + line * VIS_W;
	const int w = c2vdp_width();
	if (!line)
		t->width = w;
	if (!t->display) {
		for (int x = 0; x < w; x++)
			d[x] = BLACK;
		return;
	}
	c2vdp_render_line(line, idx);
	if (s_lut_dirty)
		lut_build();
	for (int x = 0; x < w; x++)
		d[x] = s_lut[idx[x]];
}

static void vblank_capture(void)
{
	render_sync();
	rbx_video_wait_idle();
	memcpy(s_snap->palram, t->palram, sizeof(t->palram));
	memcpy(s_snap->fb, t->fb, sizeof(t->fb));
	s_snap->width = t->width ? t->width : 256;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void c2_reset(void)
{
	render_sync();
	memset(t, 0, offsetof(__typeof__(*t), state_end));
	for (size_t i = 0; i < sizeof(t->ram) / 2; i++)   // (NVRAM DEFAULT_ALL_1: borencha needs the 0xff fill)
		t->ram[i] = 0xffff;
	t->display = 1;
	recompute_palette_tables();
	c2vdp_reset();
	sn76496_reset(&s_psg);
	if (s_is_c2) {
		upd7759_reset(&s_upd);
		s_upd.rom = s_upd_rom;
	}
	rbx_ym_reset(0);
	s_mix_n = 0;
	m68k_bus_irq_reset();
	rbx_m68k_int_hook = int_taken;
	m68k_pulse_reset();
	update_irq();
}

static void c2_exit(void);

static int c2_init(const rbx_game *g)
{
	free(t);
	t = calloc(1, sizeof(*t));
	if (!t) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	char mach[32];
	snprintf(mach, sizeof(mach), "%s", g->machine);
	char *colon = strchr(mach, ':');
	const char *init = colon ? colon + 1 : "";
	if (colon)
		*colon = 0;
	static const char *const prots[] = { "noprot", "columns", "columns2", "tfrceac", "borench", "ribbit", "twinsqua", "puyo", "tantr",
	                                     "tantrkor", "potopoto", "stkclmnj", "stkclmns", "ichirj", "ichir", "ichirk", "puyopuy2", "zunkyou" };
	s_prot = C2PROT_DUMMY;
	for (int i = 0; i < (int)(sizeof(prots) / sizeof(prots[0])); i++)
		if (!strcmp(init, prots[i]))
			s_prot = i;   // (the order of c2prot_funcs)
	s_flags = (!strcmp(init, "tfrceacb") ? F_NOPROTW : 0) | (!strcmp(init, "ichirjbl") ? F_ICHIRJBL : 0) |
	          (!strcmp(mach, "tfrceacjpb") ? F_DDR_F : 0);
	s_is_c2 = strcmp(mach, "segac") != 0;
	s_twinsqua = !strcmp(init, "twinsqua");
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_upd_rom = s_is_c2 ? rbx_region_opt("upd", &s_upd_size) : NULL;
	if (!s_rom || s_rom_size < 0x200000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (s_is_c2 && !s_upd_rom)
		s_is_c2 = 0;
	s_sound_banks = s_upd_rom ? (int)(s_upd_size / 0x20000) : 0;
	m68k_bus_swap16(s_rom, s_rom_size);
	static const C2VdpBus bus = { vdp_dma_read, psg_write };
	s_snap = calloc(1, sizeof(*s_snap));
	if (!s_snap || c2vdp_init(&bus)) {
		rbx_fail("%s: out of memory", g->set);
		c2_exit();
		return -1;
	}
	s_rline = -1;
	s_rpending = 0;
	rbx_aux2_set_job(render_job);
	rbx_aux2_set_spin(100);
	rbx_aux2_set_alone(RBX_AUX2_BY_RENDER);   // (CPU2 on the Vita beside the light render thread: CPU1 has the YM worker)
	rbx_ym_config yc;
	memset(&yc, 0, sizeof(yc));
	yc.type = RBX_YM3438;
	yc.clock = YM_CLOCK;
	yc.gain[0] = 128;   // (0.50, the right channel not connected)
	yc.gain[1] = 0;
	yc.irq = ym_irq;
	if (rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 1)) {
		rbx_fail("%s: out of memory", g->set);
		c2_exit();
		return -1;
	}
	const uint32_t rate = rbx_ym_rate(0);
	sn76496_init(&s_psg, PSG_CLOCK, 0x8000, 0x01, 0x08, 1, 8, 64, 32, 1);   // (SEGAPSG; 0.5 in the VDP x 0.5)
	sn76496_set_sega(&s_psg, 1);
	if (s_is_c2) {
		upd7759_init(&s_upd, s_upd_rom, s_upd_size < 0x20000 ? s_upd_size : 0x20000, UPD_CLOCK, rate);
		if (!strcmp(mach, "ribbit"))
			s_upd.start_delay = 250;
	}
	s_mix_cap = (int)(rate / 50) + 256;
	s_mix = (int32_t *)calloc((size_t)s_mix_cap, sizeof(int32_t));
	if (!s_mix || rbx_audio_setup(rate) || rbx_video_setup(VIS_W, VIS_H, BLACK + 1)) {
		rbx_fail("%s: out of memory", g->set);
		c2_exit();
		return -1;
	}
	static const char *const names[6] = { "P1", "P2", "SERVICE", "COINAGE", "DSW", "WHEEL" };
	for (int i = 0; i < 6; i++)
		s_port[i] = rbx_port_find(names[i]);
	m68k_init();
	m68k_set_cpu_type(M68K_CPU_TYPE_68000);
	m68k_set_mame_timing(1);
	m68k_bus_reset_map();
	m68k_bus_map(0, 0x1fffff, s_rom, 0x200000, 1, 0);
	m68k_bus_map(0xe00000, 0xffffff, t->ram, sizeof(t->ram), 1, 1);
	m68k_bus.read8 = m_read8;
	m68k_bus.read16 = m_read16;
	m68k_bus.write8 = m_write8;
	m68k_bus.write16 = m_write16;
	c2_reset();
	return 0;
}

static void c2_exit(void)
{
	rbx_aux2_set_job(NULL);
	s_rpending = 0;
	s_rline = -1;
	rbx_video_wait_idle();
	m68k_set_mame_timing(0);
	rbx_m68k_int_hook = NULL;
	rbx_ym_exit(0);
	c2vdp_exit();
	free(s_mix);
	s_mix = NULL;
	free(s_snap);
	s_snap = NULL;
	free(t);
	t = NULL;
}

static void c2_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (s_twinsqua)
		for (int p = 0; p < 2; p++)
			t->dial[p] = (t->dial[p] + rbx_dial(p + 1, 8, 1)) & 0xff;
	static int32_t psg[256];
	for (int line = 0; line < LINES; line++) {
		render_sync();
		c2vdp_line_start(line);
		update_irq();
		if (line < VIS_H) {
			s_rline = line;
			s_rpending = 1;
			rbx_aux2_kick();
		}
		if (line == VIS_H)
			vblank_capture();
		s_line_cycles = rbx_line_cycles(&t->cpu_frac, CPU_CLOCK, FRAME_MHZ, LINES);
		m68k_execute(s_line_cycles);
		// the sound: the YM's samples (from the worker), the PSG's and the uPD's at the same rate
		const uint32_t yc = (uint32_t)rbx_line_cycles(&t->ym_frac, YM_CLOCK, FRAME_MHZ, LINES);
		const int n = rbx_ym_advance(0, yc, s_mix + s_mix_n, s_mix_cap - s_mix_n);
		const uint32_t pc = (uint32_t)rbx_line_cycles(&t->psg_frac, PSG_CLOCK, FRAME_MHZ, LINES);
		memset(psg, 0, sizeof(psg));
		const int m = sn76496_render(&s_psg, pc, psg, 256);
		for (int i = 0; i < n; i++)
			s_mix[s_mix_n + i] += m > 0 ? psg[(i * m) / n] : 0;
		if (s_is_c2 && n > 0) {
			int32_t u[256];
			const int k = n < 256 ? n : 256;
			upd7759_render(&s_upd, u, k);
			for (int i = 0; i < k; i++)
				s_mix[s_mix_n + i] += u[i] / 2;   // (0.50)
		}
		s_mix_n += n;
	}
	render_sync();
	rbx_ym_async_take(0, s_mix, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put(s_mix[i]);
	memset(s_mix, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
	t->frame++;
}

static int c2_state(void *ctx, int load)
{
	render_sync();
	int rc = rbx_state_io(ctx, "c2", t, (uint32_t)offsetof(__typeof__(*t), state_end));
	const uint32_t csize = m68k_context_size();
	uint8_t *cpu = (uint8_t *)malloc(csize);
	if (!cpu)
		return -1;
	if (!load)
		m68k_get_context(cpu);
	rc |= rbx_state_io(ctx, "c2_m68k", cpu, csize);
	if (!rc && load)
		m68k_set_context(cpu);
	free(cpu);
	rc |= c2vdp_state(ctx, load);
	rc |= rbx_state_io(ctx, "c2_psg", &s_psg, (uint32_t)sn76496_state_size());
	if (s_is_c2)
		rc |= upd7759_state(&s_upd, ctx, load, "c2_upd");
	rc |= rbx_ym_state(0, ctx, load);
	if (!rc && load) {
		recompute_palette_tables();
		if (s_is_c2)
			s_upd.rom = s_upd_rom + t->upd_bank * 0x20000;
		rbx_m68k_int_hook = int_taken;
		update_irq();
	}
	return rc ? -1 : 0;
}

static int c2_save(void *ctx) { return c2_state(ctx, 0); }
static int c2_load(void *ctx) { return c2_state(ctx, 1); }
static int c2_supported(const char *machine)
{
	static const char *const ok[] = { "segac", "segac2", "tfrceacjpb", "ribbit", "c2m50dass" };   // (not pclub: MAME's not working)
	const size_t n = strcspn(machine, ":");
	for (size_t i = 0; i < sizeof(ok) / sizeof(ok[0]); i++)
		if (strlen(ok[i]) == n && !strncmp(machine, ok[i], n))
			return 1;
	return 0;
}

const rbx_driver rbx_drv_segac2 = { "Sega System C2", c2_init, c2_exit, c2_reset, c2_frame, c2_save, c2_load,
                                    c2_supported, c2_render, NULL };
