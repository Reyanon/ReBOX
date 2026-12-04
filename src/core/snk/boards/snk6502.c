/*  SNK 6502 hardware: Sasuke vs. Commander, Satan of Saturn / Zarzon, Vanguard, Fantasy, Pioneer Balloon, Nibbler.
    Ported from MAME src/mame/snk/snk6502.cpp, snk6502_v.cpp (BSD-3-Clause, copyright-holders: Nicola Salmoria, Dan
    Boris); the sound in snk6502_a.c.
    A 6502 (11.289 MHz / 8, Sasuke and Satan of Saturn / 16) with an IRQ at each vblank (held until taken; Satan of
    Saturn's maskable) and the coins on its NMI; two 32x32 tilemaps of 8x8 2bpp tiles: the background from ROM
    (scrollable, its pen 0 a selectable background colour), the foreground from the character RAM the CPU writes.
    Vanguard / Fantasy / Pioneer Balloon read through a wait state above 0x3fff (RDY: one clock per read).
    The MC6845 only times the screen (MAME's set_raw from its values): its registers are latched, not used.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/m6502/m6502.h"
#include "snk6502_a.h"

#include <stdlib.h>
#include <string.h>

// the screen as the MC6845 sets it (MAME reconfigures it from the registers the games write: 45 x 8 dots, 32 x 8 +
// 6 lines, from the CRTC clock 11.289 MHz / 16 = 705562 Hz: 8 x that is the dot clock)
#define PIXCLK (705562 * 8)
#define HTOTAL 360
#define LINES 262
#define VBSTART 224
#define FRAME_MHZ 59844          // (PIXCLK / (360 * 262), 59.8436 Hz)

enum { M_SASUKE, M_SATANSAT, M_VANGUARD, M_FANTASY, M_NIBBLER, M_PBALLOON };

static int s_machine;
static uint32_t s_clock;
static uint8_t *s_rom, *s_prom;
static uint32_t s_rom_size, s_prom_size;
static uint8_t *s_gfx;           // the ROM tiles decoded: 64 bytes (pens 0-3) per tile
static int s_gfx_count;
static m6502_t s_cpu;
static int s_port_in0, s_port_in1, s_port_dsw, s_port_in2;

// state (saved)
static uint8_t s_ram[0x400], s_vram2[0x400], s_vram[0x400], s_cram[0x400], s_charram[0x1000];
static uint8_t s_charbank, s_backcolor, s_flip, s_irq_mask, s_scrollx, s_scrolly, s_coins, s_crtc_addr;
static uint8_t s_crtc[32];
static int64_t s_target;         // CPU clocks of the current line's end
static uint64_t s_frac;
static int64_t s_tick;           // the custom chip's stream updates done
static uint32_t s_frame;

// the decoded character RAM (from s_charram)
static uint8_t s_chdec[256 * 64];

// the frame snapshot for render
static struct {
	uint8_t vram[0x400], vram2[0x400], cram[0x400];
	uint8_t ch[256 * 64];
	uint8_t charbank, backcolor, flip, scrollx, scrolly;
} s_snap;

static int is_sat(void) { return s_machine == M_SASUKE || s_machine == M_SATANSAT; }

// ---- character RAM: charlayout_memory (sasuke: swapcharlayout), the planes 0x800 apart ----
static void charram_decode(int offs)
{
	const int ch = (offs & 0x7ff) >> 3, row = offs & 7;
	const uint8_t lo = s_charram[ch * 8 + row], hi = s_charram[0x800 + ch * 8 + row];
	// (planeoffset[0] is the pen's high bit: the first half's, sasuke's the second half's)
	const uint8_t p1 = s_machine == M_SASUKE ? hi : lo, p0 = s_machine == M_SASUKE ? lo : hi;
	uint8_t *d = s_chdec + ch * 64 + row * 8;
	for (int x = 0; x < 8; x++)
		d[x] = (uint8_t)(((p1 >> (7 - x)) & 1) << 1 | ((p0 >> (7 - x)) & 1));
}

// ---- time ----
static int64_t sample_pos(int64_t cycles) { return (int64_t)((uint64_t)cycles * S6_RATE / s_clock); }
static void snd_sync(void) { s6snd_sync(sample_pos(s_cpu.cycles)); }

// ---- inputs ----
static uint8_t port_r(int n)
{
	switch (n) {
	case 0: return (uint8_t)rbx_port_read(s_port_in0);
	case 1:
		if (is_sat())   // music0 playing
			rbx_port_custom(s_port_in1, 0x80, s6snd_music0_playing() ? 0x80 : 0);
		return (uint8_t)rbx_port_read(s_port_in1);
	case 2: return (uint8_t)rbx_port_read(s_port_dsw);
	default:
		if (is_sat()) {   // sasuke_count_r: a binary counter at twice the CPU clock, from the time of this access; the
			// phase (-3) matched to MAME 0.260 (its attotime ticks of the access fall below the whole count)
			const uint32_t cnt = (uint32_t)((s_cpu.cycles - 1) * 2 - 3) & 0xf;
			rbx_port_custom(s_port_in2, 0xf0, cnt << 4);
		} else if (s_machine == M_VANGUARD)
			rbx_port_custom(s_port_in2, 0x10, s6snd_music0_playing() ? 0x10 : 0);
		return (uint8_t)rbx_port_read(s_port_in2);
	}
}

// the coins on the NMI (coin_inserted: newval ? CLEAR : ASSERT, at the frame's input update)
static void coins(void)
{
	const uint8_t mask = is_sat() ? 0x01 : 0x03;
	const uint8_t v = (uint8_t)(rbx_port_read(s_port_in2) & mask);
	for (int b = 0; b < 2; b++)
		if (((v ^ s_coins) >> b) & 1)
			m6502_set_nmi(&s_cpu, (v >> b) & 1 ? 0 : 1);
	s_coins = v;
}

// ---- video registers ----
static void flipscreen_w(uint8_t data)   // vanguard / fantasy: background colour, character bank, flip
{
	s_backcolor = data & 7;
	s_charbank = (uint8_t)((~data & 0x08) >> 3);
	s_flip = (data & 0x80) ? 1 : 0;
}

// ---- bus ----
static void io_w(uint16_t a, uint8_t v);

static uint8_t main_r(void *ctx, uint16_t a)
{
	(void)ctx;
	switch (s_machine) {
	case M_SASUKE:
	case M_SATANSAT:
		if (a >= 0x4000 && a < (s_machine == M_SASUKE ? 0x9000 : 0xa000))
			return s_rom[a];
		if (a >= 0xf800)
			return s_rom[a];
		if (a >= 0xb004 && a <= 0xb007)
			return port_r(a - 0xb004);
		return 0;
	case M_VANGUARD:
		if (a >= 0x4000) {   // highmem_r: one wait state
			s_cpu.cycles++;
			if (a < 0xc000 || a >= 0xf000)
				return s_rom[a];
			return 0;
		}
		if (a >= 0x3104 && a <= 0x3107)
			return port_r(a - 0x3104);
		return 0;
	case M_PBALLOON:
		if (a >= 0x4000) {
			s_cpu.cycles++;
			if (a < 0xa000 || a >= 0xf000)
				return s_rom[a];
			if (a >= 0xb104 && a <= 0xb107)
				return port_r(a - 0xb104);
			return 0;
		}
		if (a >= 0x3000)
			return s_rom[a];
		return 0;
	default:   // fantasy, nibbler
		if (a >= 0x4000) {
			s_cpu.cycles++;
			if (a < 0xc000 || a >= 0xf000)
				return s_rom[a];
			return 0;
		}
		if (a >= 0x3000)
			return s_rom[a];
		if (a >= 0x2104 && a <= 0x2107)
			return port_r(a - 0x2104);
		return 0;
	}
}

static void main_w(void *ctx, uint16_t a, uint8_t v)
{
	(void)ctx;
	if (a >= 0x1000 && a < 0x2000) {
		const int o = a - 0x1000;
		if (s_charram[o] != v) {
			s_charram[o] = v;
			charram_decode(o);
		}
		return;
	}
	io_w(a, v);
}

static void crtc_w(int reg, uint8_t v)
{
	if (!reg)
		s_crtc_addr = v & 31;
	else
		s_crtc[s_crtc_addr] = v;
}

static void io_w(uint16_t a, uint8_t v)
{
	switch (s_machine) {
	case M_SASUKE:
	case M_SATANSAT:
		if (a == 0x3000 || a == 0x3001) crtc_w(a & 1, v);
		else if (a == 0xb000 || a == 0xb001) { snd_sync(); s6snd_sound_w(a & 1, v); }
		else if (a == 0xb002) {   // satansat_b002_w: flip, the IRQ enable
			s_flip = v & 1;
			s_irq_mask = v & 2;
		} else if (a == 0xb003)   // satansat_backcolor_w
			s_backcolor = v & 3;
		break;
	case M_VANGUARD:
		if (a == 0x3000 || a == 0x3001) crtc_w(a & 1, v);
		else if (a >= 0x3100 && a <= 0x3102) { snd_sync(); s6snd_sound_w(a - 0x3100, v); }
		else if (a == 0x3103) flipscreen_w(v);
		else if (a == 0x3200) s_scrollx = v;
		else if (a == 0x3300) s_scrolly = v;
		else if (a == 0x3400) { snd_sync(); s6snd_speech_w(v); }
		break;
	case M_PBALLOON:
		if (a == 0xb000 || a == 0xb001) crtc_w(a & 1, v);
		else if (a >= 0xb100 && a <= 0xb102) { snd_sync(); s6snd_sound_w(a - 0xb100, v); }
		else if (a == 0xb103) { snd_sync(); s6snd_sound_w(3, v); flipscreen_w(v); }
		else if (a == 0xb200) s_scrollx = v;
		else if (a == 0xb300) s_scrolly = v;
		break;
	default:   // fantasy, nibbler
		if (a == 0x2000 || a == 0x2001) crtc_w(a & 1, v);
		else if (a >= 0x2100 && a <= 0x2102) { snd_sync(); s6snd_sound_w(a - 0x2100, v); }
		else if (a == 0x2103) { snd_sync(); s6snd_sound_w(3, v); flipscreen_w(v); }
		else if (a == 0x2200) s_scrollx = v;
		else if (a == 0x2300) s_scrolly = v;
		else if (a == 0x2400) { snd_sync(); s6snd_speech_w(v); }
		break;
	}
}

// ---- video ----
static uint32_t pal_val(int i)
{
	const uint8_t c = (uint32_t)i < s_prom_size ? s_prom[i] : 0;
	const int r = 0x21 * (c & 1) + 0x47 * ((c >> 1) & 1) + 0x97 * ((c >> 2) & 1);
	const int g = 0x21 * ((c >> 3) & 1) + 0x47 * ((c >> 4) & 1) + 0x97 * ((c >> 5) & 1);
	const int b = 0x52 * ((c >> 6) & 1) + 0xad * ((c >> 7) & 1);
	return (uint32_t)(r << 16 | g << 8 | b);
}

static void s6_render(void)
{
	uint32_t *pal = rbx_video.palette;
	const int sat = is_sat();
	if (sat) {   // satansat_palette: 16 + 16 pens, the background's pen 0 the background colour
		for (int i = 0; i < 16; i++)
			pal[i] = pal_val(4 * (i % 4) + i / 4);
		for (int i = 0; i < 16; i++)
			pal[16 + i] = i % 4 == 0 ? pal_val(s_snap.backcolor + 0x10) : pal_val(4 * (i % 4) + i / 4 + 0x10);
	} else {     // snk6502_palette: 32 + 32 pens
		for (int i = 0; i < 32; i++)
			pal[i] = pal_val(i);
		for (int i = 0; i < 32; i++)
			pal[32 + i] = i % 4 == 0 ? pal_val(4 * s_snap.backcolor + 0x20) : pal_val(i + 0x20);
	}
	const int bgbase = sat ? 16 : 32;
	const int dy = s_machine == M_PBALLOON ? -16 : 0;   // (pballoon: set_scrolldy(-16, -16) on both)
	const int flip = s_snap.flip;
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < VBSTART; y++) {
		uint16_t *d = bm + y * pitch;
		// the tilemap row of this line (MAME's flip around the visible area: 256 x 224)
		const int by = (flip ? 223 - y + s_snap.scrolly - dy : y - dy + s_snap.scrolly) & 255;
		const int fy = (flip ? 223 - y - dy : y - dy) & 255;
		for (int x = 0; x < 256; x++) {
			const int bx = (flip ? 255 - x + s_snap.scrollx : x + s_snap.scrollx) & 255;
			const int fx = flip ? 255 - x : x;
			// foreground: the character RAM, pen 0 transparent
			const int fo = (fy >> 3) * 32 + (fx >> 3);
			const uint8_t fp = s_snap.ch[s_snap.vram2[fo] * 64 + (fy & 7) * 8 + (fx & 7)];
			if (fp) {
				const int col = sat ? s_snap.cram[fo] & 3 : s_snap.cram[fo] & 7;
				d[x] = (uint16_t)(col * 4 + fp);
				continue;
			}
			const int bo = (by >> 3) * 32 + (bx >> 3);
			const int code = (s_snap.vram[bo] + (sat ? 0 : 256 * s_snap.charbank)) % s_gfx_count;
			const int col = sat ? (s_snap.cram[bo] & 0x0c) >> 2 : (s_snap.cram[bo] & 0x38) >> 3;
			d[x] = (uint16_t)(bgbase + col * 4 + s_gfx[code * 64 + (by & 7) * 8 + (bx & 7)]);
		}
	}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap.vram, s_vram, sizeof(s_vram));
	memcpy(s_snap.vram2, s_vram2, sizeof(s_vram2));
	memcpy(s_snap.cram, s_cram, sizeof(s_cram));
	memcpy(s_snap.ch, s_chdec, sizeof(s_chdec));
	s_snap.charbank = s_charbank;
	s_snap.backcolor = s_backcolor;
	s_snap.flip = s_flip;
	s_snap.scrollx = s_scrollx;
	s_snap.scrolly = s_scrolly;
	rbx_video_frame_done();
}

// ---- init / frame ----
static void s6_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_vram, 0, sizeof(s_vram));
	memset(s_vram2, 0, sizeof(s_vram2));
	memset(s_cram, 0, sizeof(s_cram));
	memset(s_charram, 0, sizeof(s_charram));
	memset(s_chdec, 0, sizeof(s_chdec));
	memset(s_crtc, 0, sizeof(s_crtc));
	s_charbank = s_backcolor = s_flip = s_irq_mask = s_scrollx = s_scrolly = s_coins = s_crtc_addr = 0;
	m6502_reset(&s_cpu);
	m6502_set_irq(&s_cpu, 0);
	m6502_set_nmi(&s_cpu, 0);
	s_cpu.cycles = 0;
	s_target = 0;
	s_frac = 0;
	s_tick = 0;
	s_frame = 0;
	s6snd_reset();
}

static void s6_exit(void);

static int s6_init(const rbx_game *g)
{
	const char *m = g->machine;
	s_machine = !strcmp(m, "sasuke") ? M_SASUKE : !strcmp(m, "satansat") ? M_SATANSAT :
	            !strcmp(m, "vanguard") ? M_VANGUARD : !strcmp(m, "fantasy") ? M_FANTASY :
	            !strcmp(m, "nibbler") ? M_NIBBLER : M_PBALLOON;
	s_clock = is_sat() ? 11289000u / 16 : 11289000u / 8;   // (MAME's clock: a whole number of Hz)
	uint32_t gsize, ssize;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_prom = rbx_region("proms", &s_prom_size);
	const uint8_t *gfx = rbx_region("gfx1", &gsize);
	const uint8_t *snd = rbx_region_opt("snk6502", &ssize);
	if (!s_rom || s_rom_size < 0x10000 || !s_prom || !gfx || gsize < 0x1000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	// the ROM tiles: charlayout (RGN_FRAC planes, the first half the pen's high bit); sasuke swapcharlayout (256
	// tiles, the high bit from 0x800)
	s_gfx_count = s_machine == M_SASUKE ? 256 : (int)(gsize / 16);
	s_gfx = (uint8_t *)malloc((size_t)s_gfx_count * 64);
	if (!s_gfx || rbx_audio_setup(S6_RATE) || rbx_video_setup(256, VBSTART, is_sat() ? 32 : 64) ||
	    s6snd_init(s_machine == M_SASUKE ? S6_SASUKE : s_machine == M_SATANSAT ? S6_SATANSAT :
	               s_machine == M_VANGUARD ? S6_VANGUARD : s_machine == M_FANTASY ? S6_FANTASY :
	               s_machine == M_NIBBLER ? S6_NIBBLER : S6_PBALLOON, snd, snd ? ssize : 0)) {
		rbx_fail("%s: out of memory", g->set);
		s6_exit();
		return -1;
	}
	const uint32_t half = s_machine == M_SASUKE ? 0x800 : gsize / 2;
	for (int t = 0; t < s_gfx_count; t++)
		for (int row = 0; row < 8; row++) {
			const uint8_t a = gfx[t * 8 + row], b = gfx[half + t * 8 + row];
			const uint8_t p1 = s_machine == M_SASUKE ? b : a, p0 = s_machine == M_SASUKE ? a : b;
			for (int x = 0; x < 8; x++)
				s_gfx[t * 64 + row * 8 + x] = (uint8_t)(((p1 >> (7 - x)) & 1) << 1 | ((p0 >> (7 - x)) & 1));
		}
	m6502_init(&s_cpu, M6502_NMOS);
	s_cpu.read = main_r;
	s_cpu.write = main_w;
	s_cpu.irq_hold = 1;
	for (int p = 0; p < 4; p++) {
		s_cpu.rpage[p] = s_cpu.wpage[p] = s_ram + p * 256;
		s_cpu.rpage[4 + p] = s_cpu.wpage[4 + p] = s_vram2 + p * 256;
		s_cpu.rpage[8 + p] = s_cpu.wpage[8 + p] = s_vram + p * 256;
		s_cpu.rpage[12 + p] = s_cpu.wpage[12 + p] = s_cram + p * 256;
	}
	for (int p = 0x10; p < 0x20; p++)
		s_cpu.rpage[p] = s_charram + (p - 0x10) * 256;
	if (is_sat()) {   // (no wait states: the ROM read directly)
		for (int p = 0x40; p < (s_machine == M_SASUKE ? 0x90 : 0xa0); p++)
			s_cpu.rpage[p] = s_rom + p * 256;
		for (int p = 0xf8; p < 0x100; p++)
			s_cpu.rpage[p] = s_rom + p * 256;
	} else if (s_machine != M_VANGUARD)
		for (int p = 0x30; p < 0x40; p++)
			s_cpu.rpage[p] = s_rom + p * 256;
	s_port_in0 = rbx_port_find("IN0");
	s_port_in1 = rbx_port_find("IN1");
	s_port_dsw = rbx_port_find("DSW");
	s_port_in2 = rbx_port_find("IN2");
	memset(&s_snap, 0, sizeof(s_snap));
	s6_reset();
	return 0;
}

static void s6_exit(void)
{
	free(s_gfx);
	s_gfx = NULL;
	s6snd_exit();
}

// a frame from the vblank start (MAME's screen starts there at time 0: its first vblank a whole frame later)
static void s6_frame(void)
{
	rbx_audio.frame_mhz = FRAME_MHZ;
	if (s_frame) {   // the vblank: the frame's input update (the coins), one IRQ per frame (HOLD_LINE)
		coins();
		if (!is_sat() || s_irq_mask)
			m6502_set_irq(&s_cpu, 1);
	}
	for (int line = 0; line < LINES; line++) {
		s_frac += (uint64_t)s_clock * HTOTAL;
		const uint64_t n = s_frac / PIXCLK;
		s_frac -= n * PIXCLK;
		s_target += (int64_t)n;
		for (;;) {   // the custom chip's 50 Hz stream updates within the line
			const int64_t tick_at = (int64_t)(((uint64_t)(s_tick + 1) * s_clock + 49) / 50);
			if (tick_at > s_target)
				break;
			m6502_run_until(&s_cpu, tick_at);
			s_tick++;
			s6snd_tick();
		}
		m6502_run_until(&s_cpu, s_target);
	}
	vblank_capture();   // (the screen update at the next vblank start, before its IRQ)
	const int64_t pos = sample_pos(s_target);
	s6snd_sync(pos);
	s6snd_output(pos);
	s_frame++;
}

static int s6_state(void *ctx, int load)
{
	uint8_t cpu[M6502_STATE_SIZE];
	if (!load)
		memcpy(cpu, &s_cpu, M6502_STATE_SIZE);
	int64_t t64[3] = { s_target, (int64_t)s_frac, s_tick };
	uint8_t regs[8] = { s_charbank, s_backcolor, s_flip, s_irq_mask, s_scrollx, s_scrolly, s_coins, s_crtc_addr };
	uint32_t fr = s_frame;
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpu", cpu, M6502_STATE_SIZE);
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "vram", s_vram, sizeof(s_vram));
	rc |= rbx_state_io(ctx, "vram2", s_vram2, sizeof(s_vram2));
	rc |= rbx_state_io(ctx, "cram", s_cram, sizeof(s_cram));
	rc |= rbx_state_io(ctx, "charram", s_charram, sizeof(s_charram));
	rc |= rbx_state_io(ctx, "crtc", s_crtc, sizeof(s_crtc));
	rc |= rbx_state_io(ctx, "t64", t64, sizeof(t64));
	rc |= rbx_state_io(ctx, "regs", regs, sizeof(regs));
	rc |= rbx_state_io(ctx, "frame", &fr, sizeof(fr));
	rc |= s6snd_state(ctx, load);
	if (!rc && load) {
		memcpy(&s_cpu, cpu, M6502_STATE_SIZE);
		s_target = t64[0];
		s_frac = (uint64_t)t64[1];
		s_tick = t64[2];
		s_charbank = regs[0];
		s_backcolor = regs[1];
		s_flip = regs[2];
		s_irq_mask = regs[3];
		s_scrollx = regs[4];
		s_scrolly = regs[5];
		s_coins = regs[6];
		s_crtc_addr = regs[7];
		s_frame = fr;
		for (int o = 0; o < 0x800; o++)
			charram_decode(o);
	}
	return rc ? -1 : 0;
}

static int s6_save(void *ctx) { return s6_state(ctx, 0); }
static int s6_load(void *ctx) { return s6_state(ctx, 1); }
static int s6_supported(const char *machine)
{
	return !strcmp(machine, "sasuke") || !strcmp(machine, "satansat") || !strcmp(machine, "vanguard") ||
	       !strcmp(machine, "fantasy") || !strcmp(machine, "nibbler") || !strcmp(machine, "pballoon");
}

const rbx_driver rbx_drv_snk6502 = { "SNK 6502", s6_init, s6_exit, s6_reset, s6_frame, s6_save, s6_load,
                                     s6_supported, s6_render, NULL };
