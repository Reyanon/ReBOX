/*  Universal's Mr. Do's Castle hardware (Mr. Do's Castle, Mr. Do! vs. Unicorns, Do! Run Run, Super Pierrot,
    Mr. Do's Wild Ride, Jumping Jack, Kick Rider, Indoor Soccer, American Soccer).
    Ported from MAME 0.289 src/mame/universal/docastle.cpp (BSD-3-Clause, copyright-holders: Brad Oliver,
    Nicola Salmoria) with the parts of src/devices/machine/tms1024.cpp (BSD-3-Clause, copyright-holders: hap) and
    src/devices/video/mc6845.cpp (BSD-3-Clause, copyright-holders: Zsolt Vasvari) it uses.
    A main Z80 and a sub Z80 at 4 MHz talking through one latch: the main CPU's WAIT is asserted when it reads or
    writes the latch and released when the sub CPU touches it (here the sub CPU is run inside the main CPU's access
    until it does). The sub CPU reads the inputs through two TMS1025 multiplexers and drives four SN76489As (whose
    READY holds it); its IRQ comes from the HD6845S (MA6 rising at HSYNC), the main CPU's IRQ is the VSYNC.
    A 32 x 32 tilemap of 8x8 4 bpp tiles (pens 8-15 or 0-7 in front of the sprites), 128 16x16 4 bpp sprites
    (pen 15 masks the sprites behind), a 256-colour PROM. Indoor Soccer: an MSM5205 playing 4 ADPCM clips.
    The third Z80 (the sprite RAM gateway) is left out, as MAME lets the main CPU write the sprite RAM directly.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/sn76496.h"
#include "../../sound/msm5205.h"
#include "../../video/gfxlayout.h"

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define CLOCK 4000000
#define LINES 264
#define LINE_CYC 254                      // 4 MHz / (9.828 MHz / 2 / (312 x 264)): 253.97
#define FRAME_CYC (LINES * LINE_CYC)
#define FPS_MHZ 59651                     // 4 MHz / FRAME_CYC
#define VIS_X0 8
#define VIS_W 240
#define VIS_H 192
#define SN_DIV 42                         // 2 MHz / 42: 47.6 kHz

enum { M_DOCASTLE, M_DORUNRUN, M_IDSOCCER };
static int s_map, s_front_lo;             // s_front_lo: the front layer is pens 0-7 (dorunrun_state), else 8-15
static uint8_t *s_rom, *s_srom, *s_adpcm;
static uint32_t s_rom_size, s_srom_size, s_adpcm_size;
static rbx_gfx s_chr, s_spr;
static uint32_t s_pens[512];
static int s_port[7];                     // the TMS1025 ports 1-7 (-1 = none)
static sn76496_t s_sn[4];
static msm5205_t s_msm;
static z80 s_main, s_sub;
static int32_t s_mix[2048];
static uint8_t *s_prio;

static struct docastle_state {
	uint8_t ram[0x1800], spr[0x200], vram[0x400], cram[0x400], sram[0x800];
	uint8_t crtc[18], crtc_addr;
	uint8_t latch, wait, flip, sel, h, prev_ma6;
	uint8_t adpcm_idle, adpcm_data;
	uint32_t adpcm_pos, adpcm_end, msm_acc;
	int main_irq, sub_irq;
	int session, session_age;             // the latch accesses left in the exchange after the NMI
	int sline;                            // the sub CPU's next line event (from the frame start)
	unsigned long fbase;                  // the frame's first cycle
	uint8_t state_end;
} b;

static struct {
	uint8_t spr[0x200], vram[0x400], cram[0x400], flip;
} *s_snap;

// ---- the HD6845S (only what the board takes from it: MA6 at HSYNC, VSYNC) ----
static int crtc_vchar(void) { return (b.crtc[9] & 0x1f) + 1; }
static int crtc_ma6(int line)
{
	const int row = line / crtc_vchar();
	const int start = (b.crtc[12] & 0x3f) << 8 | b.crtc[13];
	return (((start + row * b.crtc[1] + b.crtc[2]) & 0x3fff) >> 6) & 1;
}
static int crtc_vsync(int line)
{
	const int on = (b.crtc[7] & 0x7f) * crtc_vchar();
	int w = b.crtc[3] >> 4;
	if (!w)
		w = 16;
	return line >= on && line < on + w;
}

// ---- the sub CPU: run to a cycle, with the line events (docastle_tint) ----
static void sub_run_to(unsigned long t)
{
	while ((long)(t - s_sub.cyc) > 0) {
		const unsigned long ev = b.fbase + (unsigned long)b.sline * LINE_CYC;
		if ((long)(ev - s_sub.cyc) <= 0) {
			const int ma6 = crtc_ma6(b.sline % LINES);
			if (ma6 && !b.prev_ma6)
				b.sub_irq = 1;   // (HOLD_LINE)
			b.prev_ma6 = (uint8_t)ma6;
			b.sline++;
			continue;
		}
		z80_run(&s_sub, (long)(ev - t) < 0 ? ev : t, &b.sub_irq, 1);
	}
}

// the main CPU's access to the latch: the sub CPU catches up, then runs until it touches the latch (WAIT).
// In the exchange after the sub CPU's NMI (9 bytes each way, both CPUs in LDIR) the sub CPU only runs here, so it
// takes each byte once (in MAME the CPUs keep in step cycle by cycle)
static void main_wait(void)
{
	if (b.session)
		b.session--;
	else
		sub_run_to(s_main.cyc);
	b.wait = 1;
	const unsigned long limit = s_main.cyc + FRAME_CYC;
	while (b.wait && (long)(limit - s_sub.cyc) > 0)
		sub_run_to(s_sub.cyc + 1);
	b.wait = 0;
	if ((long)(s_sub.cyc - s_main.cyc) > 0)
		s_main.cyc = s_sub.cyc;
}

// ---- the main CPU ----
static uint8_t main_r(void *u, uint16_t a)
{
	(void)u;
	if (a >= 0xa000 && a < 0xa800) {   // (main_from_sub_r)
		main_wait();
		return b.latch;
	}
	switch (s_map) {
	case M_DOCASTLE:
		if (a < 0x8000) return s_rom[a];
		if (a < 0x9800) return b.ram[a - 0x8000];
		break;
	case M_DORUNRUN:
		if (a < 0x2000 || (a >= 0x4000 && a < 0xa000)) return s_rom[a];
		if (a >= 0x2000 && a < 0x3800) return b.ram[a - 0x2000];
		break;
	default:
		if (a < 0x4000 || (a >= 0x6000 && a < 0xa000)) return s_rom[a];
		if (a >= 0x4000 && a < 0x5800) return b.ram[a - 0x4000];
		if (a == 0xc000) return b.adpcm_idle ? 0 : 0x80;   // (adpcm_status_r)
		break;
	}
	const uint16_t v = s_map == M_DORUNRUN ? a : (uint16_t)(a & ~0x0800);
	if (v >= 0xb000 && v < 0xb400) return b.vram[v - 0xb000];
	if (v >= 0xb400 && v < 0xb800) return b.cram[v - 0xb400];
	return 0;
}

static void adpcm_w(uint8_t v)
{
	if ((~v & b.adpcm_data) & 0x80) {
		b.adpcm_idle = 1;
		msm5205_reset_w(&s_msm, 1);
	}
	if ((~v & b.adpcm_data) & 0x40) {
		b.adpcm_pos = (v & 3) * 0x8000u;
		b.adpcm_end = b.adpcm_pos + 0x8000u;
		b.adpcm_idle = 0;
		msm5205_reset_w(&s_msm, 0);
	}
	b.adpcm_data = v;
}

static void adpcm_int(void)
{
	if (b.adpcm_pos >= b.adpcm_end || b.adpcm_pos >= s_adpcm_size * 2) {
		b.adpcm_idle = 1;
		msm5205_reset_w(&s_msm, 1);
	} else {
		const uint8_t d = s_adpcm[b.adpcm_pos / 2];
		msm5205_data_w(&s_msm, (b.adpcm_pos & 1) ? d & 0xf : d >> 4);
		b.adpcm_pos++;
	}
}

static void main_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0xa000 && a < 0xa800) {   // (main_to_sub_w)
		b.latch = v;
		main_wait();
		return;
	}
	uint16_t nmi = 0xe000;
	switch (s_map) {
	case M_DOCASTLE:
		if (a >= 0x8000 && a < 0x9800) { b.ram[a - 0x8000] = v; return; }
		if (a >= 0x9800 && a < 0x9a00) { b.spr[a - 0x9800] = v; return; }
		break;
	case M_DORUNRUN:
		if (a >= 0x2000 && a < 0x3800) { b.ram[a - 0x2000] = v; return; }
		if (a >= 0x3800 && a < 0x3a00) { b.spr[a - 0x3800] = v; return; }
		nmi = 0xb800;
		break;
	default:
		if (a >= 0x4000 && a < 0x5800) { b.ram[a - 0x4000] = v; return; }
		if (a >= 0x5800 && a < 0x5a00) { b.spr[a - 0x5800] = v; return; }
		if (a == 0xc000) { adpcm_w(v); return; }
		break;
	}
	if (a == nmi) {   // (subcpu_nmi_w)
		sub_run_to(s_main.cyc);
		z80_gen_nmi(&s_sub);
		b.session = 18;
		b.session_age = 0;
		return;
	}
	const uint16_t m = s_map == M_DORUNRUN ? a : (uint16_t)(a & ~0x0800);
	if (m >= 0xb000 && m < 0xb400) b.vram[m - 0xb000] = v;
	else if (m >= 0xb400 && m < 0xb800) b.cram[m - 0xb400] = v;
}

static uint8_t no_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0xff; }
static void main_out(z80 *z, uint8_t p, uint8_t v)
{
	(void)z;
	if (p == 0x00)
		b.crtc_addr = v & 0x1f;
	else if (p == 0x02 && b.crtc_addr < 18)
		b.crtc[b.crtc_addr] = v;
}
static void no_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

// ---- the sub CPU ----
static uint8_t inputs_flipscreen_r(uint16_t offset)
{
	if (b.sel) {   // (tms1024 read_h of both: the port selected by the previous access)
		const int p = s_port[b.sel - 1];
		b.h = p >= 0 ? (uint8_t)rbx_port_read(p) : 0;
	}
	const uint8_t d = b.h;
	b.flip = (offset >> 7) & 1;
	b.sel = offset & 7;
	return d;
}

static uint8_t sub_r(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x4000) return a < s_srom_size ? s_srom[a] : 0;
	if (a >= 0x8000 && a < 0x8800) return b.sram[a - 0x8000];
	if ((a & 0xff78) == 0xc000) return inputs_flipscreen_r(a & 0xff);
	const uint16_t l = s_map == M_DORUNRUN ? 0xe000 : 0xa000;
	if (a >= l && a < l + 0x800) {   // (sub_from_main_r)
		b.wait = 0;
		return b.latch;
	}
	return 0;
}

static void sub_w(void *u, uint16_t a, uint8_t v)
{
	(void)u;
	if (a >= 0x8000 && a < 0x8800) { b.sram[a - 0x8000] = v; return; }
	if ((a & 0xff78) == 0xc000) { b.flip = (a >> 7) & 1; return; }   // (flipscreen_w)
	const uint16_t l = s_map == M_DORUNRUN ? 0xe000 : 0xa000, sn = s_map == M_DORUNRUN ? 0xa000 : 0xe000;
	if (a >= l && a < l + 0x800) {   // (sub_to_main_w)
		b.latch = v;
		b.wait = 0;
		return;
	}
	if (a >= sn && a < sn + 0x1000 && !(a & 0x3ff)) {
		sn76496_write(&s_sn[(a >> 10) & 3], v);
		s_sub.cyc += 32;   // (READY low for 32 clocks: the sub CPU's WAIT)
	}
}

// ---- video ----
static void dc_render(void)
{
	memcpy(rbx_video.palette, s_pens, sizeof(s_pens));
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	const uint8_t *vram = s_snap->vram, *cram = s_snap->cram, *spr = s_snap->spr;
	for (int y = 0; y < VIS_H; y++) {   // the tilemap, opaque (scroll y 32)
		const int ty = y + 32;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = x + VIS_X0;
			const int i = (ty >> 3) * 32 + (tx >> 3);
			const uint32_t code = vram[i] + 8u * (cram[i] & 0x20);
			d[x] = (uint16_t)((cram[i] & 0x1f) * 16 + s_chr.pix[rbx_wrap(code, s_chr.count) * 64 + (ty & 7) * 8 + (tx & 7)]);
		}
	}
	memset(s_prio, 1, VIS_W * VIS_H);
	const int big = s_spr.count > 256;
	for (int offs = 0x200 - 4; offs >= 0; offs -= 4) {
		const uint8_t *r = spr + offs;
		uint32_t code = r[3];
		int color, flipx, flipy;
		if (big) {
			color = r[2] & 0x0f;
			flipx = (r[2] & 0x40) != 0;
			flipy = 0;
			if (r[2] & 0x10) code += 0x100;
			if (r[2] & 0x80) code += 0x200;
		} else {
			color = r[2] & 0x1f;
			flipx = (r[2] & 0x40) != 0;
			flipy = (r[2] & 0x80) != 0;
		}
		const int sx = ((r[1] + 8) & 0xff) - 8, sy = r[0] - 32;
		const uint8_t *t = s_spr.pix + rbx_wrap(code, s_spr.count) * 256;
		for (int yy = 0; yy < 16; yy++) {
			const int y = sy + yy;
			if (y < 0 || y >= VIS_H)
				continue;
			const uint8_t *row = t + (flipy ? 15 - yy : yy) * 16;
			for (int xx = 0; xx < 16; xx++) {
				const int x = sx + xx - VIS_X0;
				if (x < 0 || x >= VIS_W)
					continue;
				const uint8_t p = row[flipx ? 15 - xx : xx];
				if (p < 8)
					continue;
				uint8_t *pr = s_prio + y * VIS_W + x;
				if (p != 15 && *pr == 1)   // (transmask 0x80ff, pmask 0; pen 15: transmask 0x7fff, pmask 0x02)
					bm[y * pitch + x] = (uint16_t)(color * 16 + p);
				*pr = 31;
			}
		}
	}
	for (int y = 0; y < VIS_H; y++) {   // the front layer (TILEMAP_DRAW_LAYER0)
		const int ty = y + 32;
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < VIS_W; x++) {
			const int tx = x + VIS_X0;
			const int i = (ty >> 3) * 32 + (tx >> 3);
			const uint32_t code = vram[i] + 8u * (cram[i] & 0x20);
			const uint8_t p = s_chr.pix[rbx_wrap(code, s_chr.count) * 64 + (ty & 7) * 8 + (tx & 7)];
			if ((p < 8) == s_front_lo)
				d[x] = (uint16_t)((cram[i] & 0x1f) * 16 + p);
		}
	}
	if (s_snap->flip)   // the whole picture turned around (x -> 255 - x, y -> 191 - y)
		for (int y = 0; y < VIS_H / 2; y++) {
			uint16_t *p = bm + y * pitch, *q = bm + (VIS_H - 1 - y) * pitch;
			for (int x = 0; x < VIS_W; x++) {
				const uint16_t t = p[x];
				p[x] = q[VIS_W - 1 - x];
				q[VIS_W - 1 - x] = t;
			}
		}
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->spr, b.spr, sizeof(b.spr));
	memcpy(s_snap->vram, b.vram, sizeof(b.vram));
	memcpy(s_snap->cram, b.cram, sizeof(b.cram));
	s_snap->flip = b.flip;
	rbx_video_frame_done();
}

// ---- frame ----
static void dc_frame(void)
{
	rbx_audio.frame_mhz = FPS_MHZ;
	const uint32_t sr = sn76496_rate(&s_sn[0]);
	for (int line = 0; line < LINES; line++) {
		if (line == VIS_H)
			vblank_capture();
		b.main_irq = crtc_vsync(line);
		const unsigned long end = b.fbase + (unsigned long)(line + 1) * LINE_CYC;
		z80_run(&s_main, end, &b.main_irq, 0);
		if (!b.session)
			sub_run_to(end);
		int n = 0;
		for (int i = 0; i < 4; i++)
			n = sn76496_render(&s_sn[i], LINE_CYC, s_mix, 2048);
		if (s_map == M_IDSOCCER)   // (MSM5205 0.40)
			for (int i = 0; i < n; i++) {
				b.msm_acc += s_msm.clock;
				const uint32_t k = b.msm_acc / sr;
				b.msm_acc -= k * sr;
				msm5205_advance(&s_msm, k);
				s_mix[i] += msm5205_output(&s_msm) * 4 / 5;
			}
		for (int i = 0; i < n; i++)
			rbx_audio_put(s_mix[i]);
		memset(s_mix, 0, sizeof(int32_t) * (size_t)n);
	}
	if (b.session && ++b.session_age > 1)
		b.session = 0;
	b.fbase += FRAME_CYC;
	b.sline -= LINES;
}

static void cpu_setup(z80 *m, z80 *s)
{
	m->read_byte = main_r;
	m->write_byte = main_w;
	m->port_in = no_in;
	m->port_out = main_out;
	m->userdata = NULL;
	s->read_byte = sub_r;
	s->write_byte = sub_w;
	s->port_in = no_in;
	s->port_out = no_out;
	s->userdata = NULL;
}

static void dc_reset(void)
{
	rbx_video_wait_idle();
	memset(&b, 0, sizeof(b));
	z80_init(&s_main);
	z80_init(&s_sub);
	cpu_setup(&s_main, &s_sub);
	s_main.int_data = s_sub.int_data = 0xff;
	for (int i = 0; i < 4; i++)
		sn76496_reset(&s_sn[i]);
	msm5205_reset(&s_msm);
	msm5205_reset_w(&s_msm, 1);
	b.adpcm_idle = 1;
}

static int dc_supported(const char *machine)
{
	return !strcmp(machine, "docastle") || !strcmp(machine, "dorunrun") || !strcmp(machine, "idsoccer");
}

static void dc_exit(void)
{
	rbx_video_wait_idle();
	rbx_gfx_free(&s_chr);
	rbx_gfx_free(&s_spr);
	free(s_snap);
	s_snap = NULL;
	free(s_prio);
	s_prio = NULL;
}

static int dc_init(const rbx_game *g)
{
	s_map = !strcmp(g->machine, "dorunrun") ? M_DORUNRUN : !strcmp(g->machine, "idsoccer") ? M_IDSOCCER : M_DOCASTLE;
	s_front_lo = s_map != M_DOCASTLE;
	uint32_t g1s = 0, g2s = 0, ps = 0;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_srom = rbx_region("subcpu", &s_srom_size);
	const uint8_t *g1 = rbx_region("gfx1", &g1s), *g2 = rbx_region("gfx2", &g2s), *prom = rbx_region("proms", &ps);
	s_adpcm = s_map == M_IDSOCCER ? rbx_region("adpcm", &s_adpcm_size) : NULL;
	if (!s_rom || s_rom_size < 0xa000 || !s_srom || !g1 || !g2 || !prom || ps < 0x100 ||
	    (s_map == M_IDSOCCER && !s_adpcm)) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	for (int i = 0; i < 256; i++) {   // (palette: 3 + 3 + 2 bits; pens 0-7 and 8-15 of a colour alike)
		const uint8_t c = prom[i];
		const int r = 0x23 * ((c >> 5) & 1) + 0x4b * ((c >> 6) & 1) + 0x91 * ((c >> 7) & 1);
		const int gg = 0x23 * ((c >> 2) & 1) + 0x4b * ((c >> 3) & 1) + 0x91 * ((c >> 4) & 1);
		const int bb = 0x52 * (c & 1) + 0xad * ((c >> 1) & 1);
		const uint32_t rgb = (uint32_t)(r << 16 | gg << 8 | bb);
		s_pens[((i & 0xf8) << 1) | (i & 7)] = rgb;
		s_pens[((i & 0xf8) << 1) | 8 | (i & 7)] = rgb;
	}
	{   // gfx_8x8x4_packed_msb, gfx_16x16x4_packed_msb
		static const uint32_t pl[4] = { 0, 1, 2, 3 };
		static const uint32_t x8[8] = { 0, 4, 8, 12, 16, 20, 24, 28 }, y8[8] = { 0, 32, 64, 96, 128, 160, 192, 224 };
		static const uint32_t x16[16] = { 0, 4, 8, 12, 16, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60 };
		static const uint32_t y16[16] = { 0, 64, 128, 192, 256, 320, 384, 448, 512, 576, 640, 704, 768, 832, 896, 960 };
		const rbx_gfx_layout l8 = { 8, 8, 4, pl, x8, y8, 256 }, l16 = { 16, 16, 4, pl, x16, y16, 1024 };
		if (rbx_gfx_decode(&s_chr, &l8, g1, g1s) || rbx_gfx_decode(&s_spr, &l16, g2, g2s)) {
			rbx_fail("%s: out of memory", g->set);
			dc_exit();
			return -1;
		}
	}
	static const char *const ports[7] = { "DSW2", "DSW1", "JOYS", "JOYS2", "BUTTONS", NULL, "SYSTEM" };
	for (int i = 0; i < 7; i++)
		s_port[i] = ports[i] && (i != 3 || s_map == M_IDSOCCER) ? rbx_port_find(ports[i]) : -1;
	for (int i = 0; i < 4; i++)   // (0.25 each)
		sn76496_init(&s_sn[i], CLOCK, SN76489A_CONFIG, 64, SN_DIV, 0);
	msm5205_init(&s_msm, 384000, MSM5205_S48_4B, adpcm_int);
	s_snap = calloc(1, sizeof(*s_snap));
	s_prio = malloc(VIS_W * VIS_H);
	if (!s_snap || !s_prio || rbx_audio_setup(sn76496_rate(&s_sn[0])) || rbx_video_setup(VIS_W, VIS_H, 512)) {
		rbx_fail("%s: out of memory", g->set);
		dc_exit();
		return -1;
	}
	dc_reset();
	return 0;
}

static int dc_state(void *ctx, int load)
{
	if (load)
		rbx_video_wait_idle();
	int rc = 0;
	rc |= rbx_state_io(ctx, "docastle", &b, (uint32_t)offsetof(struct docastle_state, state_end));
	for (int i = 0; i < 4; i++) {
		static const char *const n[4] = { "sn0", "sn1", "sn2", "sn3" };
		rc |= rbx_state_io(ctx, n[i], &s_sn[i], sn76496_state_size());
	}
	rc |= rbx_state_io(ctx, "msm", &s_msm, (uint32_t)offsetof(msm5205_t, vck));
	z80 m = s_main, s = s_sub;
	rc |= rbx_state_io(ctx, "main", &m, sizeof(m));
	rc |= rbx_state_io(ctx, "sub", &s, sizeof(s));
	if (!rc && load) {
		cpu_setup(&m, &s);
		s_main = m;
		s_sub = s;
	}
	return rc ? -1 : 0;
}

static int dc_save(void *ctx) { return dc_state(ctx, 0); }
static int dc_load(void *ctx) { return dc_state(ctx, 1); }

const rbx_driver rbx_drv_docastle = { "Universal Mr. Do's Castle", dc_init, dc_exit, dc_reset, dc_frame, dc_save, dc_load,
                                      dc_supported, dc_render, NULL };
