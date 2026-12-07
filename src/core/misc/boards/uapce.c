/*  United Amusements PC Engine (blazlaz, keith, aliencr, paclandp). Ported from MAME src/mame/pce/uapce.cpp and
    pcecommn.cpp (BSD-3-Clause, copyright-holders: Mariusz Wojcieszek).
    A stock PC Engine: a HuC6280 at 7.16 MHz (its PSG, 0.5 to each side), the HuC6270 / HuC6260 video
    (video/huc6270.c, 32K words of VRAM), the pad on the CPU's K / O ports. The JAMMA interface board: a Z80 at
    1.4 MHz with 2 KB of ROM that counts the coins and the play time, reads the DIP switches a bit at a time and
    drives a latch: D7 the PC Engine's audio relay (the whole sound muted when open), D6 the PC Engine's /RESET,
    D4 the pad's RUN key to START1, D3 a 752 Hz tone (the discrete square wave, right side).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/h6280/h6280.h"
#include "../../cpu/z80/z80.h"
#include "../../sound/c6280.h"
#include "../../video/huc6270.h"

#include <stdlib.h>
#include <string.h>

#define Z80_CLOCK 1400000
#define RATE 48000
#define TONE_HZ 752

static uint8_t *s_rom, *s_zrom;
static uint32_t s_rom_size, s_zrom_size;
static h6280_t s_cpu;
static z80 s_z80;
static c6280_t s_psg;
static uint8_t s_ram[0x2000], s_zram[0x800];
static struct {
	uint64_t mclk, zfrac, afrac;
	uint32_t frame, tone_phase;           // (the tone: its phase in RATE x 2 x 752 steps)
	uint8_t latch, muted, held, joy_sel, joy_data_sel, pad[3];
} u;
static struct {   // the current line's clocks (from u.mclk; not saved, made again when they differ)
	uint64_t mclk, za;
	int64_t q;
	uint32_t zr;
	int r, k;     // (k: the PC Engine's slice of the line)
} s_ln = { ~0ull, 0, 0, 0, 0, 0 };
static void z_run_to(int k);
// (ADR-553) the interface ROM's delay loop (0412-0416, 0430-0437: JP 0430 / LD A,($2000) / BIT 0,A / JP NZ,0415 /
// DEC D / JR NZ,0412): a turn of 57 T-states and 7 R steps reading the coin port, D turns while no coin is in. It
// writes nothing: while the Z80 is in its turns (up to s_zdefer) the line ends do not run it (the latch is the same),
// and whole turns pass at once (D, R, the clocks), the core doing the last turns and the time's end
#define ZL_T 57
#define ZL_R 7
static int s_zloop, s_zdefer_on;
static unsigned long s_zdefer;
static int s_port_joy, s_port_dsw, s_port_coin;
static const int s_honour_reset = 0;   // (the interface's reset of the PC Engine: see latch_w)
static uint16_t (*s_snap)[PCE_VIS_W];
static int32_t *s_out_l, *s_out_r;
static int s_out_cap;
static int s_prof, s_prof2;   // (RBX_UA_PROF, see ua_frame; 2: the slices' CPU and video apart)
static uint64_t s_pt[7];

static void vdc_irq(int state) { h6280_set_irq(&s_cpu, H6280_IRQ1, state); }

// ---- the PC Engine
static uint8_t main_r(void *ctx, uint32_t pa)
{
	(void)ctx;
	if (pa >= 0x1fe000 && pa < 0x1fe400) return pce_vdc_read((int)(pa & 3));
	if (pa >= 0x1fe400 && pa < 0x1fe800) return pce_vce_read((int)(pa & 7));
	return 0xff;
}
static void main_w(void *ctx, uint32_t pa, uint8_t v)
{
	(void)ctx;
	if (pa >= 0x1fe000 && pa < 0x1fe400)
		pce_vdc_write((int)(pa & 3), v);
	else if (pa >= 0x1fe400 && pa < 0x1fe800)
		pce_vce_write((int)(pa & 7), v);
}
static void main_st(void *ctx, int port, uint8_t v) { (void)ctx; pce_vdc_write(port, v); }
static uint8_t joy_read(void)   // (uapce joy_read: the RUN key only when the interface connects it)
{
	if (s_ln.k > 0)   // (the Z80 to where the slices before this one left it: see ua_frame)
		z_run_to(s_ln.k - 1);
	const uint8_t j = (uint8_t)rbx_port_read(s_port_joy);
	return (u.latch >> 4) & 1 ? j : (uint8_t)(j | 0x08);
}
static uint8_t main_port_in(void *ctx)   // pce_joystick_r
{
	(void)ctx;
	uint8_t data = joy_read();
	if (u.joy_data_sel)
		data >>= 4;
	return (uint8_t)((data & 0x0f) | 0x40 | 0x30);   // (PCE_JOY_SIG | CONST_SIG)
}
static void main_port_out(void *ctx, uint8_t data)   // pce_joystick_w
{
	(void)ctx;
	if (!u.joy_data_sel && (data & 1))
		u.joy_sel = (u.joy_sel + 1) & 7;
	u.joy_data_sel = data & 1;
	if (data & 2)
		u.joy_sel = 0;
}
static void psg_w(void *ctx, int offset, uint8_t v) { (void)ctx; c6280_w(&s_psg, offset, v); }

// ---- the JAMMA interface board
static void latch_w(uint8_t data)
{
	const uint8_t diff = data ^ u.latch;
	u.latch = data;
	u.muted = !((data >> 7) & 1);   // (system_mute)
	// D6: uapce.cpp drives the PC Engine's INPUT_LINE_RESET from it, but MAME 0.289 keeps the PC Engine running
	// through the pulse the Z80 gives at power on (frames 4 to 8: its PC each frame and the screens after match
	// only without the reset), so it is followed as MAME runs (s_honour_reset 0)
	if (((diff >> 6) & 1) && s_honour_reset) {
		if (!((data >> 6) & 1))
			u.held = 1;   // (the reset line asserted: the CPU halted)
		else if (u.held) {   // (cleared: the device, its PSG with it, reset)
			u.held = 0;
			h6280_reset(&s_cpu);
			c6280_reset(&s_psg);
		}
	}
}
static uint8_t dsw_r(uint16_t offset)   // jamma_if_read_dsw: the bit of the first address line low
{
	uint8_t v = (uint8_t)rbx_port_read(s_port_dsw);
	int k = 0;
	for (int b = 7; b >= 0; b--)
		if (!((offset >> b) & 1)) {
			k = b;
			break;
		}
	return (uint8_t)((v >> k) & 1);
}
static uint8_t z_read(void *ud, uint16_t a)
{
	(void)ud;
	if (a < 0x0800) return a < s_zrom_size ? s_zrom[a] : 0;
	if (a < 0x1000) return s_zram[a & 0x7ff];
	if (a >= 0x1800 && a < 0x2000) return dsw_r((uint16_t)(a - 0x1800));
	if (a >= 0x2000 && a < 0x2800) return (uint8_t)rbx_port_read(s_port_coin);
	if (a >= 0x2800 && a < 0x3000) return u.latch & 0x08;
	return 0;
}
static void z_write(void *ud, uint16_t a, uint8_t v)
{
	(void)ud;
	if (a >= 0x0800 && a < 0x1000)
		s_zram[a & 0x7ff] = v;
	else if (a >= 0x1000 && a < 0x1800)
		latch_w(v);
}
static uint8_t z_in(z80 *z, uint8_t p) { (void)z; (void)p; return 0; }
static void z_out(z80 *z, uint8_t p, uint8_t v) { (void)z; (void)p; (void)v; }

static int zloop_found(void)
{
	static const uint8_t a[] = { 0xc3, 0x30, 0x04, 0x15, 0x20, 0xfa }, b[] = { 0x3a, 0x00, 0x20, 0xcb, 0x47, 0xc2, 0x15, 0x04 };
	return s_zrom_size >= 0x438 && !memcmp(s_zrom + 0x412, a, sizeof(a)) && !memcmp(s_zrom + 0x430, b, sizeof(b));
}

static void z_setup(void)
{
	s_z80.read_byte = z_read;
	s_z80.write_byte = z_write;
	s_z80.port_in = z_in;
	s_z80.port_out = z_out;
	s_z80.userdata = NULL;
	// (the ROM's and the RAM's reads straight from them, as z_read gives them; the rest through z_read)
	static const uint8_t *map[256];
	memset(map, 0, sizeof(map));
	for (uint32_t p = 0; p < 8; p++)
		if ((p + 1) * 0x100 <= s_zrom_size)
			map[p] = s_zrom + p * 0x100;
	for (uint32_t p = 8; p < 16; p++)
		map[p] = s_zram + (p - 8) * 0x100;
	s_z80.read_map = map;
}

// ---- machine
static void ua_render(void)
{
	pce_video_palette(rbx_video.palette);
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch;
	for (int y = 0; y < PCE_VIS_H; y++)
		memcpy(bm + y * pitch, s_snap[y], PCE_VIS_W * 2);
}

static void ua_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_zram, 0, sizeof(s_zram));
	memset(&u, 0, sizeof(u));   // (machine_reset: the latch 0, the mute and the reset line as they were: none)
	pce_video_reset();
	h6280_set_irq(&s_cpu, H6280_IRQ1, 0);
	h6280_reset(&s_cpu);
	c6280_reset(&s_psg);
	z80_init(&s_z80);
	z_setup();
	s_zdefer_on = 0;
}

static void ua_exit(void);

static int ua_init(const rbx_game *g)
{
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_zrom = rbx_region("sub", &s_zrom_size);
	if (!s_rom || s_rom_size < 0xa0000 || !s_zrom) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	s_out_cap = RATE / 50 + 256;
	s_snap = (uint16_t(*)[PCE_VIS_W])calloc(PCE_VIS_H, sizeof(*s_snap));
	s_out_l = (int32_t *)calloc((size_t)s_out_cap, sizeof(int32_t));
	s_out_r = (int32_t *)calloc((size_t)s_out_cap, sizeof(int32_t));
	if (!s_snap || !s_out_l || !s_out_r || pce_video_init(0x8000, vdc_irq) || rbx_audio_setup_stereo(RATE) ||
	    rbx_video_setup(PCE_VIS_W, PCE_VIS_H, 1024)) {   // (set_vram_size(0x10000): 32K words)
		rbx_fail("%s: out of memory", g->set);
		ua_exit();
		return -1;
	}
	h6280_init(&s_cpu);
	s_cpu.read = main_r;
	s_cpu.write = main_w;
	s_cpu.st_write = main_st;
	s_cpu.port_in = main_port_in;
	s_cpu.port_out = main_port_out;
	s_cpu.psg_write = psg_w;
	s_cpu.poll_carry = 1;   // (its RAM only it writes)
	for (int p = 0; p < 0x50; p++)   // 000000-09ffff the HuCard
		s_cpu.rpage[p] = s_rom + p * 0x2000;
	for (int p = 0xf8; p < 0xfc; p++)   // 1f0000-1f1fff the RAM, mirrored to 1f7fff
		s_cpu.rpage[p] = s_cpu.wpage[p] = s_ram;
	c6280_init(&s_psg, PCE_MASTER / 3);
	s_port_joy = rbx_port_find("JOY");
	s_port_dsw = rbx_port_find("DSW");
	s_port_coin = rbx_port_find("COIN");
	s_zloop = zloop_found();
	s_prof = getenv("RBX_UA_PROF") && atoi(getenv("RBX_UA_PROF"));
	s_prof2 = s_prof && atoi(getenv("RBX_UA_PROF")) >= 2;
	memset(s_pt, 0, sizeof(s_pt));
	ua_reset();
	return 0;
}

static void ua_exit(void)
{
	pce_video_exit();
	free(s_snap);
	s_snap = NULL;
	free(s_out_l);
	free(s_out_r);
	s_out_l = s_out_r = NULL;
}

static const int s_segs[6] = { 341, 682, 1023, PCE_HSYNC_START, PCE_HSYNC_START + 30, PCE_WPF };

static void run_main(int64_t c)
{
	if (u.held)
		s_cpu.cycles = c > s_cpu.cycles ? c : s_cpu.cycles;   // (halted by the reset line)
	else
		h6280_run_until(&s_cpu, c);
}

// the Z80 in the delay loop's turns, no coin in: the T-states to the next turn's head (0412) and D there (*dh), or -1
// when the turn it is in falls through (D counted down to 0) or it is not in the turns
static int zl_to_head(int *dh)
{
	int t;
	switch (s_z80.pc) {
	case 0x0412: *dh = s_z80.d; return 0;
	case 0x0430: t = 47; break;   // (JP 0430 done: LD A,($2000) 13, BIT 0,A 8, JP NZ 10, DEC D 4, JR NZ 12)
	case 0x0433: t = 34; break;
	case 0x0435: t = 26; break;
	case 0x0415: t = 16; break;
	case 0x0416:   // (D counted down: the JR taken unless 0)
		*dh = s_z80.d;
		return s_z80.d ? 12 : -1;
	default: return -1;
	}
	*dh = s_z80.d - 1;   // (D counted down in this turn yet)
	return *dh > 0 ? t : -1;
}

// the Z80 to end; in the delay loop (ADR-553) to its next turn, its whole turns but the last two at once (the core
// doing at least its last two turns' time, so all a turn sets is made again; D at least 2: the fall through the core's),
// then where it stopped: the time up to which it stays in the turns (the head of its turn with D 1, s_zdefer)
static void z_run(unsigned long end)
{
	int zline = 0, dh;
	const int no_coin = s_zloop && (rbx_port_read(s_port_coin) & 1);
	s_zdefer_on = 0;
	if (no_coin) {
		const int th = zl_to_head(&dh);
		if (th > 0 && (long)(end - s_z80.cyc) > th)
			z80_run_plain(&s_z80, s_z80.cyc + (unsigned long)th, &zline, 0);   // (its instructions end there: the head)
		if (s_z80.pc == 0x0412 && (long)(end - s_z80.cyc) > 0) {
			long k = (long)(end - s_z80.cyc) / ZL_T - 2;
			if (k > (long)s_z80.d - 2)
				k = (long)s_z80.d - 2;
			if (k > 0) {
				s_z80.d = (uint8_t)(s_z80.d - k);
				s_z80.r = (uint8_t)((s_z80.r & 0x80) | ((s_z80.r + ZL_R * k) & 0x7f));
				s_z80.cyc += (unsigned long)(ZL_T * k);
			}
		}
	}
	z80_run_plain(&s_z80, end, &zline, 0);
	if (!no_coin)
		return;
	const int th = zl_to_head(&dh);
	if (th >= 0 && dh >= 2) {
		s_zdefer = s_z80.cyc + (unsigned long)th + (unsigned long)(dh - 1) * ZL_T;
		s_zdefer_on = 1;
	}
}

// the Z80 to the end of slice k of the line (its targets: base * Z80_CLOCK = za * PCE_MASTER + zr, then 32-bit:
// seg * Z80_CLOCK + zr stays under 2^32); not while it is in the delay loop's turns up to there (z_run), but always at
// the frame's end (the state saved there exact)
static int s_zforce;
static void z_run_to(int k)
{
	const unsigned long end = (unsigned long)(s_ln.za + ((uint32_t)s_segs[k] * Z80_CLOCK + s_ln.zr) / PCE_MASTER);
	if (s_zdefer_on && !s_zforce && (long)(end - s_zdefer) <= 0)
		return;
	z_run(end);
}

// (ADR-521) RBX_UA_PROF=1: a line every 60 frames with the frame's parts (us a frame): the PC Engine with its video
// (the slices), the interface's Z80 at the line ends, the PSG and tone, the copy at the end. Clock calls: 4 a line
static void ua_prof_line(uint64_t *t, int k)
{
	const uint64_t now = rbx_clock_us();
	s_pt[k] += now - *t;
	*t = now;
}

static void ua_frame(void)
{
	rbx_audio.frame_mhz = PCE_FRAME_MHZ;
	int n = 0;
	uint64_t pt = s_prof ? rbx_clock_us() : 0, pf = pt;
	s_zdefer_on = 0;   // (the coin port read again: it may have changed)
	for (int line = 0; line < PCE_LPF; line++) {   // (from the VCE's line 260)
		const uint64_t base = u.mclk;
		if (base != s_ln.mclk) {   // (after a reset or a state load: from the master clock, 64-bit)
			s_ln.q = (int64_t)(base / 3);   // (the CPU clock: the master clock / 3)
			s_ln.r = (int)(base - (uint64_t)s_ln.q * 3);
			const uint64_t zbase = base * Z80_CLOCK;
			s_ln.za = zbase / PCE_MASTER;
			s_ln.zr = (uint32_t)(zbase - s_ln.za * PCE_MASTER);
			s_ln.mclk = base;
		}
		// (MAME's timeslices end at the VCE's events: the PC Engine, then the Z80 to each. The Z80 reaches the PC
		// Engine only through the latch, which the PC Engine reads in main_port_in (the RUN key): it catches the Z80 up
		// to the previous slice's end there, and the rest of the Z80's line runs at the line's end, the same
		// instructions at the same times as slice by slice)
		if (s_prof2)
			for (int k = 0; k < 6; k++) {   // (the same, timed apart: the CPU's runs, then the video's)
				s_ln.k = k;
				uint64_t t0 = rbx_clock_us();
				run_main(s_ln.q + (s_ln.r + s_segs[k]) / 3);
				const uint64_t t1 = rbx_clock_us();
				pce_vce_run(s_segs[k]);
				s_pt[5] += t1 - t0;
				s_pt[6] += rbx_clock_us() - t1;
			}
		else
			for (int k = 0; k < 6; k++) {
				s_ln.k = k;
				run_main(s_ln.q + (s_ln.r + s_segs[k]) / 3);
				pce_vce_run(s_segs[k]);
			}
		if (s_prof)
			ua_prof_line(&pt, 0);
		s_ln.k = 0;
		s_zforce = line == PCE_LPF - 1;
		z_run_to(5);
		s_zforce = 0;
		if (s_prof)
			ua_prof_line(&pt, 1);
		u.mclk = base + PCE_WPF;
		// (the next line's values without a 64-bit division: PCE_WPF is 3 x 455 CPU clocks, and
		// zr + PCE_WPF * Z80_CLOCK stays under 2^32)
		const uint32_t zn = s_ln.zr + (uint32_t)PCE_WPF * Z80_CLOCK, zq = zn / PCE_MASTER;
		s_ln.q += PCE_WPF / 3;
		s_ln.za += zq;
		s_ln.zr = zn - zq * PCE_MASTER;
		s_ln.mclk = u.mclk;
		const int m = rbx_line_cycles(&u.afrac, RATE, PCE_FRAME_MHZ, PCE_LPF);
		if (n + m <= s_out_cap) {
			memset(s_out_l + n, 0, sizeof(int32_t) * (size_t)m);
			memset(s_out_r + n, 0, sizeof(int32_t) * (size_t)m);
			c6280_render_lr(&s_psg, s_out_l + n, s_out_r + n, m, RATE, 128);   // (0.5 to each side)
			for (int i = 0; i < m; i++) {
				// DISCRETE_SQUAREWFIX(752 Hz, amplitude and bias 3.4 V, 50 %) x 100 when D3 is set, else 0
				int32_t t = 0;
				if ((u.latch >> 3) & 1) {
					t = u.tone_phase < (uint32_t)RATE ? 510 : 170;
					u.tone_phase += 2 * TONE_HZ;
					if (u.tone_phase >= 2u * RATE)
						u.tone_phase -= 2u * RATE;
				}
				s_out_r[n + i] += t;
				if (u.muted)
					s_out_l[n + i] = s_out_r[n + i] = 0;
			}
			n += m;
		}
		if (s_prof)
			ua_prof_line(&pt, 2);
	}
	for (int i = 0; i < n; i++)
		rbx_audio_put_stereo(s_out_l[i], s_out_r[i]);
	rbx_video_wait_idle();
	pce_video_copy(s_snap);
	rbx_video_frame_done();
	u.frame++;
	if (s_prof) {
		ua_prof_line(&pt, 3);
		s_pt[4] += pt - pf;
		if (++s_prof > 60) {
			rbx_log("uapce prof: pce+video %.2f, z80 %.2f, psg %.2f, end %.2f, frame %.2f ms", s_pt[0] / 60000.0,
			        s_pt[1] / 60000.0, s_pt[2] / 60000.0, s_pt[3] / 60000.0, s_pt[4] / 60000.0);
			// (a frame's counts: the CPU's instructions, interrupts, block transfer bytes, clocks passed by the wait loop
			// skips (of 119665); the video's tile rows, sprite rows, lines with sprites, slow pixels, VDC writes, DMA words)
			uint32_t st[PCE_ST_N];
			pce_video_stats(st);
			rbx_log("uapce prof: frame %u, cpu %u inst %u irq %u xfer %u skip, video %u tiles %u spr %u sprlines %u slowpx "
			        "%u vdcw %u dma", u.frame, s_cpu.n_insn / 60, s_cpu.n_irq / 60, s_cpu.n_xfer / 60,
			        (uint32_t)(s_cpu.n_skip / 60), st[PCE_ST_TILES] / 60, st[PCE_ST_SPRITES] / 60, st[PCE_ST_SPR_LINES] / 60,
			        st[PCE_ST_SLOW_PX] / 60, st[PCE_ST_VDC_W] / 60, st[PCE_ST_DMA] / 60);
			if (s_prof2)
				rbx_log("uapce prof: slices' cpu %.2f, video %.2f ms (timed apart: 12 clock reads a line more)",
				        s_pt[5] / 60000.0, s_pt[6] / 60000.0);
			s_cpu.n_insn = s_cpu.n_irq = s_cpu.n_xfer = 0;
			s_cpu.n_skip = 0;
			memset(s_pt, 0, sizeof(s_pt));
			s_prof = 1;
		}
	}
}

static int ua_state(void *ctx, int load)
{
	uint8_t cpu[H6280_STATE_SIZE], psg[C6280_STATE_SIZE];
	if (!load) {
		memcpy(cpu, &s_cpu, H6280_STATE_SIZE);
		memcpy(psg, &s_psg, C6280_STATE_SIZE);
	}
	z80 z = s_z80;
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpu", cpu, sizeof(cpu));
	rc |= rbx_state_io(ctx, "psg", psg, sizeof(psg));
	rc |= rbx_state_io(ctx, "z80", &z, sizeof(z));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "zram", s_zram, sizeof(s_zram));
	rc |= pce_video_state(ctx);
	rc |= rbx_state_io(ctx, "uapce", &u, sizeof(u));
	if (!rc && load) {
		memcpy(&s_cpu, cpu, H6280_STATE_SIZE);
		s_cpu.poll_end = -1;
		memcpy(&s_psg, psg, C6280_STATE_SIZE);
		s_z80 = z;
		z_setup();
		s_zdefer_on = 0;
	}
	return rc ? -1 : 0;
}

static int ua_save(void *ctx) { return ua_state(ctx, 0); }
static int ua_load(void *ctx) { return ua_state(ctx, 1); }
static int ua_supported(const char *machine) { return !strcmp(machine, "uapce"); }

const rbx_driver rbx_drv_uapce = { "United Amusements PC Engine", ua_init, ua_exit, ua_reset, ua_frame, ua_save, ua_load,
                                   ua_supported, ua_render, NULL };
