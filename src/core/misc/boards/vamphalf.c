/*  Hyperstone E1 boards of misc/vamphalf.cpp: Vamf x1/2, Cool Minigame Collection, Jumping Break, Poosho Poosho, New
    Cross Pang, World Adventure, Solitaire, (Super) Lup Lup Puzzle / Puzzle Bang Bang, Date Quiz Go Go 2, Mission Craft,
    Mr. Dig, Diet Family, Final Godori, Mr. Kicker, Toy Land Adventure, Wivern / Wyvern Wings, Age Of Heroes,
    Boong-Ga Boong-Ga, Yori Jori Kuk Kuk.
    Ported from MAME 0.289 src/mame/misc/vamphalf.cpp (BSD-3-Clause, copyright-holders: Angelo Salese, David Haywood,
    Pierpaolo Prazzoli, Tomasz Slanina) and vamphalf_prot.cpp / vamphalf_prot.h (the FPGA protection devices, BSD-3-Clause,
    copyright-holders: Angelo Salese).
    Main CPU: Hyperstone E1-16T / GMS30C2116 (16-bit bus), E1-32T or E1-32XN (cpu/e132xs) at 50 / 80 MHz. Video: a
    sprite-only chip, 16x16 8bpp tiles, the list in 16-line bands (a block of the VRAM per band), xRGB555 palette.
    Sound: YM2151 + OKI M6295 (some with a banked OKI), or the QS1000 (its 8052 reading a latch on P1, a bank of its
    program ROM over its data space). 93C46 EEPROM (16-bit). MAME's idle speedups (a read of the wait loop's RAM word
    at its pc: spin until the vblank interrupt, or eat 50 cycles) are kept: the speedup's page reads through the
    callbacks.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/e132xs/e132xs.h"
#include "../../cpu/mcs51/mcs51.h"
#include "../../sound/okim6295.h"
#include "../../sound/qs1000.h"
#include "../../sound/rbx_ym.h"
#include "../../machine/eepromser.h"

#include <stdlib.h>
#include <string.h>

enum { VH_PA_MAIN = RBX_PA_DRV, VH_PA_SND, VH_PA_CAPTURE, VH_PA_SPIN, VH_PA_END };
static const char *const s_pa_names[] = { "e1", "sound", "capture", "spin" };

// the machine configurations (vamphalf.cpp machine_config functions)
enum { M_VAMPHALF, M_MISNCRFT, M_COOLMINI, M_MRKICKER, M_SUPLUP, M_JMPBREAK, M_SOLITAIRE, M_NEWXPANG, M_WORLDADV,
       M_MRDIG, M_WYVERNWG, M_FINALGDR, M_MRKICKERA, M_AOH, M_BOONGGAB, M_YORIJORI };
static const char *const s_machines[] = { "vamphalf", "misncrft", "coolmini", "mrkicker", "suplup", "jmpbreak",
                                          "solitaire", "newxpang", "worldadv", "mrdig", "wyvernwg", "finalgdr",
                                          "mrkickera", "aoh", "boonggab", "yorijori" };
enum { SND_YMOKI, SND_QS1000, SND_AOH };

#define QS_CLOCK 24000000
#define MAXSPD 3

static e132xs_t s_cpu;
static eepser_t s_eeprom;
static okim6295_t s_oki[2];
static qs1000_t s_qs;
static uint8_t *s_wram, *s_vram, *s_pal;   // host-order 32-bit words
static uint32_t s_wram_size;
static uint8_t s_iram[0x2000];
static uint8_t *s_rom, *s_gfx, *s_qcpu;
static uint32_t s_rom_size, s_gfx_size, s_qcpu_size, s_gfx_tiles;
static const uint8_t *s_okirom[2];
static uint32_t s_okisize[2];
static uint8_t *s_backup;                  // finalgdr / mrkickera backup RAM (0x80 * 0x100)
static int s_mach, s_snd, s_bus16, s_has_extra_gfx, s_palshift, s_flip_bit, s_vblank_line_irq, s_okibanked;
static int s_jmpflip;                      // the 0xe0000000 flipscreen handler (jmpbreak_flipscreen_w)
static uint32_t s_cpu_clock, s_pix_x2, s_htotal, s_vtotal, s_hbend, s_vis_w, s_vbend, s_vbstart;
static uint32_t s_ym_clock, s_oki_clock[2];
static int s_port_p1p2, s_port_system, s_port_photo;
static struct { uint32_t addr, pc; } s_spd[MAXSPD];
static int s_nspd, s_spd_page;              // the speedup words' 64 KB page (-1: none)
static int s_aoh_spd;
static int s_line;
static int32_t *s_mixl, *s_mixr;
static int s_mix_n, s_mix_cap;

static struct {
	uint32_t flipscreen, spinning, okibank;
	uint32_t latch, latch_pending, qsbank;
	int32_t prot_idx, prot_which;
	uint16_t prot_data[2];
	uint32_t backup_bank;
	// the FPGA protection devices (misncrft / wyvernwg / worldadv)
	uint16_t fp_seed[16];
	uint64_t fp_seed64;
	int32_t fp_idx, fp_read_idx, fp_armed;
	uint8_t fp_retval;
	uint32_t vis_flip;            // the visible area of the next update (handle_flipped_visible_area)
	int64_t ym_busy_until;        // (the YM2151's busy flag: to this main CPU cycle)
	uint64_t cpu_frac, ym_frac, oki_acc[2], qs_frac, aud_frac;
	int32_t oki_hold[2];
} s_st;

// ---- the frames shown (rbx_video_set_depth(2)) ----
#define SNAP_VRAM 0x8800
typedef struct {
	uint16_t vram[SNAP_VRAM / 2];   // big-endian words in order
	uint16_t pal[0x8000];
	uint8_t flip, vis_flip;
} vh_snap;
static vh_snap *s_snap;

// ---- memory helpers ----
static inline uint16_t vram_word(uint32_t i) { return ((const uint16_t *)s_vram)[i ^ 1]; }

// ---- EEPROM ----
static int64_t now(void) { return e132xs_total_cycles(&s_cpu); }
static uint32_t eeprom_r(void) { return (uint32_t)eepser_do_read_93cxx(&s_eeprom, now()); }
static void eeprom_bits(int di, int cs, int clk)
{
	const int64_t t = now();
	eepser_di_write(&s_eeprom, di);
	eepser_cs_write(&s_eeprom, cs, t);
	eepser_clk_write(&s_eeprom, clk, t);
}
static void eeprom_w(uint32_t d) { eeprom_bits(d & 1, (d >> 2) & 1, (d >> 1) & 1); }
static void finalgdr_eeprom_w(uint32_t d) { eeprom_bits((d >> 14) & 1, (d >> 12) & 1, (d >> 13) & 1); }
static void yorijori_eeprom_w(uint32_t d) { eeprom_bits((d >> 12) & 1, (d >> 14) & 1, (d >> 13) & 1); }

static void flipscreen_w(uint32_t d) { s_st.flipscreen = (d & (uint32_t)s_flip_bit) != 0; }

// ---- protection ----
static uint32_t prot_r(uint32_t setvalue)
{
	s_st.prot_idx--;
	return ((s_st.prot_data[s_st.prot_which & 1] >> (s_st.prot_idx & 31)) & 1) ? setvalue : 0;
}
static void wyvernwg_prot_w(uint32_t d)
{
	s_st.prot_which = d & 1;
	s_st.prot_idx = 8;
}
static void finalgdr_prot_w(uint32_t d)
{
	s_st.prot_which = (d == 0x41c6 || d == 0x446b) ? 0 : 1;
	s_st.prot_idx = 8;
}

// misncrft_fpga_prot_device
static const uint8_t s_misn8[][9] = {
	{ 0x80, 0x6b, 0x4b, 0xfb, 0xe3, 0xfb, 0x55, 0xf6, 0xf0 }, { 0xdf, 0x7c, 0x1d, 0xe1, 0x87, 0x01, 0xbe, 0x31, 0xe0 },
	{ 0x57, 0x73, 0x0e, 0x47, 0x67, 0x67, 0x87, 0x58, 0xa0 }, { 0x89, 0x3c, 0x59, 0xea, 0x57, 0x12, 0x7b, 0xd2, 0x00 },
	{ 0xa1, 0xd8, 0x3c, 0x54, 0x54, 0x2f, 0x36, 0xaf, 0x80 }, { 0x5f, 0xd8, 0x98, 0x8e, 0x1f, 0x3f, 0x37, 0xee, 0x20 },
	{ 0xda, 0x03, 0x78, 0x99, 0xcd, 0xe2, 0x1b, 0x77, 0x90 },
};
static const uint8_t s_misn16[][17] = {
	{ 0x4d, 0x4d, 0xfa, 0xbe, 0xa6, 0x5a, 0xa4, 0x86, 0x8e, 0xdc, 0x09, 0x2d, 0x4e, 0xef, 0x56, 0xe1, 0xa0 },
	{ 0xd9, 0xd9, 0x8f, 0x5f, 0x3f, 0xb6, 0xee, 0xc3, 0xf8, 0x4d, 0x0d, 0xea, 0xbe, 0xa6, 0xda, 0x64, 0xc0 },
};
static uint32_t misn_data_r(void)
{
	const int b = (s_st.fp_retval >> ((7 - s_st.fp_idx) & 7)) & 1;   // (MAME: past 7 the shift goes negative)
	s_st.fp_idx++;
	return b ? 0xffff : 0;
}
static void misn_seed_w(int size, uint32_t data)
{
	data &= 0xffff;
	if (data == 0xffff) {
		s_st.fp_idx = 0;
		if (s_st.fp_armed) {
			uint8_t r = 0;
			if (size == 8) {
				for (size_t i = 0; i < sizeof(s_misn8) / sizeof(s_misn8[0]); i++) {
					int j = 0;
					while (j < 8 && s_misn8[i][j] == s_st.fp_seed[j]) j++;
					if (j == 8) { r = s_misn8[i][8]; break; }
				}
			} else {
				for (size_t i = 0; i < sizeof(s_misn16) / sizeof(s_misn16[0]); i++) {
					int j = 0;
					while (j < 16 && s_misn16[i][j] == s_st.fp_seed[j]) j++;
					if (j == 16) { r = s_misn16[i][16]; break; }
				}
			}
			s_st.fp_retval = r;
		}
		memset(s_st.fp_seed, 0, sizeof(s_st.fp_seed));
		s_st.fp_armed = 0;
	} else {
		if (s_st.fp_idx >= 0 && s_st.fp_idx < 16)
			s_st.fp_seed[s_st.fp_idx] = (uint16_t)(data & 0xff);
		s_st.fp_armed = 1;
		s_st.fp_idx++;
	}
}
// wyvernwg_fpga_prot_device
static const uint16_t s_wyv[][17] = {
	{ 0x53dc, 0x2704, 0x5664, 0x0daa, 0x421e, 0x3eac, 0x4d1c, 0x2f5a, 0x20da, 0x2fe4, 0x69ac, 0x161a, 0x261e, 0x525e, 0x6512, 0x7e70, 0x00 },
	{ 0x167e, 0x2781, 0x446a, 0x794a, 0x15fa, 0x59e2, 0x1cfa, 0x3f55, 0x0ff7, 0x0abd, 0x31de, 0x237c, 0x2f1c, 0x7de1, 0x4487, 0x6200, 0x08 },
	{ 0x5920, 0x27fe, 0x3272, 0x64ec, 0x69d6, 0x7518, 0x6cd9, 0x4f4f, 0x7f13, 0x6594, 0x7a12, 0x30dc, 0x381b, 0x2963, 0x23fc, 0x4592, 0x0f },
	{ 0x1bc2, 0x287d, 0x2078, 0x508e, 0x3db4, 0x104d, 0x3cb6, 0x5f49, 0x6e2e, 0x406d, 0x4246, 0x3e3d, 0x4118, 0x54e4, 0x0371, 0x2925, 0x0d },
	{ 0x5e66, 0x28fa, 0x0e7e, 0x3c2e, 0x1190, 0x2b83, 0x0c95, 0x6f43, 0x5d4a, 0x1b44, 0x0a78, 0x4b9d, 0x4a17, 0x0066, 0x62e4, 0x0cb5, 0x0e },
	{ 0x2108, 0x2979, 0x7c84, 0x27d0, 0x656d, 0x46b8, 0x5c72, 0x7f3c, 0x4c69, 0x761d, 0x52ac, 0x58fd, 0x5315, 0x2be9, 0x4259, 0x7047, 0x0e },
	{ 0x63aa, 0x29f6, 0x6a8c, 0x1372, 0x3949, 0x61ec, 0x2c51, 0x0f36, 0x3b85, 0x50f4, 0x1adf, 0x665e, 0x5c14, 0x576b, 0x21cf, 0x53d8, 0x0c },
	{ 0x264e, 0x2a75, 0x5892, 0x7f12, 0x0d25, 0x7d23, 0x7c2e, 0x1f30, 0x2aa0, 0x2bcd, 0x6313, 0x73be, 0x6513, 0x02ed, 0x0142, 0x3768, 0x0a },
	{ 0x68f0, 0x2af2, 0x4698, 0x6ab4, 0x6101, 0x1857, 0x4c0d, 0x2f2a, 0x19bc, 0x06a4, 0x2b47, 0x011f, 0x6e10, 0x2e6e, 0x60b7, 0x1afa, 0x0c },
	{ 0x2b92, 0x2b6f, 0x349e, 0x5656, 0x34df, 0x338d, 0x1beb, 0x3f25, 0x08d9, 0x617d, 0x7379, 0x0e7f, 0x770f, 0x59f0, 0x402a, 0x7e8a, 0x07 },
	{ 0x6e36, 0x2bec, 0x22a6, 0x41f7, 0x08ba, 0x4ec2, 0x6bc8, 0x4f1f, 0x77f7, 0x3c54, 0x3bad, 0x1be1, 0x000d, 0x0573, 0x1fa1, 0x621d, 0x03 },
};
static void wyv_seed_w(uint32_t data)
{
	data &= 0xffff;
	if (data == 0xffff) {
		s_st.fp_idx = 0;
		if (s_st.fp_armed) {
			uint8_t r = 0;
			for (size_t i = 0; i < sizeof(s_wyv) / sizeof(s_wyv[0]); i++) {
				int j = 0;
				while (j < 16 && s_wyv[i][j] == s_st.fp_seed[j]) j++;
				if (j == 16) { r = (uint8_t)s_wyv[i][16]; break; }
			}
			s_st.fp_retval = r;
		}
		memset(s_st.fp_seed, 0, sizeof(s_st.fp_seed));
		s_st.fp_armed = 0;
	} else {
		if (s_st.fp_idx >= 0 && s_st.fp_idx < 16)
			s_st.fp_seed[s_st.fp_idx] = (uint16_t)data;
		s_st.fp_armed = 1;
		s_st.fp_idx++;
	}
}
// worldadv_fpga_prot_device
static uint32_t wadv_data_r(void)
{
	if (!s_st.fp_armed)
		return 0;
	const int b = (s_st.fp_retval >> ((7 - s_st.fp_read_idx) & 7)) & 1;
	if (++s_st.fp_read_idx > 7)
		s_st.fp_armed = 0;
	return b ? 0xffff : 0;
}
static void wadv_seed_w(uint32_t data)
{
	data &= 0xffff;
	if (data == 0xffff) {
		s_st.fp_idx = 0;
		s_st.fp_seed64 = 0;
		return;
	}
	s_st.fp_seed64 = (s_st.fp_seed64 << 1) | (data & 1);
	if (++s_st.fp_idx == 33) {
		s_st.fp_armed = 1;
		s_st.fp_read_idx = 0;
		switch (s_st.fp_seed64) {
		case 0x18c97f6d7ull: s_st.fp_retval = 0xa7; break;
		case 0x0baa9edf7ull: s_st.fp_retval = 0x6d; break;
		case 0x038f839bfull: s_st.fp_retval = 0x20; break;
		case 0x110037f0full: s_st.fp_retval = 0x58; break;
		case 0x10aace5bdull: s_st.fp_retval = 0x55; break;
		case 0x0f8cecc8full: s_st.fp_retval = 0x74; break;
		case 0x19678b311ull: s_st.fp_retval = 0xf5; break;
		default: break;
		}
	}
}

// ---- sound ----
static void oki_bank_w(uint32_t v) { s_st.okibank = v; }
// banked_oki_map: 0x00000-0x1ffff the ROM's start, 0x20000-0x3ffff the bank (entries of 0x20000 from the start)
static uint8_t oki_banked_read(void *user, uint32_t a)
{
	const int chip = (int)(intptr_t)user;
	const uint8_t *rom = s_okirom[chip];
	const uint32_t size = s_okisize[chip];
	uint32_t o = a;
	if (a >= 0x20000) {
		if (size > 0x40000) {
			const uint32_t n = size / 0x20000;
			o = (s_st.okibank % n) * 0x20000 + (a - 0x20000);
		}
	}
	return o < size ? rom[o] : 0;
}

// The QS1000 (its 8052 and voices) runs as a job on the rbx_aux worker from a queue of the emulation's lines and latch
// writes, in their order: the main CPU never reads the sound side, so its samples are the same as made in place. The
// job owns s_qs and s_st.latch / latch_pending / qsbank; the frame's end syncs and outputs its samples
enum { QQ_LINE, QQ_LATCH };
typedef struct { int32_t kind, a, b; } qq_op;
#define QQ_N 2048
#define QQ_OUT 4096
static qq_op s_qq[QQ_N];
static unsigned s_qq_w, s_qq_r;
static int s_qq_lines;
static int32_t s_qq_l[QQ_OUT], s_qq_r_out[QQ_OUT];
static int s_qq_n;

static void qq_job(void)
{
	static int32_t l[256], r[256];
	unsigned rd = s_qq_r;
	const unsigned w = __atomic_load_n(&s_qq_w, __ATOMIC_ACQUIRE);
	for (; rd != w; rd++) {
		const qq_op *o = &s_qq[rd % QQ_N];
		if (o->kind == QQ_LATCH) {
			s_st.latch = (uint32_t)o->a;
			s_st.latch_pending = 1;
			qs1000_set_irq(&s_qs, 1);   // (data_pending_callback)
			continue;
		}
		qs1000_run(&s_qs, o->a);
		const int na = o->b;
		memset(l, 0, (size_t)na * sizeof(int32_t));
		memset(r, 0, (size_t)na * sizeof(int32_t));
		qs1000_render(&s_qs, l, r, na);
		for (int i = 0; i < na && s_qq_n < QQ_OUT; i++, s_qq_n++) {
			s_qq_l[s_qq_n] = l[i] >> 12;
			s_qq_r_out[s_qq_n] = r[i] >> 12;
		}
	}
	__atomic_store_n(&s_qq_r, rd, __ATOMIC_RELEASE);
}

static void qq_put(int kind, int a, int b)
{
	if (s_qq_w - __atomic_load_n(&s_qq_r, __ATOMIC_ACQUIRE) >= QQ_N - 1) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
	qq_op *o = &s_qq[s_qq_w % QQ_N];
	o->kind = kind;
	o->a = a;
	o->b = b;
	__atomic_store_n(&s_qq_w, s_qq_w + 1, __ATOMIC_RELEASE);
}

static void latch_w(uint32_t v)
{
	qq_put(QQ_LATCH, (int)(v & 0xff), 0);
}
static uint8_t qs_p1_in(void *user) { (void)user; return (uint8_t)s_st.latch; }
static void qs_p3_out(void *user, uint8_t data)
{
	(void)user;
	if (!(data & 0x20) && s_st.latch_pending) {   // acknowledge_w
		s_st.latch_pending = 0;
		qs1000_set_irq(&s_qs, 0);
	}
	s_st.qsbank = data & 7;
}
static uint8_t qs_xdata_r(void *user, uint16_t a)
{
	(void)user;   // (16 entries of 0x8000 - 0x100 from the ROM's 0x100)
	const uint32_t o = 0x100 + s_st.qsbank * (0x8000 - 0x100) + (uint32_t)(a - 0x100);
	return o < s_qcpu_size ? s_qcpu[o] : 0;
}

// (ymfm_set_busy_end / ymfm_is_busy against the main CPU's time: the games poll the flag before their writes)
static void ym_busy_end(uint32_t clocks)
{
	s_st.ym_busy_until = now() + (int64_t)((uint64_t)clocks * s_cpu_clock / s_ym_clock);
}
static int ym_is_busy(void) { return now() < s_st.ym_busy_until; }

// ---- main CPU bus ----
static void spd_hit(uint32_t a, int len)
{
	if (s_aoh_spd) {   // aoh_speedup_r
		if (a <= 0x28a09f && a + (uint32_t)len > 0x28a09c) {
			const uint32_t pc = e132xs_pc(&s_cpu);
			if (pc == 0xb994 || pc == 0xba40)
				e132xs_burn(&s_cpu, 500);
		}
		return;
	}
	for (int i = 0; i < s_nspd; i++) {
		const uint32_t w = s_bus16 ? 2 : 4;
		if (a < s_spd[i].addr + w && a + (uint32_t)len > s_spd[i].addr) {
			if (e132xs_pc(&s_cpu) == s_spd[i].pc) {
				if (!((s_cpu.g[26] >> 29) & 1)) {   // irq_active: FCR bit 29 clear (int 2)
					s_st.spinning = 1;      // spin_until_interrupt
					e132xs_abort(&s_cpu);
				} else
					e132xs_burn(&s_cpu, 50);
			}
			break;
		}
	}
}

static int in_spd_page(uint32_t a) { return s_spd_page >= 0 && (a >> 16) == (uint32_t)s_spd_page; }

static uint32_t aoh_port_r(int which)
{
	if (which == 0) {
		uint32_t v = rbx_port_read(s_port_system) & ~0x10u;
		return v | eeprom_r() << 4;
	}
	return rbx_port_read(s_port_p1p2);
}

static uint32_t bus_r32(void *user, uint32_t a)
{
	(void)user;
	if (in_spd_page(a)) {
		spd_hit(a, 4);
		return *(const uint32_t *)(s_wram + (a & (s_wram_size - 1)));
	}
	if (s_mach == M_AOH) {
		if ((a & ~3u) == 0x80210000) return aoh_port_r(0);
		if ((a & ~3u) == 0x80220000) return aoh_port_r(1);
	}
	return 0;
}
static uint16_t bus_r16(void *user, uint32_t a)
{
	(void)user;
	if (in_spd_page(a)) {
		spd_hit(a, 2);
		return *(const uint16_t *)(s_wram + ((a & (s_wram_size - 1)) ^ 2));
	}
	const uint32_t v = bus_r32(user, a & ~3u);
	return (uint16_t)((a & 2) ? v : v >> 16);
}
static uint8_t bus_r8(void *user, uint32_t a)
{
	(void)user;
	if (in_spd_page(a)) {
		spd_hit(a, 1);
		return s_wram[(a & (s_wram_size - 1)) ^ 3];
	}
	const uint32_t v = bus_r32(user, a & ~3u);
	return (uint8_t)(v >> ((3 - (a & 3)) * 8));
}
static void bus_w16(void *user, uint32_t a, uint16_t v)
{
	(void)user;
	if (s_jmpflip && (a & ~3u) == 0xe0000000)
		s_st.flipscreen = (v >> 15) & 1;   // jmpbreak_flipscreen_w (each word of the range)
}
static void bus_w32(void *user, uint32_t a, uint32_t v)
{
	bus_w16(user, a, (uint16_t)(v >> 16));
	bus_w16(user, a + 2, (uint16_t)v);
}
static void bus_w8(void *user, uint32_t a, uint8_t v)
{
	bus_w16(user, a & ~1u, (a & 1) ? v : (uint16_t)(v << 8));
}

// the I/O space (offsets as MAME's: word units for the 16-bit parts, dword units for the 32-bit ones)
static uint32_t ym_r(void) { return s_snd == SND_QS1000 ? 0 : rbx_ym_read(0, 1); }
static void ym_w(int a, uint32_t v) { rbx_ym_write(0, (uint32_t)a, (uint8_t)v); }

static uint32_t io_r(void *user, uint32_t o)
{
	(void)user;
	const uint32_t sys = s_port_system >= 0 ? rbx_port_read(s_port_system) : 0;
	const uint32_t p12 = s_port_p1p2 >= 0 ? rbx_port_read(s_port_p1p2) : 0;
	switch (s_mach) {
	case M_VAMPHALF:
		switch (o) {
		case 0x030: return oki_read(&s_oki[0]);
		case 0x051: return ym_r();
		case 0x070: return eeprom_r();
		case 0x180: return sys;
		case 0x181: return p12;
		}
		break;
	case M_MISNCRFT:
		switch (o) {
		case 0x080: return p12;
		case 0x090: return sys;
		case 0x0d0: case 0x1a0: return misn_data_r();
		case 0x160: case 0x161: return eeprom_r();
		}
		break;
	case M_COOLMINI: case M_MRKICKER:
		switch (o) {
		case 0x0c0: return sys;
		case 0x0c1: return p12;
		case 0x130: return oki_read(&s_oki[0]);
		case 0x151: return ym_r();
		case 0x1f0: return eeprom_r();
		}
		break;
	case M_SUPLUP:
		switch (o) {
		case 0x010: return p12;
		case 0x018: return sys;
		case 0x020: return oki_read(&s_oki[0]);
		case 0x031: return ym_r();
		case 0x040: return eeprom_r();
		}
		break;
	case M_WYVERNWG:
		switch (o) {
		case 0x0600: return prot_r(0x0001);
		case 0x0a00: return p12;
		case 0x0c00: return sys;
		case 0x1800: return (uint32_t)s_st.fp_retval << 16 | s_st.fp_retval;   // (both halves: data_r)
		case 0x1f00: return eeprom_r();
		}
		break;
	case M_FINALGDR:
		switch (o) {
		case 0x0900: return prot_r(0x8000);
		case 0x0b00 ... 0x0b7f: return (uint32_t)s_backup[(o - 0x0b00 + s_st.backup_bank * 0x80) & 0x7fff] << 24;
		case 0x0c00: return s_snd == SND_QS1000 ? 0 : (uint32_t)rbx_ym_read(0, 0) << 8;
		case 0x0c01: return ym_r() << 8;
		case 0x0d00: return (uint32_t)oki_read(&s_oki[0]) << 8;
		case 0x0e00: return p12;
		case 0x0f00: return sys;
		case 0x1100: return eeprom_r();
		}
		break;
	case M_MRKICKERA:
		switch (o) {
		case 0x0900: return eeprom_r();
		case 0x1900: return prot_r(0x8000);
		case 0x1c00: return (uint32_t)rbx_ym_read(0, 0) << 8;
		case 0x1c01: return ym_r() << 8;
		case 0x1d00: return (uint32_t)oki_read(&s_oki[0]) << 8;
		case 0x1e00: return p12;
		case 0x1f00: return sys;
		}
		break;
	case M_JMPBREAK:
		switch (o) {
		case 0x090: return p12;
		case 0x0b0: return eeprom_r();
		case 0x110: return oki_read(&s_oki[0]);
		case 0x150: return sys;
		case 0x1a1: return ym_r();
		}
		break;
	case M_WORLDADV:
		switch (o) {
		case 0x0a0: return p12;
		case 0x0d0: return sys;
		case 0x160: return wadv_data_r();
		case 0x190: return oki_read(&s_oki[0]);
		case 0x1c1: return ym_r();
		case 0x1e0: return eeprom_r();
		}
		break;
	case M_SOLITAIRE:
		switch (o) {
		case 0x000: return eeprom_r();
		case 0x030: return p12;
		case 0x050: return oki_read(&s_oki[0]);
		case 0x110: return sys;
		case 0x161: return ym_r();
		}
		break;
	case M_MRDIG: case M_NEWXPANG:
		switch (o) {
		case 0x020: return oki_read(&s_oki[0]);
		case 0x031: return ym_r();
		case 0x060: return eeprom_r();
		case 0x0a0: return sys;
		case 0x140: return p12;
		}
		break;
	case M_AOH:
		switch (o) {
		case 0x0188: return (uint32_t)oki_read(&s_oki[1]) << 8;
		case 0x0190: return (uint32_t)rbx_ym_read(0, 0) << 8;
		case 0x0191: return ym_r() << 8;
		case 0x0198: return (uint32_t)oki_read(&s_oki[0]) << 8;
		}
		break;
	case M_BOONGGAB:
		switch (o) {
		case 0x030: return eeprom_r();
		case 0x100: return sys;
		case 0x101: {   // boonggab_photo_sensors_r (bits 11-13, not inverted)
			static const uint8_t tab[8] = { 0x07, 0x06, 0x05, 0x04, 0x03, 0x02, 0x01, 0x00 };
			const uint32_t res = rbx_port_read(s_port_photo) & 0x7f;
			int k = 0;
			switch (res) {
			case 0x01: k = 1; break;
			case 0x02: k = 2; break;
			case 0x04: k = 3; break;
			case 0x08: k = 4; break;
			case 0x10: k = 5; break;
			case 0x20: k = 6; break;
			case 0x40: k = 7; break;
			}
			return (p12 & ~0x3800u) | (uint32_t)tab[k] << 11;
		}
		case 0x1c0: return oki_read(&s_oki[0]);
		case 0x1d1: return ym_r();
		}
		break;
	case M_YORIJORI:
		switch (o) {
		case 0x0900: return prot_r(0x8000);
		case 0x0d00: return p12;
		case 0x0f00: return sys;
		case 0x1100: return eeprom_r();
		}
		break;
	}
	return 0;
}

static void io_w(void *user, uint32_t o, uint32_t v)
{
	(void)user;
	switch (s_mach) {
	case M_VAMPHALF:
		switch (o) {
		case 0x030: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x050: ym_w(0, v); break;
		case 0x051: ym_w(1, v); break;
		case 0x090: flipscreen_w(v); break;
		case 0x182: eeprom_w(v); break;
		}
		break;
	case M_MISNCRFT:
		switch (o) {
		case 0x040: flipscreen_w(v); break;
		case 0x0d0: misn_seed_w(16, v); break;
		case 0x0f0: eeprom_w(v); break;
		case 0x100: latch_w(v); break;
		case 0x1a0: misn_seed_w(8, v); break;
		}
		break;
	case M_COOLMINI: case M_MRKICKER:
		switch (o) {
		case 0x000: if (s_mach == M_MRKICKER) oki_bank_w(v & 3); break;
		case 0x080: flipscreen_w(v); break;
		case 0x0c2: eeprom_w(v); break;
		case 0x130: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x150: ym_w(0, v); break;
		case 0x151: ym_w(1, v); break;
		}
		break;
	case M_SUPLUP:
		switch (o) {
		case 0x008: eeprom_w(v); break;
		case 0x020: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x030: ym_w(0, v); break;
		case 0x031: ym_w(1, v); break;
		}
		break;
	case M_WYVERNWG:
		switch (o) {
		case 0x0600: wyvernwg_prot_w(v); break;
		case 0x0800: flipscreen_w(v & 0xffff); break;
		case 0x1500: latch_w(v & 0xff); break;
		case 0x1800: wyv_seed_w(v >> 16); wyv_seed_w(v & 0xffff); break;   // (both halves, the upper first)
		case 0x1c00: eeprom_w(v & 0xffff); break;
		}
		break;
	case M_FINALGDR:
		switch (o) {
		case 0x0a00: s_st.backup_bank = (v & 0xff000000u) >> 24; break;
		case 0x0b00 ... 0x0b7f: s_backup[(o - 0x0b00 + s_st.backup_bank * 0x80) & 0x7fff] = (uint8_t)(v >> 24); break;
		case 0x0c00: ym_w(0, v >> 8); break;
		case 0x0c01: ym_w(1, v >> 8); break;
		case 0x0d00: oki_write(&s_oki[0], (uint8_t)(v >> 8)); break;
		case 0x1800: finalgdr_eeprom_w(v); break;
		case 0x1810: finalgdr_prot_w(v); break;
		case 0x1828: oki_bank_w((v & 0x300) >> 8); break;
		}
		break;
	case M_MRKICKERA:
		switch (o) {
		case 0x1000: finalgdr_eeprom_w(v); break;
		case 0x1010: finalgdr_prot_w(v); break;
		case 0x1028: oki_bank_w((v & 0x300) >> 8); break;
		case 0x1c00: ym_w(0, v >> 8); break;
		case 0x1c01: ym_w(1, v >> 8); break;
		case 0x1d00: oki_write(&s_oki[0], (uint8_t)(v >> 8)); break;
		}
		break;
	case M_JMPBREAK:
		switch (o) {
		case 0x0a0: eeprom_w(v); break;
		case 0x110: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x1a0: ym_w(0, v); break;
		case 0x1a1: ym_w(1, v); break;
		}
		break;
	case M_WORLDADV:
		switch (o) {
		case 0x060: eeprom_w(v); break;
		case 0x160: wadv_seed_w(v); break;
		case 0x190: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x1c0: ym_w(0, v); break;
		case 0x1c1: ym_w(1, v); break;
		}
		break;
	case M_SOLITAIRE:
		switch (o) {
		case 0x050: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x160: ym_w(0, v); break;
		case 0x161: ym_w(1, v); break;
		case 0x1a0: eeprom_w(v); break;
		}
		break;
	case M_MRDIG: case M_NEWXPANG:
		switch (o) {
		case 0x020: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x030: ym_w(0, v); break;
		case 0x031: ym_w(1, v); break;
		case 0x0f0: eeprom_w(v); break;
		}
		break;
	case M_AOH:
		switch (o) {
		case 0x0120: eeprom_w(v & 0xffff); break;
		case 0x0188: oki_write(&s_oki[1], (uint8_t)(v >> 8)); break;
		case 0x0190: ym_w(0, v >> 8); break;
		case 0x0191: ym_w(1, v >> 8); break;
		case 0x0198: oki_write(&s_oki[0], (uint8_t)(v >> 8)); break;
		case 0x01a0: oki_bank_w(v & 3); break;
		}
		break;
	case M_BOONGGAB:
		switch (o) {
		case 0x0c0: flipscreen_w(v); break;
		case 0x102: eeprom_w(v); break;
		case 0x180: oki_bank_w(v & 7); break;
		case 0x1c0: oki_write(&s_oki[0], (uint8_t)v); break;
		case 0x1d0: ym_w(0, v); break;
		case 0x1d1: ym_w(1, v); break;
		}
		break;
	case M_YORIJORI:
		switch (o) {
		case 0x0e00: latch_w((v >> 8) & 0xff); break;
		case 0x1800: yorijori_eeprom_w(v); break;
		case 0x1810: finalgdr_prot_w(v); break;
		}
		break;
	}
}

// ---- video ----
static void vblank_capture(void)
{
	rbx_video_wait_slot();
	vh_snap *d = &s_snap[rbx_video_post_seq() & 1];
	const uint16_t *v = (const uint16_t *)s_vram;
	for (uint32_t i = 0; i < SNAP_VRAM / 2; i++)
		d->vram[i] = v[i ^ 1];
	const uint16_t *p = (const uint16_t *)s_pal;
	for (uint32_t i = 0; i < 0x8000; i++)
		d->pal[i] = p[i ^ 1];
	d->flip = (uint8_t)s_st.flipscreen;
	d->vis_flip = (uint8_t)s_st.vis_flip;
	if (s_mach != M_AOH)   // handle_flipped_visible_area: the next update's visible area
		s_st.vis_flip = s_st.flipscreen;
	rbx_video_frame_done();
}

static inline void draw_tile(const vh_snap *sn, int vis_y0, uint32_t code, uint32_t color, int fx, int fy, int x, int y,
                             int cy0, int cy1)
{
	(void)sn;
	const uint8_t *t = s_gfx + (size_t)(code % s_gfx_tiles) * 256;
	const uint16_t base = (uint16_t)(color << 8);
	const int W = (int)s_vis_w;
	for (int r = 0; r < 16; r++) {
		const int sy = y + r;
		if (sy < cy0 || sy > cy1)
			continue;
		const uint8_t *row = t + (fy ? 15 - r : r) * 16;
		uint16_t *dst = rbx_video.bitmap + (sy - vis_y0) * rbx_video.pitch;
		for (int c = 0; c < 16; c++) {
			const int sx = x + c - (int)s_hbend;
			if ((unsigned)sx >= (unsigned)W)
				continue;
			const uint8_t px = row[fx ? 15 - c : c];
			if (px)
				dst[sx] = base | px;
		}
	}
}

static void vh_render(void)
{
	const vh_snap *sn = &s_snap[rbx_video_render_seq() & 1];
	for (int i = 0; i < 0x8000; i++) {   // xRGB_555
		const uint16_t c = sn->pal[i];
		const int r = (c >> 10) & 31, g = (c >> 5) & 31, b = c & 31;
		rbx_video.palette[i] = (uint32_t)((r << 3 | r >> 2) << 16 | (g << 3 | g >> 2) << 8 | (b << 3 | b >> 2));
	}
	const int H = rbx_video.height;
	const int vis_y0 = (int)s_vbend + (sn->vis_flip ? 4 : 0), vis_y1 = vis_y0 + H - 1;
	for (int y = 0; y < H; y++)
		memset(rbx_video.bitmap + y * rbx_video.pitch, 0, (size_t)s_vis_w * 2);
	const int flip = sn->flip;
	const uint16_t *tl = sn->vram;
	for (int y = vis_y0 & ~15; y <= (vis_y1 | 15); y += 16) {
		const int cy0 = y < vis_y0 ? vis_y0 : y, cy1 = y + 15 > vis_y1 ? vis_y1 : y + 15;
		const int block = (flip ? y / 16 : 16 - y / 16) * 0x800;
		if (block < 0 || block + 0x800 > SNAP_VRAM)
			continue;
		for (int cnt = 0; cnt < 0x800; cnt += 8) {
			const int offs = (block + cnt) / 2;
			uint32_t code;
			int fx, fy;
			if (s_mach == M_AOH) {   // draw_sprites_aoh
				code = tl[offs + 1] | ((uint32_t)(tl[offs] & 0x300) << 8);
				fx = (tl[offs] >> 10) & 1;
				fy = 0;
			} else {
				if ((tl[offs] >> 8) & 1)
					continue;
				code = tl[offs + 1];
				if (s_has_extra_gfx)
					code |= (uint32_t)(tl[offs + 2] & 0x100) << 8;
				fx = (tl[offs] >> 15) & 1;
				fy = (tl[offs] >> 14) & 1;
			}
			const uint32_t color = (uint32_t)(tl[offs + 2] >> s_palshift) & 0x7f;
			int x = tl[offs + 3] & 0x1ff;
			int sy = 256 - (tl[offs] & 0xff);
			if (flip) {
				fx = !fx;
				fy = !fy;
				x = 366 - x;
				sy = 256 - sy;
			}
			if (sy > cy1 || sy + 15 < cy0)
				continue;
			draw_tile(sn, vis_y0, code, color, fx, fy, x, sy, cy0, cy1);
		}
	}
}

// ---- frame ----
static void vh_reset(void)
{
	if (s_snd == SND_QS1000) {
		rbx_aux_kick();
		rbx_aux_sync();
		s_qq_n = 0;
		s_qq_lines = 0;
	}
	memset(&s_st, 0, sizeof(s_st));
	s_st.prot_idx = 8;
	if (s_mach == M_WYVERNWG) { s_st.prot_data[0] = 2; s_st.prot_data[1] = 1; }
	else { s_st.prot_data[0] = 2; s_st.prot_data[1] = 3; }
	s_st.backup_bank = 1;
	s_st.fp_retval = 0xff;
	e132xs_reset(&s_cpu);
	if (s_snd == SND_QS1000) {
		qs1000_reset(&s_qs);
		qs1000_set_irq(&s_qs, 0);
	} else {
		rbx_ym_reset(0);
		oki_reset(&s_oki[0]);
		if (s_snd == SND_AOH)
			oki_reset(&s_oki[1]);
	}
	s_mix_n = 0;
	s_line = 0;
}

static void vh_exit(void);

static int find_machine(const char *m)
{
	char buf[32];
	const char *c = strchr(m, ':');
	size_t n = c ? (size_t)(c - m) : strlen(m);
	if (n >= sizeof(buf))
		return -1;
	memcpy(buf, m, n);
	buf[n] = 0;
	for (int i = 0; i < (int)(sizeof(s_machines) / sizeof(s_machines[0])); i++)
		if (!strcmp(buf, s_machines[i]))
			return i;
	return -1;
}

static void add_spd(uint32_t addr, uint32_t pc)
{
	if (s_nspd < MAXSPD) {
		s_spd[s_nspd].addr = addr;
		s_spd[s_nspd].pc = pc;
		s_nspd++;
	}
}

// the init functions' speedups, palette shift, flip bit
static void set_init(const char *init)
{
	s_palshift = 0;
	s_flip_bit = 1;
	s_jmpflip = 0;
	s_has_extra_gfx = 0;
	s_nspd = 0;
	s_aoh_spd = 0;
	s_okibanked = 0;
	if (!strcmp(init, "vamphalf")) { add_spd(0x4a7b8, 0x82ec); s_flip_bit = 0x80; }
	else if (!strcmp(init, "vamphalfr1")) { add_spd(0x4a468, 0x82ec); s_flip_bit = 0x80; }
	else if (!strcmp(init, "vamphafk")) { add_spd(0x4a648, 0x82ec); s_flip_bit = 0x80; }
	else if (!strcmp(init, "misncrft")) { add_spd(0x741e8, 0xff5a); add_spd(0x72e2c, 0xecd6); }
	else if (!strcmp(init, "coolmini")) add_spd(0xd2df8, 0x75f88);
	else if (!strcmp(init, "coolminii")) add_spd(0xd30a8, 0x76024);
	else if (!strcmp(init, "mrkicker")) { s_okibanked = 1; add_spd(0x63fc0, 0x41ec6); }
	else if (!strcmp(init, "suplup")) { add_spd(0x11605c, 0xaf184); s_palshift = 8; }
	else if (!strcmp(init, "luplup")) { add_spd(0x115e84, 0xaefac); s_palshift = 8; }
	else if (!strcmp(init, "luplup29")) { add_spd(0x113f08, 0xae6c0); s_palshift = 8; }
	else if (!strcmp(init, "luplup10")) { add_spd(0x113b78, 0xb1128); s_palshift = 8; }
	else if (!strcmp(init, "puzlbang")) { add_spd(0x113f14, 0xae6cc); add_spd(0x113ecc, 0xae6cc); s_palshift = 8; }
	else if (!strcmp(init, "wyvernwg")) { add_spd(0xb4cc4, 0x10766); add_spd(0xb56f4, 0x10766); add_spd(0xb74f0, 0x10766); }
	else if (!strcmp(init, "yorijori")) { }
	else if (!strcmp(init, "finalgdr")) { s_okibanked = 1; add_spd(0x5e870, 0x1c20c); }
	else if (!strcmp(init, "mrkickera")) { s_okibanked = 1; add_spd(0x701a0, 0x46a30); }
	else if (!strcmp(init, "dquizgo2")) add_spd(0xcdde8, 0xaa630);
	else if (!strcmp(init, "dtfamily")) { s_okibanked = 1; add_spd(0xcc2a8, 0x12fa6); }
	else if (!strcmp(init, "toyland")) add_spd(0x780d8, 0x130c2);
	else if (!strcmp(init, "aoh")) { s_aoh_spd = 1; s_okibanked = 1; }
	else if (!strcmp(init, "jmpbreak")) { add_spd(0x906f4, 0x984a); s_jmpflip = 1; }
	else if (!strcmp(init, "jmpbreaka")) { add_spd(0xe1dfc, 0x909ac); s_jmpflip = 1; }
	else if (!strcmp(init, "mrdig")) { add_spd(0xe0768, 0xae38); s_jmpflip = 1; }
	else if (!strcmp(init, "poosho")) { add_spd(0xc8b58, 0xa8c78); s_jmpflip = 1; }
	else if (!strcmp(init, "newxpang")) { add_spd(0x61218, 0x8b8e); s_jmpflip = 1; }
	else if (!strcmp(init, "newxpanga")) s_jmpflip = 1;
	else if (!strcmp(init, "worldadv")) { add_spd(0xc5e78, 0x93ae); s_jmpflip = 1; }
	else if (!strcmp(init, "solitaire")) add_spd(0x5d1c0, 0x8810);
	else if (!strcmp(init, "boonggab")) { s_okibanked = 1; add_spd(0xf1b74, 0x131a6); s_has_extra_gfx = 1; }
}

static int vh_init(const rbx_game *g)
{
	s_mach = find_machine(g->machine);
	if (s_mach < 0)
		return -1;
	const char *init = strchr(g->machine, ':');
	init = init ? init + 1 : "";
	set_init(init);

	// CPU, maps, screen, sound per machine configuration
	int type = E132XS_E1;
	s_bus16 = 1;
	s_cpu_clock = 50000000;
	s_pix_x2 = 14000000;   // 28 MHz / 4 (x2)
	s_htotal = 448; s_hbend = 31; s_vis_w = 320;
	s_vtotal = 264; s_vbend = 16; s_vbstart = 252;
	s_snd = SND_YMOKI;
	s_ym_clock = 3500000;
	s_oki_clock[0] = 1750000;
	s_vblank_line_irq = E132XS_INT2;   // irq1_line_hold
	s_wram_size = 0x200000;
	uint32_t rom_base = 0xfff00000;
	switch (s_mach) {
	case M_MISNCRFT: s_snd = SND_QS1000; break;
	case M_SUPLUP: s_pix_x2 = 14318181; s_ym_clock = 14318181 / 4; s_oki_clock[0] = 14318181 / 8; break;
	case M_WYVERNWG: s_bus16 = 0; s_snd = SND_QS1000; break;
	case M_FINALGDR: case M_MRKICKERA: s_bus16 = 0; break;
	case M_YORIJORI: s_bus16 = 0; s_snd = SND_QS1000; s_pix_x2 = 13500000; s_vblank_line_irq = E132XS_INT3; rom_base = 0xffe00000; break;
	case M_AOH:
		type = E132XS_E1X; s_bus16 = 0; s_cpu_clock = 80000000;
		s_pix_x2 = 16000000; s_htotal = 512; s_hbend = 64; s_vis_w = 384; s_vbstart = 240;
		s_snd = SND_AOH; s_ym_clock = 3579545; s_oki_clock[0] = 4000000; s_oki_clock[1] = 1000000;
		s_wram_size = 0x400000; rom_base = 0xffc00000;
		break;
	default: break;
	}

	uint32_t gsize;
	s_rom = rbx_region("maincpu", &s_rom_size);
	s_gfx = rbx_region("gfx", &gsize);
	if (!s_rom || !s_gfx)
		return -1;
	s_gfx_size = gsize;
	s_gfx_tiles = gsize / 256;
	if (s_mach == M_SOLITAIRE)   // (its "gfx" is a ROM_REGION32_BE: MAME keeps it in host order, the raw tiles read so)
		e132xs_swap32(s_gfx, gsize);
	if (s_snd == SND_QS1000) {
		uint32_t qsize;
		s_qcpu = rbx_region("qs1000:cpu", &s_qcpu_size);
		uint8_t *q = rbx_region("qs1000", &qsize);
		if (!s_qcpu || !q)
			return -1;
		qs1000_init(&s_qs, QS_CLOCK, s_qcpu, s_qcpu_size, q, qsize);
		s_qs.p1_in = qs_p1_in;
		s_qs.p3_out = qs_p3_out;
		s_qs.xdata_r = qs_xdata_r;
	} else {
		uint32_t sz;
		uint8_t *o = rbx_region("oki1", &sz);
		if (!o)
			return -1;
		s_okirom[0] = o;
		s_okisize[0] = sz;
		if (s_snd == SND_AOH) {
			o = rbx_region("oki2", &sz);
			if (!o)
				return -1;
			s_okirom[1] = o;
			s_okisize[1] = sz;
		}
	}

	s_wram = calloc(1, s_wram_size);
	s_vram = calloc(1, 0x40000);
	s_pal = calloc(1, 0x10000);
	s_snap = calloc(2, sizeof(vh_snap));
	if (s_mach == M_FINALGDR || s_mach == M_MRKICKERA)
		s_backup = calloc(1, 0x80 * 0x100);
	if (!s_wram || !s_vram || !s_pal || !s_snap || ((s_mach == M_FINALGDR || s_mach == M_MRKICKERA) && !s_backup) ||
	    e132xs_init(&s_cpu, type, s_bus16)) {
		rbx_fail("%s: out of memory", g->set);
		vh_exit();
		return -1;
	}
	memset(s_iram, 0, sizeof(s_iram));
	e132xs_swap32(s_rom, s_rom_size);
	if (s_mach == M_YORIJORI) {   // init_yorijori: the trap 33 patched out (romx[BYTE4_XOR_BE(0x8ff0)] = 3, [0x8ff1] = 0)
		s_rom[0x8ff0 ^ 3] = 3;
		s_rom[0x8ff1 ^ 3] = 0;
	}

	e132xs_t *c = &s_cpu;
	e132xs_map(c, 0x00000000, s_wram_size - 1, s_wram, s_wram_size, 1, 1);
	e132xs_map(c, 0x40000000, 0x4003ffff, s_vram, 0x40000, 1, 1);
	e132xs_map(c, 0x80000000, 0x8000ffff, s_pal, 0x10000, 1, 1);
	if (type == E132XS_E1X)
		e132xs_map(c, 0xc0000000, 0xdfffffff, s_iram, 0x2000, 1, 1);   // (iram_8k_map)
	else
		e132xs_map(c, 0xc0000000, 0xdfffffff, s_iram, 0x1000, 1, 1);   // (iram_4k_map)
	e132xs_map(c, rom_base, 0xffffffff, s_rom, s_rom_size, 1, 0);
	// the speedup words' page: reads through the callbacks
	s_spd_page = -1;
	if (s_nspd || s_aoh_spd) {
		s_spd_page = (int)((s_aoh_spd ? 0x28a09c : s_spd[0].addr) >> 16);
		for (int i = 1; i < s_nspd; i++)
			if ((int)(s_spd[i].addr >> 16) != s_spd_page)
				s_spd[i].pc = 0xffffffff;   // (not expected: all in one page)
		const uint32_t pa = (uint32_t)s_spd_page << 16;
		e132xs_map(c, pa, pa + 0xffff, NULL, 0, 1, 0);
		e132xs_map(c, pa, pa + 0xffff, s_wram + pa, 0x10000, 0, 1);
		uint32_t pcs[MAXSPD + 2];   // (the JIT: the page's other loads direct)
		int npc = 0;
		if (s_aoh_spd) {
			pcs[npc++] = 0xb994;
			pcs[npc++] = 0xba40;
		}
		for (int i = 0; i < s_nspd; i++)
			if (s_spd[i].pc != 0xffffffffu)
				pcs[npc++] = s_spd[i].pc;
		e132xs_map_jitread(c, pa, pa + 0xffff, s_wram + pa, 0x10000, pcs, npc);
	}
	c->read8 = bus_r8;
	c->read16 = bus_r16;
	c->read32 = bus_r32;
	c->write8 = bus_w8;
	c->write16 = bus_w16;
	c->write32 = bus_w32;
	c->io_read = io_r;
	c->io_write = io_w;

	// EEPROM_93C46_16BIT (vamphalf common: erase / write 1 us)
	eepser_init(&s_eeprom, EEPSER_93CXX, 64, 16, s_cpu_clock);
	if (s_mach != M_AOH)
		s_eeprom.op_time[0] = s_eeprom.op_time[2] = s_cpu_clock / 1000000;
	uint32_t esz;
	const uint8_t *edef = rbx_region_opt("eeprom", &esz);
	if (edef)
		eepser_default(&s_eeprom, edef, esz);
	eepser_nv_load(&s_eeprom, g->set);

	s_port_p1p2 = rbx_port_find("P1_P2");
	s_port_system = rbx_port_find("SYSTEM");
	s_port_photo = rbx_port_find("PHOTO_SENSORS");

	const int vis_h = (int)(s_vbstart - s_vbend);
	int rc = rbx_video_setup((int)s_vis_w, vis_h, 0x8000);
	if (!rc) {
		if (s_snd == SND_QS1000) {
			rc = rbx_audio_setup_stereo(QS_CLOCK / QS1000_RATE_DIV);
			s_qq_w = s_qq_r = 0;
			s_qq_n = s_qq_lines = 0;
			if (!rc)
				rbx_aux_set_job(qq_job);
		} else {
			for (int i = 0; i < (s_snd == SND_AOH ? 2 : 1); i++) {
				oki_init(&s_oki[i], s_oki_clock[i], 1, s_okirom[i], s_okisize[i], 256);
				if (s_okibanked && (s_snd != SND_AOH || i == 1)) {   // (aoh: oki2 banked)
					s_oki[i].read = oki_banked_read;
					s_oki[i].user = (void *)(intptr_t)i;
				}
			}
			rbx_ym_config yc;
			memset(&yc, 0, sizeof(yc));
			yc.type = RBX_YM2151;
			yc.clock = s_ym_clock;
			yc.gain[0] = yc.gain[1] = 256;
			yc.busy_end = ym_busy_end;
			yc.is_busy = ym_is_busy;
			rc = rbx_ym_init(0, &yc) || rbx_ym_set_async(0, 2);
			if (!rc) {
				s_mix_cap = (int)(rbx_ym_rate(0) / 25) + 256;
				s_mixl = calloc((size_t)s_mix_cap, sizeof(int32_t));
				s_mixr = calloc((size_t)s_mix_cap, sizeof(int32_t));
				rc = !s_mixl || !s_mixr || rbx_audio_setup_stereo(rbx_ym_rate(0));
			}
		}
	}
	if (rc) {
		rbx_fail("%s: out of memory", g->set);
		vh_exit();
		return -1;
	}
	rbx_video_set_depth(2);
	rbx_prof_name(RBX_PA_DRV, s_pa_names, VH_PA_END - RBX_PA_DRV);
	vh_reset();
	return 0;
}

static void vh_exit(void)
{
	if (s_snd == SND_QS1000)
		rbx_aux_set_job(NULL);
	eepser_nv_save(&s_eeprom);
	if (s_snd != SND_QS1000 && s_mixl)
		rbx_ym_exit(0);
	e132xs_exit(&s_cpu);
	free(s_wram);
	free(s_vram);
	free(s_pal);
	free(s_snap);
	free(s_backup);
	free(s_mixl);
	free(s_mixr);
	s_wram = s_vram = s_pal = s_backup = NULL;
	s_snap = NULL;
	s_mixl = s_mixr = NULL;
}

// a line's sound (the YM's rate out, the OKIs' samples held; the QS1000 at its own rate)
static void snd_line(void)
{
	if (s_snd == SND_QS1000) {
		const uint64_t lclk = (uint64_t)s_htotal * 2;   // (a line's time: htotal / (pix_x2 / 2))
		s_st.qs_frac += (uint64_t)(QS_CLOCK / 12) * lclk;
		const int nq = (int)(s_st.qs_frac / s_pix_x2);
		s_st.qs_frac -= (uint64_t)nq * s_pix_x2;
		s_st.aud_frac += (uint64_t)(QS_CLOCK / QS1000_RATE_DIV) * lclk;
		int na = (int)(s_st.aud_frac / s_pix_x2);
		s_st.aud_frac -= (uint64_t)na * s_pix_x2;
		if (na > 256)
			na = 256;
		qq_put(QQ_LINE, nq, na);
		if (++s_qq_lines >= 8) {
			s_qq_lines = 0;
			rbx_aux_kick();
		}
		return;
	}
	const uint64_t lclk = (uint64_t)s_htotal * 2;
	s_st.ym_frac += (uint64_t)s_ym_clock * lclk;
	const uint32_t clocks = (uint32_t)(s_st.ym_frac / s_pix_x2);
	s_st.ym_frac -= (uint64_t)clocks * s_pix_x2;
	if (s_mix_n >= s_mix_cap)
		return;
	const int n = rbx_ym_advance_lr(0, clocks, s_mixl + s_mix_n, s_mixr + s_mix_n, s_mix_cap - s_mix_n);
	const uint32_t yr = rbx_ym_rate(0);
	const int nok = s_snd == SND_AOH ? 2 : 1;
	for (int i = 0; i < n; i++) {
		int32_t o = 0;
		for (int k = 0; k < nok; k++) {
			s_st.oki_acc[k] += s_oki[k].rate;
			while (s_st.oki_acc[k] >= yr) {
				s_st.oki_acc[k] -= yr;
				s_st.oki_hold[k] = oki_sample(&s_oki[k]);
			}
			o += s_st.oki_hold[k];
		}
		s_mixl[s_mix_n + i] += o;
		s_mixr[s_mix_n + i] += o;
	}
	s_mix_n += n;
}

static void snd_frame_end(void)
{
	if (s_snd == SND_QS1000) {
		rbx_aux_kick();
		rbx_aux_sync();
		for (int i = 0; i < s_qq_n; i++)
			rbx_audio_put_stereo(s_qq_l[i], s_qq_r_out[i]);
		s_qq_n = 0;
		s_qq_lines = 0;
		return;
	}
	rbx_ym_async_take_lr(0, s_mixl, s_mixr, s_mix_n);
	for (int i = 0; i < s_mix_n; i++)
		rbx_audio_put_stereo(s_mixl[i], s_mixr[i]);
	memset(s_mixl, 0, sizeof(int32_t) * (size_t)s_mix_n);
	memset(s_mixr, 0, sizeof(int32_t) * (size_t)s_mix_n);
	s_mix_n = 0;
}

static void vh_frame(void)
{
	for (int line = 0; line < (int)s_vtotal; line++) {
		s_line = line;
		if (line == (int)s_vbstart) {   // vblank: the screen update, the interrupt (set_vblank_int, held)
			rbx_prof_set(VH_PA_CAPTURE);
			vblank_capture();
			s_st.spinning = 0;
			e132xs_set_input(&s_cpu, s_vblank_line_irq, E132XS_HOLD);
		}
		s_st.cpu_frac += (uint64_t)s_cpu_clock * s_htotal * 2;
		const int n = (int)(s_st.cpu_frac / s_pix_x2);
		s_st.cpu_frac -= (uint64_t)n * s_pix_x2;
		if (s_st.spinning) {
			rbx_prof_set(VH_PA_SPIN);
			e132xs_eat(&s_cpu, n);
		} else {
			rbx_prof_set(VH_PA_MAIN);
			e132xs_execute(&s_cpu, n);
			if (s_st.spinning)
				e132xs_eat(&s_cpu, 0);
		}
		rbx_prof_set(VH_PA_SND);
		snd_line();
	}
	snd_frame_end();
	rbx_prof_set(RBX_PA_DRIVER);
}

static int vh_state(void *ctx, int load)
{
	if (s_snd == SND_QS1000) {
		rbx_aux_kick();
		rbx_aux_sync();
	}
	int rc = rbx_state_io(ctx, "e132xs", &s_cpu, E132XS_STATE_SIZE) || rbx_state_io(ctx, "wram", s_wram, s_wram_size) ||
	         rbx_state_io(ctx, "vram", s_vram, 0x40000) || rbx_state_io(ctx, "pal", s_pal, 0x10000) ||
	         rbx_state_io(ctx, "iram", s_iram, sizeof(s_iram)) || rbx_state_io(ctx, "misc", &s_st, sizeof(s_st)) ||
	         eepser_state(&s_eeprom, ctx, load, "eeprom");
	if (!rc && s_backup)
		rc = rbx_state_io(ctx, "backup", s_backup, 0x80 * 0x100);
	if (!rc) {
		if (s_snd == SND_QS1000)
			rc = qs1000_state(&s_qs, ctx, load);
		else {
			rc = rbx_ym_state(0, ctx, load) || rbx_state_io(ctx, "oki", s_oki[0].v, sizeof(s_oki[0].v) + sizeof(int));
			if (!rc && s_snd == SND_AOH)
				rc = rbx_state_io(ctx, "oki2", s_oki[1].v, sizeof(s_oki[1].v) + sizeof(int));
		}
	}
	if (rc)
		return -1;
	if (load) {
		e132xs_post_load(&s_cpu);
		s_mix_n = 0;
	}
	return 0;
}

static int vh_save(void *ctx) { return vh_state(ctx, 0); }
static int vh_load(void *ctx) { return vh_state(ctx, 1); }
static int vh_supported(const char *machine) { return find_machine(machine) >= 0; }

const rbx_driver rbx_drv_vamphalf = { "Hyperstone E1 (SemiCom, F2 System ...)", vh_init, vh_exit, vh_reset, vh_frame,
                                      vh_save, vh_load, vh_supported, vh_render, NULL };
