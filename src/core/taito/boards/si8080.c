/*  Space Invaders family on the Intel 8080, ported from MAME
    src/mame/midw8080/8080bw.cpp, 8080bw_v.cpp, mw8080bw.cpp, mw8080bw_v.cpp (license BSD-3-Clause,
    copyright-holders: Nicola Salmoria, Tormod Tjaberg, Mirko Buffoni, Lee Taylor, Valerio Verrando, Zsolt Vasvari,
    Aaron Giles, Jonathan Gevaryahu, hap, Robbbert; thanks-to: Michael Strutts, Marco Cassili) and
    src/devices/machine/mb14241.cpp (BSD-3-Clause, Fabio Priuli). Colour overlays from MAME's invaders.lay,
    galactic.lay and escmars.lay (CC0-1.0).
    Memory and I/O maps, the interrupt generator (RST 1 at vpos 0x60, RST 2 at vpos 0xe0 through the INTE line),
    the MB14241 shifter, the watchdogs and the screen updates (colour PROMs, scattered colour RAM, Polaris clouds)
    follow MAME. Sound: si8080_a.c. Straight Flush (M6800 CPU) is not emulated.
    The other makers' machines of 8080bw.cpp / mw8080bw.cpp (ADR-233): cosmicmo, cosmicbat, invasion, spacerng,
    spcewarla, starw1, astropal, attackfc / attackfcu (MAME init_attackfc), ozmawars, vortex (init_vortex, its colour
    screen), yosakdon, darthvdr (its own map and the vblank IRQ with RST 7) and invmulti (the bank latch, the
    93C46 in 8-bit mode, init_invmulti), rollingc / mraker (the two scattered colour RAMs, 3-bit + intensity
    palette), as MAME's memory / I/O maps. claybust / gunchamp (Model Racing, ADR-448: the light gun latch
    gun_trigger / gun_on_r and its I/O map, no sound as MAME) and orbite (its I/O map, the scattered colour RAM,
    RGB_3BIT), spacecom (its 260-line screen), shuttlei / skylove (Omori: a 60 Hz 256-line screen of 192 shown lines,
    MSB-first video RAM, the mw8080bw interrupts, the invaders samples board). cosmo (TDS & MINTS, ADR-485): its map
    with the star RNG port and the colour RAM, the 4x wide screen (1040 pixels) with the LFSR star field
    (cosmo_state::stars_*), the invaders samples board with the flip bit inverted. invrvnge (Zenitone-Microsec,
    ADR-486): its I/O map, the sound board (M6802 at 4 MHz with its NMI from the E clock / 256 toggled, an AY-3-8910
    on the E clock reading the sound latch, init_invrvnge's bit 3 / 4 swap of the sound ROMs). cane (Model Racing
    prototype, ADR-487): cane_map / cane_io_map, screen_update_mw8080bw, the cane_audio discrete board (si8080_a.c).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../cpu/i8080/i8080.h"
#include "../../cpu/m6800/m6800.h"
#include "../../machine/eepromser.h"
#include "../../sound/ay8910.h"
#include "si8080.h"

#include <stdlib.h>
#include <string.h>

// screen (MW8080BW_*): 320 x 262 total, 260 x 224 visible
#define HPIX 260
#define VPIX 224
#define VTOTAL 262
#define VBSTART 224
#define VCOUNTER_START_NO_VBLANK 0x20
#define VCOUNTER_START_VBLANK 0xda
#define LINE_RATE 15600   // pixel clock 4.992 MHz / 320
// shuttlei: set_refresh_hz(60), 256 lines, 192 shown, vblank 2500 us from line 192 (to line 230)
#define SH_VTOTAL 256
#define SH_VIS 192
#define SH_VBLANK_END 230   // (vblank ends 0.4 lines into line 230: 52 of its 130 CPU clocks)
#define SH_VBLANK_TAIL 52

enum { MAP_MW, MAP_SCHASER, MAP_ESCMARS, MAP_SMALL, MAP_DARTHVDR, MAP_INVMULTI, MAP_ROLLINGC, MAP_SHUTTLEI, MAP_COSMO };
enum { IO_INVADERS, IO_INVNOMB, IO_INVADPT2, IO_SPCEWARS, IO_LRESCUE, IO_LRESCUEM2, IO_SCHASER, IO_SCHASERCV,
       IO_CRASHRD, IO_LUPIN3, IO_POLARIS, IO_BALLBOMB, IO_INDIANBT, IO_INDIANBTBR, IO_STEELWKR,
       IO_SPCEWARLA, IO_STARW1, IO_ASTROPAL, IO_INVASION, IO_ATTACKFC, IO_ATTACKFCU, IO_OZMAWARS, IO_VORTEX,
       IO_YOSAKDON, IO_DARTHVDR, IO_ROLLINGC, IO_MRAKER, IO_CLAYBUST, IO_ORBITE, IO_SPACECOM, IO_SHUTTLEI,
       IO_COSMO, IO_INVRVNGE, IO_CANE };
enum { SCR_MW, SCR_INVADERS, SCR_INVADPT2, SCR_BALLBOMB, SCR_SCHASER, SCR_SCHASERCV, SCR_POLARIS, SCR_INDIANBT, SCR_LUPIN3,
       SCR_VORTEX, SCR_ROLLINGC, SCR_ORBITE, SCR_SPACECOM, SCR_SHUTTLEI, SCR_COSMO };
enum { PAL_BW, PAL_RBG, PAL_RGB, PAL_ROLLINGC, PAL_COSMO };
// where the flip screen logic reads the cabinet type; CAB_COSMICMO: the invaders audio's flip AND IN2 bit 2,
// CAB_NOFLIP: the invaders audio's flip output not connected (invasion)
enum { CAB_NONE, CAB_PORT, CAB_IN2_BIT2, CAB_IN2_BIT6, CAB_COSMICMO, CAB_NOFLIP };
enum { IRQ_MW, IRQ_VBLANK_RST7 };   // mw8080bw interrupt_trigger / darthvdr: IRQ at vblank, RST 7, cleared by the ack

typedef struct {
	const char *name;
	int map, io, screen, pal, sound;
	int watchdog;       // vblanks, 0 = none
	uint32_t clock;
	int cab;
	int irq;
} machine_t;

static const machine_t s_machines[] = {
	{ "invaders",   MAP_MW,      IO_INVADERS,   SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_PORT },
	{ "invnomb",    MAP_MW,      IO_INVNOMB,    SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_PORT },
	{ "invadpt2",   MAP_MW,      IO_INVADPT2,   SCR_INVADPT2,  PAL_RBG, SIA_INVADPT2,   255, 1996800, CAB_PORT },
	{ "spcewars",   MAP_MW,      IO_SPCEWARS,   SCR_INVADERS,  PAL_BW,  SIA_SPCEWARS,   0,   1996800, CAB_PORT },
	{ "lrescue",    MAP_MW,      IO_LRESCUE,    SCR_INVADPT2,  PAL_RBG, SIA_LRESCUE,    0,   1996800, CAB_PORT },
	{ "lrescuem2",  MAP_MW,      IO_LRESCUEM2,  SCR_INVADPT2,  PAL_RBG, SIA_LRESCUE,    0,   1996800, CAB_PORT },
	{ "escmars",    MAP_ESCMARS, IO_LRESCUE,    SCR_MW,        PAL_BW,  SIA_LRESCUE,    0,   1800000, CAB_PORT },
	{ "schaser",    MAP_SCHASER, IO_SCHASER,    SCR_SCHASER,   PAL_RBG, SIA_SCHASER,    255, 1996800, CAB_IN2_BIT6 },
	{ "schasercv",  MAP_SCHASER, IO_SCHASERCV,  SCR_SCHASERCV, PAL_RBG, SIA_SCHASERCV,  0,   1996800, CAB_PORT },
	{ "crashrd",    MAP_SCHASER, IO_CRASHRD,    SCR_SCHASER,   PAL_RBG, SIA_CRASHRD,    255, 1996800, CAB_IN2_BIT6 },
	{ "lupin3",     MAP_MW,      IO_LUPIN3,     SCR_INDIANBT,  PAL_RGB, SIA_LUPIN3,     0,   1996800, CAB_IN2_BIT2 },
	{ "lupin3a",    MAP_SCHASER, IO_LUPIN3,     SCR_LUPIN3,    PAL_RBG, SIA_LUPIN3,     0,   1996800, CAB_IN2_BIT2 },
	{ "polaris",    MAP_SCHASER, IO_POLARIS,    SCR_POLARIS,   PAL_RBG, SIA_POLARIS,    255, 1996800, CAB_IN2_BIT2 },
	{ "ballbomb",   MAP_MW,      IO_BALLBOMB,   SCR_BALLBOMB,  PAL_RBG, SIA_BALLBOMB,   0,   1996800, CAB_PORT },
	{ "indianbt",   MAP_MW,      IO_INDIANBT,   SCR_INDIANBT,  PAL_RGB, SIA_INDIANBT,   0,   1996800, CAB_PORT },
	{ "indianbtbr", MAP_SCHASER, IO_INDIANBTBR, SCR_INDIANBT,  PAL_RGB, SIA_INDIANBTBR, 0,   1996800, CAB_PORT },
	{ "steelwkr",   MAP_MW,      IO_STEELWKR,   SCR_INVADPT2,  PAL_RBG, SIA_INVADPT2,   0,   1996800, CAB_PORT },
	// other makers' machines (ADR-233)
	{ "cosmicmo",   MAP_MW,      IO_INVADERS,   SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_COSMICMO },
	{ "cosmicbat",  MAP_MW,      IO_INVADERS,   SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 2000000, CAB_PORT },
	{ "invasion",   MAP_MW,      IO_INVASION,   SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_NOFLIP },
	{ "spacerng",   MAP_MW,      IO_INVADPT2,   SCR_INVADPT2,  PAL_RBG, SIA_SPACERNG,   255, 1996800, CAB_PORT },
	{ "spcewarla",  MAP_MW,      IO_SPCEWARLA,  SCR_INVADPT2,  PAL_RBG, SIA_SPCEWARS,   255, 1996800, CAB_PORT },
	{ "starw1",     MAP_MW,      IO_STARW1,     SCR_INVADPT2,  PAL_RBG, SIA_INVADPT2,   255, 1996800, CAB_PORT },
	{ "astropal",   MAP_MW,      IO_ASTROPAL,   SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_PORT },
	{ "attackfc",   MAP_MW,      IO_ATTACKFC,   SCR_MW,        PAL_BW,  SIA_NONE,       0,   1996800, CAB_NONE },
	{ "attackfcu",  MAP_MW,      IO_ATTACKFCU,  SCR_MW,        PAL_BW,  SIA_NONE,       0,   1996800, CAB_NONE },
	{ "ozmawars",   MAP_MW,      IO_OZMAWARS,   SCR_INVADPT2,  PAL_RBG, SIA_OZMAWARS,   255, 1996800, CAB_PORT },
	{ "vortex",     MAP_MW,      IO_VORTEX,     SCR_VORTEX,    PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_PORT },
	{ "yosakdon",   MAP_SMALL,   IO_YOSAKDON,   SCR_INVADERS,  PAL_BW,  SIA_YOSAKDON,   0,   1996800, CAB_PORT },
	{ "darthvdr",   MAP_DARTHVDR, IO_DARTHVDR,  SCR_INVADERS,  PAL_BW,  SIA_DARTHVDR,   0,   1996800, CAB_PORT, IRQ_VBLANK_RST7 },
	{ "invmulti",   MAP_INVMULTI, IO_INVADERS,  SCR_INVADERS,  PAL_BW,  SIA_INVADERS,   255, 1996800, CAB_PORT },
	{ "rollingc",   MAP_ROLLINGC, IO_ROLLINGC,  SCR_ROLLINGC,  PAL_ROLLINGC, SIA_ROLLINGC, 0, 1996800, CAB_PORT },
	{ "mraker",     MAP_ROLLINGC, IO_MRAKER,    SCR_ROLLINGC,  PAL_ROLLINGC, SIA_NONE,   0,   1996800, CAB_NONE },
	// Model Racing (ADR-448): claybust (invaders + its I/O map and gun; no sound, as MAME), orbite
	{ "claybust",   MAP_MW,      IO_CLAYBUST,   SCR_INVADERS,  PAL_BW,  SIA_NONE,       255, 1996800, CAB_NONE },
	{ "orbite",     MAP_SCHASER, IO_ORBITE,     SCR_ORBITE,    PAL_RGB, SIA_NONE,       255, 1996800, CAB_NONE },
	// spacecom (ADR-448): 18 MHz / 9 8080A, 6 MHz / 384 x 260 screen (256 x 224 shown), the invaders audio
	{ "spacecom",   MAP_SMALL,   IO_SPACECOM,   SCR_SPACECOM,  PAL_BW,  SIA_INVADERS,   0,   2000000, CAB_PORT },
	// shuttlei / skylove (Omori): 18 MHz / 9 8080, 60 Hz 256-line screen (vblank 2500 us), invaders_samples_audio
	{ "shuttlei",   MAP_SHUTTLEI, IO_SHUTTLEI,  SCR_SHUTTLEI,  PAL_BW,  SIA_SHUTTLEI,   0,   2000000, CAB_PORT },
	// cosmo (ADR-485): mw8080bw_root, its maps, the 4x wide screen with stars, invaders_samples_audio
	{ "cosmo",      MAP_COSMO,   IO_COSMO,      SCR_COSMO,     PAL_COSMO, SIA_INVADPT2,  0,   1996800, CAB_PORT },
	// invrvnge (ADR-486): mw8080bw_root, its I/O map, screen_update_invadpt2, the M6802 + AY-3-8910 sound board
	{ "invrvnge",   MAP_MW,      IO_INVRVNGE,   SCR_INVADPT2,  PAL_RBG, SIA_NONE,       0,   1996800, CAB_PORT },
	// cane (ADR-487): ROM 0000-1fff and RAM only (as yosakdon), its I/O map, watchdog 255 vblanks, CANE_AUDIO
	{ "cane",       MAP_SMALL,   IO_CANE,       SCR_MW,        PAL_BW,  SIA_CANE,       255, 1996800, CAB_NONE },
	// "sflush" (Straight Flush) runs on a Motorola 6800: not emulated
};

// cosmo: the screen 4 times as wide (MW8080BW_HPIXCOUNT * 4), the star RNG (cosmo_state::stars_*)
#define COSMO_W (HPIX * 4)
#define STAR_RNG_PERIOD ((1 << 17) - 1)

// colour overlays (MAME layouts, in the rotated view: 224 wide, 260 high)
typedef struct { int l, t, r, b; uint8_t cr, cg, cb; } ov_rect;
static const ov_rect ov_invaders[] = {
	{ 0, 0, 224, 260, 255, 255, 255 }, { 0, 184, 224, 240, 32, 255, 32 }, { 16, 240, 134, 260, 32, 255, 32 },
	{ 0, 32, 224, 62, 255, 32, 32 }, { 0, 0, 0, 0, 0, 0, 0 } };
static const ov_rect ov_galactic[] = {
	{ 0, 0, 224, 260, 0, 255, 102 }, { 0, 47, 224, 70, 255, 51, 38 }, { 0, 70, 224, 192, 255, 255, 51 },
	{ 0, 192, 224, 214, 51, 153, 255 }, { 0, 0, 0, 0, 0, 0, 0 } };
static const ov_rect ov_escmars[] = {
	{ 0, 0, 224, 40, 32, 255, 32 }, { 0, 40, 224, 180, 255, 128, 16 }, { 0, 180, 224, 240, 255, 32, 32 },
	{ 0, 240, 224, 260, 32, 255, 32 }, { 0, 0, 0, 0, 0, 0, 0 } };
static const struct { const char *set; const ov_rect *ov; } s_overlays[] = {
	{ "sitv1", ov_invaders }, { "sitv", ov_invaders }, { "invadrmr", ov_invaders }, { "invaderl", ov_invaders },
	{ "spcewars", ov_invaders }, { "spceking", ov_invaders }, { "sinvzen", ov_invaders }, { "ultrainv", ov_invaders },
	{ "jspecter", ov_invaders }, { "jspecter2", ov_invaders },
	{ "galactic", ov_galactic }, { "spacmiss", ov_galactic },
	{ "escmars", ov_escmars }, { "resclunar", ov_escmars },
};

// custom input bits (MAME invaders_state / invaders_clone_state control readers)
enum { CK_NONE, CK_P1, CK_CAB, CK_SICV, CK_PT2_1, CK_PT2_2 };

// ---- state ----
static const machine_t *s_m;
static i8080_t s_cpu;
static uint8_t *s_rom;
static uint32_t s_rom_size;
static const uint8_t *s_prom, *s_cloud;
static uint32_t s_prom_size;
static uint8_t s_ram[0x2000];
static uint8_t s_ram1800[0x800];   // darthvdr's RAM at 0x1800 (its video RAM, s_ram, is at 0x4000)
static uint8_t s_bank;             // invmulti bank latch
static eepser_t s_eeprom;          // invmulti 93C46 (8-bit)
static uint64_t s_cycles;          // CPU clocks since reset (the EEPROM's time)
static uint8_t s_colorram[0x800];   // m_scattered_colorram
static uint8_t s_colorram2[0x400];  // rollingc m_scattered_colorram2
static uint8_t s_zero[0x100];
static uint16_t s_shift_data;
static uint8_t s_shift_count;
static uint8_t s_int_enable;
static int s_line;
static int s_wd_count;
static uint8_t s_cloud_speed, s_cloud_pos;
static uint32_t s_rand;
static sia_latch s_latch;
static uint64_t s_frac;
static int s_afrac;
static uint8_t s_vbl;   // shuttlei: the screen's vblank
static uint8_t *s_stars;   // cosmo: the precalculated RNG (colour in d0-d5, enable in d7)
static struct { uint32_t rng_offs, origin, origin_frame, frame; uint8_t sidescroll, speed, pad[2]; } s_cos;
// invrvnge's sound board: the M6802 (1 MHz E clock), its internal RAM, the AY on the E clock
#define INV_SND_CLOCK 1000000
static m6800_t s_isnd;
static ay8910_t s_iay;
static uint8_t s_isnd_ram[0x80];
static const uint8_t *s_isnd_rom;
static struct { int64_t next_toggle; uint64_t frac; uint8_t sound_data, timer_state, pad[6]; } s_inv;
static int s_port_in[4], s_port_cab, s_port_contp[2], s_port_p2gate;
static int s_ck[4];
static uint32_t s_ck_mask[4];
static int s_ck_shift[4];
static uint8_t *s_overlay;   // palette index of a lit pixel, HPIX x VPIX (B&W screens)
// claybust_state: the gun latch (0 = none), its reset timer (CPU clock), the trigger's last level
static struct { uint16_t pos; uint8_t trig, pad; uint64_t off_at; } s_gun;
static int s_port_gunx, s_port_guny;

// snapshot for the renderer
typedef struct {
	uint8_t ram[0x2000];
	uint8_t colorram[0x800];
	uint8_t colorram2[0x400];
	sia_latch l;
	uint8_t cloud_pos;
	uint32_t star_origin;
} snap_t;
static snap_t *s_snap;

// ---- inputs ----
static int cab_cocktail(void)
{
	return s_port_cab >= 0 ? (int)(rbx_port_read(s_port_cab) & 1) : 0;
}

static uint32_t contp(int p, uint32_t width_mask)
{
	return s_port_contp[p] >= 0 ? rbx_port_read(s_port_contp[p]) & width_mask : 0;
}

static uint8_t port_in(int i)
{
	if (s_port_in[i] < 0)
		return 0;
	uint32_t v = rbx_port_read(s_port_in[i]);
	if (s_ck[i] != CK_NONE) {
		uint32_t w = s_ck_mask[i] >> s_ck_shift[i], c = 0;
		uint32_t cab = s_port_cab >= 0 ? rbx_port_read(s_port_cab) : 0;
		switch (s_ck[i]) {
		case CK_P1: c = contp(0, w); break;                                        // invaders_in1_control_r
		case CK_CAB: c = contp(cab_cocktail() ? 1 : 0, w); break;                  // invaders_in2_control_r
		case CK_SICV:                                                              // sicv_in2_control_r
			c = contp(cab_cocktail() ? 1 : 0, w) | (s_port_p2gate >= 0 ? rbx_port_read(s_port_p2gate) & w : 0);
			break;
		case CK_PT2_1: c = contp(0, w) | (contp(1, w) & ~cab); break;              // invadpt2_in1_control_r
		case CK_PT2_2: c = contp(1, w) | (contp(0, w) & ~cab); break;              // invadpt2_in2_control_r
		}
		v = (v & ~s_ck_mask[i]) | ((c << s_ck_shift[i]) & s_ck_mask[i]);
	}
	return (uint8_t)v;
}

static void latch_cab(void)
{
	switch (s_m->cab) {
	case CAB_PORT: s_latch.cab = (uint8_t)cab_cocktail(); break;
	case CAB_IN2_BIT2: s_latch.cab = (uint8_t)((port_in(2) >> 2) & 1); break;
	case CAB_IN2_BIT6: s_latch.cab = (uint8_t)((port_in(2) >> 6) & 1); break;
	default: s_latch.cab = 0; break;
	}
	s_latch.cab_invaders = (uint8_t)cab_cocktail();
	if (s_m->cab == CAB_COSMICMO)
		s_latch.cab_invaders = (uint8_t)((port_in(2) >> 2) & 1);
	else if (s_m->cab == CAB_NOFLIP)
		s_latch.cab_invaders = 0;
}

static void sound_w(int which, uint8_t data)
{
	latch_cab();
	sia_write(which, data, &s_latch);
}

// ---- MB14241 ----
static void shift_count_w(uint8_t d) { s_shift_count = (uint8_t)(~d & 7); }
static void shift_data_w(uint8_t d) { s_shift_data = (uint16_t)((s_shift_data >> 8) | ((uint16_t)d << 7)); }
static uint8_t shift_result_r(void) { return (uint8_t)((s_shift_data >> s_shift_count) & 0xff); }

static void watchdog_w(void) { s_wd_count = 0; }

// ---- I/O ----
static uint8_t io_r(void *u, uint8_t p)
{
	(void)u;
	switch (s_m->io) {
	case IO_COSMO:   // ports 0-2 only (no shifter)
		return p < 3 ? port_in(p) : 0;
	case IO_INVRVNGE:
		return p < 3 ? port_in(p) : p == 3 ? shift_result_r() : 0;
	case IO_CANE:
		return p == 1 ? port_in(1) : p == 3 ? shift_result_r() : 0;
	case IO_INVADERS: case IO_INVNOMB:
		switch (p & 7) {
		case 0: case 4: return port_in(0);
		case 1: case 5: return port_in(1);
		case 2: case 6: return port_in(2);
		default: return s_m->io == IO_INVADERS ? shift_result_r() : 0;
		}
	case IO_POLARIS:
		switch (p) {
		case 0: {
			uint8_t d = port_in(0);
			return s_latch.flip_screen ? d : (uint8_t)((d & 7) | (port_in(1) & 0xf8));
		}
		case 1: return port_in(1);
		case 2: return port_in(2);
		case 3: return shift_result_r();
		}
		return 0;
	case IO_SCHASERCV:
		if (p == 2) {
			uint8_t d = port_in(2);
			if (s_latch.flip_screen)
				return d;
			uint8_t in1 = port_in(1);
			return (uint8_t)((d & 0x89) | (in1 & 0x70) | (((in1 >> 3) & 1) << 1) | (((in1 >> 7) & 1) << 2));
		}
		break;
	case IO_INDIANBT: case IO_INDIANBTBR:
		if (p == 0 && s_m->io == IO_INDIANBT) {
			// protection / sound hardware check, by the address after the IN instruction
			switch (s_cpu.s.pc) {
			case 0x5fed: return 0x10;
			case 0x5ffc: return 0;
			}
			s_rand = s_rand * 1103515245u + 12345u;
			return (uint8_t)(s_rand >> 16);
		}
		if (p == 1) {
			uint8_t d = port_in(1);
			return s_latch.flip_screen ? (uint8_t)((d & 0x8f) | (port_in(2) & 0x70)) : d;
		}
		break;
	case IO_CRASHRD: case IO_STEELWKR:
		if (p == 0)
			return 0;
		break;
	case IO_SPCEWARLA:
		switch (p) {
		case 0: return port_in(0);
		case 1: return port_in(1);
		case 2: return port_in(2);
		case 6: return shift_result_r();
		}
		return 0;
	case IO_STARW1:
		return p == 1 ? port_in(1) : p == 2 ? port_in(2) : 0;
	case IO_ASTROPAL:
		switch (p & 7) {
		case 0: case 4: return port_in(0);
		case 1: case 5: return port_in(1);
		case 3: case 7: return port_in(3);
		}
		return 0;
	case IO_INVASION:
		return port_in(p & 3);
	case IO_ATTACKFC:
		return p == 0 ? port_in(0) : p == 3 ? shift_result_r() : 0;
	case IO_ATTACKFCU:
		return p == 1 ? port_in(0) : p == 3 ? shift_result_r() : 0;
	case IO_OZMAWARS:
		return p <= 2 ? port_in(p) : 0;
	case IO_VORTEX:   // A9 (A1 of the I/O) inverted
		if (p >= 8)
			return 0;
		switch (p & 3) {
		case 2: return port_in(0);
		case 3: return port_in(1);
		case 0: return port_in(2);
		default: return shift_result_r();
		}
	case IO_YOSAKDON:
		return p == 1 ? port_in(0) : p == 2 ? port_in(1) : 0;
	case IO_DARTHVDR:
		return p == 0 ? port_in(1) : p == 1 ? port_in(2) : 0;
	case IO_ROLLINGC:
		return p <= 2 ? port_in(p) : 0;
	case IO_MRAKER:
		return p >= 1 && p <= 3 ? port_in(p - 1) : 0;
	case IO_CLAYBUST:   // claybust_state::io_map (IN1 d0: gun_on_r)
		switch (p) {
		case 1: return (uint8_t)((port_in(1) & ~1) | (s_gun.pos ? 1 : 0));
		case 2: return (uint8_t)(s_gun.pos & 0xff);
		case 3: return shift_result_r();
		case 6: return (uint8_t)(s_gun.pos >> 8);
		}
		return 0;
	case IO_SHUTTLEI:   // shuttlei_state::io_map
		if (p == 0xfe)
			return port_in(0);
		if (p == 0xff) {   // port_ff_r (INPUTS d1: the screen's vblank)
			if (s_port_in[1] < 0)
				return 0;
			rbx_port_custom(s_port_in[1], 0x02, s_vbl ? 0x02 : 0);
			const uint8_t d = (uint8_t)rbx_port_read(s_port_in[1]);
			return s_latch.flip_screen ? (uint8_t)((d & 0x3b) | port_in(2)) : d;
		}
		return 0;
	case IO_SPACECOM:   // spacecom_state::io_map (IN2 d0: the screen's vblank)
		switch (p) {
		case 0x41: return port_in(0);
		case 0x42: return port_in(1);
		case 0x44: {
			uint8_t d = s_port_in[2] >= 0 ? (uint8_t)rbx_port_read(s_port_in[2]) : 0;
			return (uint8_t)((d & ~1) | (s_line >= VBSTART ? 1 : 0));
		}
		}
		return 0;
	case IO_ORBITE:
		switch (p) {
		case 0x08: return shift_result_r();
		case 0x66: return port_in(0);
		case 0x76: return port_in(1);
		case 0x7a: return port_in(2);
		}
		return 0;
	case IO_LRESCUEM2:
		if (p == 3)
			return 0;
		break;
	}
	switch (p) {
	case 0: return port_in(0);
	case 1: return port_in(1);
	case 2: return port_in(2);
	case 3: return shift_result_r();
	}
	return 0;
}

static void io_w(void *u, uint8_t p, uint8_t d)
{
	(void)u;
	switch (s_m->io) {
	case IO_COSMO:
		switch (p) {
		case 3: sound_w(1, d); break;
		case 5: sound_w(2, (uint8_t)(d ^ 0x20)); break;   // cosmo_state::sh_port_2_w: inverted flip screen bit
		case 6: watchdog_w(); break;
		}
		return;
	case IO_CANE:
		switch (p) {
		case 1: shift_count_w(d); break;
		case 2: shift_data_w(d); break;
		case 3: sound_w(1, d); break;   // cane_audio_device::sh_port_1_w
		case 4: watchdog_w(); break;
		case 5: sound_w(2, d); break;   // music_w
		}
		return;
	case IO_INVRVNGE:
		switch (p) {
		case 2: shift_count_w(d); break;
		case 3: s_inv.sound_data = d; break;   // port03_w
		case 4: shift_data_w(d); break;
		case 5:   // port05_w: d4 screen red, d5 flip screen (cocktail)
			s_latch.screen_red = (uint8_t)((d >> 4) & 1);
			s_latch.flip_screen = (uint8_t)(((d >> 5) & 1) & cab_cocktail());
			break;
		case 6: watchdog_w(); break;
		}
		return;
	case IO_INVADERS: case IO_INVNOMB:
		switch (p & 7) {
		case 2: if (s_m->io == IO_INVADERS) shift_count_w(d); break;
		case 3: sound_w(1, d); break;
		case 4: if (s_m->io == IO_INVADERS) shift_data_w(d); break;
		case 5: sound_w(2, d); break;
		case 6: watchdog_w(); break;
		}
		return;
	case IO_POLARIS:
		switch (p) {
		case 0: shift_count_w(d); break;
		case 2: sound_w(1, d); break;
		case 3: shift_data_w(d); break;
		case 4: sound_w(2, d); break;
		case 5: watchdog_w(); break;
		case 6: sound_w(3, d); break;
		}
		return;
	case IO_LRESCUEM2:
		if (p == 3) sound_w(1, d);
		else if (p == 5) sound_w(2, d);
		return;
	case IO_SPCEWARLA:
		switch (p) {
		case 0x04: sound_w(1, d); break;
		case 0x05: sound_w(2, d); break;
		case 0x06: watchdog_w(); break;
		case 0x08: shift_count_w(d); break;
		case 0x0c: shift_data_w(d); break;
		}
		return;
	case IO_STARW1:
		switch (p) {
		case 4: sound_w(1, d); break;
		case 5: sound_w(2, d); break;
		case 6: watchdog_w(); break;
		}
		return;
	case IO_ASTROPAL: case IO_INVASION:
		switch (p & 7) {
		case 3: sound_w(1, d); break;
		case 5: sound_w(2, d); break;
		case 6: watchdog_w(); break;
		}
		return;
	case IO_ATTACKFC: case IO_ATTACKFCU:
		if (p == 3) shift_data_w(d);
		else if (p == 7) shift_count_w(d);
		return;
	case IO_OZMAWARS:
		switch (p) {
		case 3: sound_w(1, d); break;
		case 4: sound_w(3, d); break;
		case 5: sound_w(2, d); break;
		case 6: watchdog_w(); break;
		}
		return;
	case IO_VORTEX:
		switch (p) {
		case 0: shift_count_w(d); break;
		case 1: sound_w(1, d); break;
		case 6: shift_data_w(d); break;
		case 7: sound_w(2, d); break;
		case 4: watchdog_w(); break;
		}
		return;
	case IO_YOSAKDON:
		if (p == 3) sound_w(1, d);
		else if (p == 5) sound_w(2, d);
		return;
	case IO_DARTHVDR:
		if (p == 0)   // darthvdr_00_w
			s_latch.flip_screen = (uint8_t)(d & 1 & cab_cocktail());
		else if (p == 8)
			sound_w(1, d);
		return;
	case IO_ROLLINGC:
		if (p == 0) sound_w(3, d);   // rollingc_sh_port_w
		else if (p == 3) sound_w(1, d);
		else if (p == 5) sound_w(2, d);
		return;
	case IO_MRAKER:
		if (p == 0)   // mraker_sh_port1_w
			s_latch.flip_screen = d & 1;
		return;
	case IO_CLAYBUST:
		if (p == 1) shift_count_w(d);
		else if (p == 2) shift_data_w(d);
		else if (p == 4) watchdog_w();
		return;
	case IO_SHUTTLEI:
		if (p == 0xfd) sound_w(1, d);
		else if (p == 0xfe) sound_w(2, d);
		else if (p == 0xff)   // port_ff_w: the flip while player 2 plays a cocktail cabinet
			s_latch.flip_screen = (uint8_t)(((d >> 2) & 1) & cab_cocktail());
		return;
	case IO_SPACECOM:
		if (p == 0x42) sound_w(1, d);
		else if (p == 0x44) sound_w(2, d);
		return;
	case IO_ORBITE:
		if (p == 0x06) watchdog_w();
		else if (p == 0x20) shift_count_w(d);
		else if (p == 0x40) shift_data_w(d);
		return;
	default:
		break;
	}
	switch (p) {
	case 0: if (s_m->io == IO_LUPIN3) sound_w(3, d); break;
	case 1: if (s_m->io == IO_BALLBOMB) sound_w(3, d); break;
	case 2: shift_count_w(d); break;
	case 3: sound_w(1, d); break;
	case 4: shift_data_w(d); break;
	case 5: sound_w(2, d); break;
	case 6:
		if (s_m->io == IO_INVADPT2 || s_m->io == IO_SCHASER || s_m->io == IO_CRASHRD)
			watchdog_w();
		break;
	case 7: if (s_m->io == IO_INDIANBT) sound_w(3, d); break;
	}
}

// ---- invrvnge's sound board ----
static uint8_t isnd_read(void *u, uint16_t a)
{
	(void)u;
	if (a < 0x80)
		return s_isnd_ram[a];
	if (a == 0xa001)
		return ay8910_data_r(&s_iay);
	return 0;
}

static void isnd_write(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	if (a < 0x80)
		s_isnd_ram[a] = d;
	else if (a == 0xa002)   // data_address_w: offset 0 the data, 1 the address
		ay8910_data_w(&s_iay, d);
	else if (a == 0xa003)
		ay8910_address_w(&s_iay, d);
}

static uint8_t isnd_port_a(void *u) { (void)u; return (uint8_t)(s_inv.sound_data >> 1); }
static uint8_t isnd_port_b(void *u) { (void)u; return 0xff; }

static void isnd_pages(void)
{
	for (int p = 0; p < 256; p++) {
		const uint32_t a = (uint32_t)p << 8;
		s_isnd.rpage[p] = a >= 0xc000 ? s_isnd_rom + (a & 0xe000) + (a & 0x7ff) : NULL;
		s_isnd.wpage[p] = NULL;
	}
}

static void isnd_reset(void)
{
	m6800_init(&s_isnd);
	s_isnd.read = isnd_read;
	s_isnd.write = isnd_write;
	isnd_pages();
	m6800_reset(&s_isnd);
	s_isnd.cycles = 0;
	ay8910_reset(&s_iay);
	memset(s_isnd_ram, 0, sizeof(s_isnd_ram));
	memset(&s_inv, 0, sizeof(s_inv));
	s_inv.next_toggle = 256;
}

// one half line: the M6802 with the NMI timer (E clock / 256, toggled), the AY over the same clocks, one output sample
static int16_t isnd_half(void)
{
	const int n = rbx_line_cycles(&s_inv.frac, INV_SND_CLOCK, LINE_RATE * 2, 1000);
	const int64_t end = s_isnd.cycles + n;
	while (s_inv.next_toggle <= end) {
		m6800_run_until(&s_isnd, s_inv.next_toggle);
		s_inv.timer_state ^= 1;
		m6800_set_nmi(&s_isnd, s_inv.timer_state);
		s_inv.next_toggle += 256;
	}
	m6800_run_until(&s_isnd, end);
	int32_t buf[16] = { 0 };   // (ay8910_render adds to the buffer)
	const int k = ay8910_render(&s_iay, (uint32_t)n, buf, 16);
	int32_t acc = 0;
	for (int i = 0; i < k; i++)
		acc += buf[i];
	acc = k ? acc / k : 0;
	return (int16_t)(acc > 32767 ? 32767 : acc < -32768 ? -32768 : acc);
}

// ---- memory ----
static void build_pages(void);

static uint8_t mem_r(void *u, uint16_t a)
{
	(void)u;
	if (s_m->map == MAP_COSMO) {   // stars_r: 6 bits from the RNG
		if (a != 0x5800)
			return 0;
		const uint8_t rng = (uint8_t)~s_stars[s_cos.rng_offs];
		s_cos.rng_offs = (uint32_t)(((uint64_t)s_cos.rng_offs + s_cos.frame) % STAR_RNG_PERIOD);
		return rng & 0x3f;
	}
	if (s_m->map == MAP_INVMULTI && (a & 0xe000) == 0x6000)   // eeprom_r
		return (uint8_t)eepser_do_read_93cxx(&s_eeprom, (int64_t)s_cycles);
	if (s_m->map == MAP_ROLLINGC) {   // scattered_colorram_r / scattered_colorram2_r
		uint16_t o = a & 0x1fff, i = (uint16_t)((o & 0x1f) | ((o & 0x1f00) >> 3));
		if ((a & 0xe000) == 0xa000)
			return s_colorram[i];
		if ((a & 0xe000) == 0xe000)
			return s_colorram2[i];
		return 0;
	}
	if (s_m->map == MAP_SCHASER && a >= 0xc000 && a < 0xe000) {
		uint16_t o = a - 0xc000;
		return s_colorram[(o & 0x1f) | ((o & 0x1f80) >> 2)];
	}
	return 0;   // unmapped
}

static void mem_w(void *u, uint16_t a, uint8_t d)
{
	(void)u;
	switch (s_m->map) {
	case MAP_SMALL:
		if ((a & 0xe000) == 0x2000)
			s_ram[a & 0x1fff] = d;
		return;
	case MAP_COSMO:
		if ((a & 0xe000) == 0x2000)
			s_ram[a & 0x1fff] = d;
		else if (a == 0x5800) {   // stars_w
			s_cos.sidescroll = d & 0x08;
			s_cos.speed = d & 0x07;
		} else if ((a & 0xfc00) == 0x5c00)
			s_colorram[a & 0x3ff] = d;
		return;
	case MAP_ROLLINGC: {
		uint16_t o = a & 0x1fff, i = (uint16_t)((o & 0x1f) | ((o & 0x1f00) >> 3));
		if ((a & 0xe000) == 0x2000)
			s_ram[o] = d;
		else if ((a & 0xe000) == 0xa000)
			s_colorram[i] = d;
		else if ((a & 0xe000) == 0xe000)
			s_colorram2[i] = d;
		return;
	}
	case MAP_SHUTTLEI:   // RAM 2000-3fff; share1 at 4000-43ff and 6000-63ff
		if ((a & 0xe000) == 0x2000)
			s_ram[a & 0x1fff] = d;
		else if ((a & 0xfc00) == 0x4000 || (a & 0xfc00) == 0x6000)
			s_ram1800[a & 0x3ff] = d;
		return;
	case MAP_DARTHVDR:
		if (a >= 0x1800 && a < 0x2000)
			s_ram1800[a & 0x7ff] = d;
		else if ((a & 0xe000) == 0x4000)
			s_ram[a & 0x1fff] = d;
		return;
	case MAP_INVMULTI:
		if ((a & 0x6000) == 0x2000)
			s_ram[a & 0x1fff] = d;
		else if ((a & 0xe000) == 0x6000) {   // eeprom_w: d0 DI, d6 CS, d4 CLK
			eepser_di_write(&s_eeprom, d & 1);
			eepser_cs_write(&s_eeprom, (d >> 6) & 1, (int64_t)s_cycles);
			eepser_clk_write(&s_eeprom, (d >> 4) & 1, (int64_t)s_cycles);
		} else if ((a & 0xe000) == 0xe000) {   // bank_w: bitswap<3>(data, 6, 4, 0)
			s_bank = (uint8_t)(((d >> 6) & 1) << 2 | ((d >> 4) & 1) << 1 | (d & 1));
			build_pages();
		}
		return;
	}
	if (s_m->map == MAP_MW)
		a &= 0x7fff;
	if ((a & 0xe000) == 0x2000 || (s_m->map == MAP_MW && (a & 0xe000) == 0x6000)) {
		s_ram[a & 0x1fff] = d;
		return;
	}
	if (s_m->map == MAP_SCHASER && a >= 0xc000 && a < 0xe000) {
		uint16_t o = a - 0xc000;
		s_colorram[(o & 0x1f) | ((o & 0x1f80) >> 2)] = d;
	}
}

static void build_pages(void)
{
	for (int p = 0; p < 256; p++) {
		uint32_t a = (uint32_t)p << 8;
		const uint8_t *pg = NULL;
		if (s_m->map == MAP_COSMO) {   // ROM 0000-1fff, RAM 2000-3fff, ROM 4000-57ff, stars 5800, colour RAM 5c00-5fff
			s_cpu.rpage[p] = a < 0x2000 ? s_rom + a : a < 0x4000 ? s_ram + (a - 0x2000) : a < 0x5800 ? s_rom + a :
			                 a == 0x5800 ? NULL : (a & 0xfc00) == 0x5c00 ? s_colorram + (a & 0x3ff) : s_zero;
			continue;
		}
		if (s_m->map == MAP_SMALL) {   // yosakdon: ROM 0000-1fff, RAM 2000-3fff, nothing else
			s_cpu.rpage[p] = a < 0x2000 ? s_rom + a : a < 0x4000 ? s_ram + (a - 0x2000) : s_zero;
			continue;
		}
		if (s_m->map == MAP_ROLLINGC) {   // ROM 0000-1fff, RAM, ROM 4000-5fff, colour RAMs a000 / e000
			uint32_t t = a & 0xe000;
			s_cpu.rpage[p] = a < 0x2000 ? s_rom + a : a < 0x4000 ? s_ram + (a - 0x2000) : a < 0x6000 ? s_rom + a :
			                 (t == 0xa000 || t == 0xe000) ? NULL : s_zero;
			continue;
		}
		if (s_m->map == MAP_SHUTTLEI) {
			s_cpu.rpage[p] = a < 0x2000 ? s_rom + a : a < 0x4000 ? s_ram + (a - 0x2000) :
			                 ((a & 0xfc00) == 0x4000 || (a & 0xfc00) == 0x6000) ? s_ram1800 + (a & 0x300) : s_zero;
			continue;
		}
		if (s_m->map == MAP_DARTHVDR) {
			s_cpu.rpage[p] = a < 0x1800 ? s_rom + a : a < 0x2000 ? s_ram1800 + (a - 0x1800) :
			                 (a & 0xe000) == 0x4000 ? s_ram + (a - 0x4000) : s_zero;
			continue;
		}
		if (s_m->map == MAP_INVMULTI) {   // banks of 0x4000 bytes, mirror 0x8000
			uint32_t m = a & 0x7fff;
			if (m < 0x2000)
				pg = s_rom + (uint32_t)s_bank * 0x4000 + m;
			else if (m < 0x4000)
				pg = s_ram + (m - 0x2000);
			else if (m < 0x6000)
				pg = s_rom + 0x2000 + (uint32_t)s_bank * 0x4000 + (m - 0x4000);
			else
				pg = a >= 0xe000 ? s_zero : NULL;   // (0x6000-0x7fff: the EEPROM; 0xe000: write only)
			s_cpu.rpage[p] = pg;
			continue;
		}
		uint32_t m = s_m->map == MAP_MW ? (a & 0x7fff) : a;
		uint32_t rom_end = s_m->map == MAP_ESCMARS ? 0x5800 : 0x6000;
		if (m < 0x2000)
			pg = s_rom + m;
		else if (m < 0x4000)
			pg = s_ram + (m - 0x2000);
		else if (m < rom_end)
			pg = s_rom + m;
		else if (s_m->map == MAP_MW && m < 0x8000)
			pg = s_ram + (m - 0x6000);
		else if (!(s_m->map == MAP_SCHASER && m >= 0xc000 && m < 0xe000))
			pg = s_zero;
		s_cpu.rpage[p] = pg;
	}
}

// ---- interrupts (mw8080bw_state::interrupt_trigger / interrupt_vector) ----
static uint8_t vpos_to_counter(int vpos)
{
	return (uint8_t)(vpos >= VBSTART ? vpos - VBSTART + VCOUNTER_START_VBLANK : vpos + VCOUNTER_START_NO_VBLANK);
}

static uint8_t irq_ack(void *u, int line)
{
	(void)u;
	if (line != I8080_INTR_LINE)
		return 0xff;
	if (s_m->irq == IRQ_VBLANK_RST7) {   // darthvdr_interrupt_vector
		i8080_set_input(&s_cpu, I8080_INTR_LINE, 0);
		return 0xff;
	}
	uint8_t counter = vpos_to_counter(s_line);
	uint8_t vector = (uint8_t)(0xc7 | ((counter & 0x40) >> 2) | ((~counter & 0x40) >> 3));
	i8080_set_input(&s_cpu, I8080_INTR_LINE, 0);
	return vector;
}

static void inte_w(void *u, int state) { (void)u; s_int_enable = (uint8_t)state; }

// ---- video ----
static inline void put(uint16_t *bm, int flip, int row, int x, uint16_t c)
{
	if (flip)
		bm[(VPIX - 1 - row) * HPIX + (HPIX - 1 - x)] = c;
	else
		bm[row * HPIX + x] = c;
}

static void render_bw(const snap_t *s, int offset4)
{
	// mw8080bw / invaders: video RAM is read every 8 pixels starting with pixel 4
	uint16_t *bm = rbx_video.bitmap;
	int flip = offset4 ? s->l.flip_screen : 0;   // screen_update_mw8080bw has no flip
	for (int row = 0; row < VPIX; row++) {
		const uint8_t *src = s->ram + ((row + VCOUNTER_START_NO_VBLANK) << 5);
		for (int x = 0; x < 4; x++)
			put(bm, flip, row, x, 0);
		for (int col = 0; col < 32; col++) {
			uint8_t d = src[col];
			for (int b = 0; b < 8; b++) {
				int x = 4 + col * 8 + b;
				put(bm, flip, row, x, (d >> b) & 1 ? (s_overlay ? s_overlay[row * HPIX + x] : 1) : 0);
			}
		}
	}
}

static void render_clone(const snap_t *s)
{
	uint16_t *bm = rbx_video.bitmap;
	int flip = s->l.flip_screen;
	const uint8_t *prom = s_prom;
	const uint8_t *cmap = prom ? prom + (s->l.color_map && s_prom_size >= 0x800 ? 0x400 : 0) : NULL;
	int clear = 0;
	switch (s_m->screen) {
	case SCR_BALLBOMB: case SCR_SCHASERCV: clear = 2; break;
	case SCR_ROLLINGC: clear = 0; break;
	case SCR_SCHASER: clear = s->l.schaser_bg_disable ? 0 : 2; break;
	case SCR_POLARIS: clear = 6; break;
	}
	for (int offs = VCOUNTER_START_NO_VBLANK << 5; offs < 0x2000; offs++) {
		int y = offs >> 5, row = y - VCOUNTER_START_NO_VBLANK;
		uint8_t x = (uint8_t)(offs << 3);
		uint8_t data = s->ram[offs];
		int caddr = (offs >> 8 << 5) | (offs & 0x1f);
		uint8_t scat = s->colorram[(offs & 0x1f) | ((offs & 0x1f80) >> 2)];
		int fore = 0, back = 0;
		switch (s_m->screen) {
		case SCR_INVADPT2:
			fore = s->l.screen_red ? 1 : (cmap ? cmap[caddr] & 7 : 7);
			break;
		case SCR_BALLBOMB:
			fore = s->l.screen_red ? 1 : (cmap ? cmap[caddr] & 7 : 7);
			back = 2;
			break;
		case SCR_SCHASER:
			fore = scat & 7;
			if (!s->l.schaser_bg_disable) {
				uint8_t bd = prom ? prom[caddr] : 0;
				back = ((bd & 0x0c) == 0x0c && s->l.schaser_bg_select) ? 4 : 2;
			}
			break;
		case SCR_SCHASERCV:
			fore = scat & 7;
			back = 2;
			break;
		case SCR_INDIANBT:
			fore = cmap ? cmap[caddr] & 7 : 7;
			break;
		case SCR_LUPIN3:
			fore = ~scat & 7;
			break;
		case SCR_ORBITE:   // screen_update_orbite
			fore = scat & 7;
			break;
		case SCR_ROLLINGC: {
			int i2 = (offs & 0x1f) | ((offs & 0x1f00) >> 3);
			fore = s->colorram[i2] & 0x0f;
			back = s->colorram2[i2] & 0x0f;
			break;
		}
		case SCR_POLARIS: {
			uint8_t pm = prom ? prom[caddr] : 0;
			back = (pm & 1) ? 6 : 2;
			fore = ~scat & 7;
			uint8_t cloud_y = (uint8_t)(y - s->cloud_pos);
			if (!((pm & 0x08) || cloud_y >= 64) && s_cloud) {
				for (int i = 0; i < 8; i++) {
					int color;
					if (data & 1)
						color = fore;
					else {
						int bit = 1 << (~x & 3);
						int co = ((x >> 2) & 3) | ((~cloud_y & 0x3f) << 2);
						color = (s_cloud[co] & bit) ? 7 : back;
					}
					put(bm, flip, row, x, (uint16_t)color);
					x++;
					data >>= 1;
				}
				continue;
			}
			break;
		}
		}
		for (int i = 0; i < 8; i++) {
			put(bm, flip, row, x + i, (uint16_t)((data >> i) & 1 ? fore : back));
		}
	}
	for (int row = 0; row < VPIX; row++)
		for (int x = 256; x < HPIX; x++)
			put(bm, flip, row, x, (uint16_t)clear);
}

static void render_vortex(const snap_t *s)
{
	// screen_update_vortex: the colour of 8 pixels from bit 0 of the next byte (green / red) and x bit 5 (blue)
	uint16_t *bm = rbx_video.bitmap;
	int flip = s->l.flip_screen;
	for (int row = 0; row < VPIX; row++) {
		int y = row + VCOUNTER_START_NO_VBLANK;
		for (int x = 0; x < 4; x++)
			put(bm, flip, row, x, 0);
		for (int col = 0; col < 32; col++) {
			int offs = (y << 5) | col, x0 = col * 8 + 4;
			uint8_t d = s->ram[offs];
			uint16_t c = (uint16_t)(8 + ((s->ram[(offs + 1) & 0x1fff] & 1) << 1) + ((x0 >> 5) & 1));
			for (int b = 0; b < 8; b++)
				put(bm, flip, row, x0 + b, (d >> b) & 1 ? c : 0);
		}
	}
}

static void render_spacecom(const snap_t *s)
{
	// screen_update_spacecom: 256 x 224 from 0x2400, LSB first; the flip mirrors each 8-pixel group only (as MAME)
	uint16_t *bm = rbx_video.bitmap;
	const int flipx = s->l.flip_screen ? 7 : 0;
	for (int offs = 0; offs < 0x1c00; offs++) {
		uint8_t d = s->ram[offs + 0x400];
		uint16_t *p = bm + (offs >> 5) * 256 + ((offs & 0x1f) << 3);
		for (int i = 0; i < 8; i++)
			p[i ^ flipx] = (uint16_t)((d >> i) & 1);
	}
}

static void render_shuttlei(const snap_t *s)
{
	// screen_update_shuttlei: 256 x 192 from main_ram, MSB first; the flip turns the screen around
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s->l.flip_screen;
	for (int offs = 0; offs < 0x1800; offs++) {
		const int y = offs >> 5, x = (offs & 31) << 3;
		const uint8_t data = s->ram[offs];
		for (int i = 0; i < 8; i++) {
			const uint16_t c = (uint16_t)((data >> (7 - i)) & 1);
			if (flip)
				bm[(SH_VIS - 1 - y) * pitch + 255 - (x | i)] = c;
			else
				bm[y * pitch + (x | i)] = c;
		}
	}
}

static void render_cosmo(const snap_t *s)
{
	// cosmo_state::screen_update: each pixel 4 wide, the colour from the colour RAM; the stars where the pixel is black
	uint16_t *bm = rbx_video.bitmap;
	const int pitch = rbx_video.pitch, flip = s->l.flip_screen;
	for (int row = 0; row < VPIX; row++) {   // (columns the characters miss: black, the other bitmap in MAME)
		uint16_t *d = bm + row * pitch;
		for (int x = 0; x < 16; x++)
			d[x] = d[COSMO_W - 16 + x] = 0;
	}
	for (int offs = VCOUNTER_START_NO_VBLANK << 5; offs < 0x2000; offs++) {
		const int row = (offs >> 5) - VCOUNTER_START_NO_VBLANK, x = (offs & 0x1f) << 5;
		const uint8_t data = s->ram[offs];
		const uint16_t fore = (uint16_t)(s->colorram[(offs >> 8 << 5) | (offs & 0x1f)] & 7);
		uint16_t *d = flip ? bm + (VPIX - 1 - row) * pitch + (COSMO_W - 1 - x) : bm + row * pitch + x;
		const int step = flip ? -1 : 1;
		for (int i = 0; i < 8; i++) {
			const uint16_t c = (data >> i) & 1 ? fore : 0;
			for (int k = 0; k < 4; k++, d += step)
				*d = c;
		}
	}
	int bright = 0;   // (carried from row to row: the odd rows keep it over their first 16 pixels)
	for (int y = 0; y < VPIX; y++) {   // stars_draw_row (1024 pixels, the brightness flag toggled where no star)
		uint32_t so = (uint32_t)(((uint64_t)s->star_origin + (uint32_t)y * 1024) % STAR_RNG_PERIOD);
		uint16_t *d = bm + y * pitch;
		for (int x = 0; x < 1024; x++) {
			if ((y & 1) ? (x & 31) > 15 : (x & 31) < 16)
				bright = 0;
			const uint8_t star = s_stars[so];
			if (++so == STAR_RNG_PERIOD)
				so = 0;
			if (star & 0x80) {
				if (d[x] == 0)
					d[x] = (uint16_t)((bright ? star & 0x3f : star & 0x0f) + 8);
			} else
				bright ^= 1;
		}
	}
}

static void si_render(void)
{
	const snap_t *s = s_snap;
	if (s_m->screen == SCR_COSMO)
		render_cosmo(s);
	else if (s_m->screen == SCR_SHUTTLEI)
		render_shuttlei(s);
	else if (s_m->screen == SCR_SPACECOM)
		render_spacecom(s);
	else if (s_m->screen == SCR_VORTEX)
		render_vortex(s);
	else if (s_m->screen == SCR_MW)
		render_bw(s, 0);
	else if (s_m->screen == SCR_INVADERS)
		render_bw(s, 1);
	else
		render_clone(s);
}

static void vblank_capture(void)
{
	rbx_video_wait_idle();
	memcpy(s_snap->ram, s_ram, sizeof(s_ram));
	if (s_m->map == MAP_SCHASER || s_m->map == MAP_ROLLINGC)
		memcpy(s_snap->colorram, s_colorram, sizeof(s_colorram));
	if (s_m->map == MAP_ROLLINGC)
		memcpy(s_snap->colorram2, s_colorram2, sizeof(s_colorram2));
	if (s_m->map == MAP_COSMO) {
		memcpy(s_snap->colorram, s_colorram, 0x400);
		if (s_cos.frame != s_cos.origin_frame) {   // stars_update_origin
			int64_t total = (int64_t)(2 - s_cos.speed + (s_cos.sidescroll ? 4096 : 0)) *
			                (int64_t)(s_cos.frame - s_cos.origin_frame);
			while (total < 0)
				total += STAR_RNG_PERIOD;
			s_cos.origin = (uint32_t)(((uint64_t)s_cos.origin + (uint64_t)total) % STAR_RNG_PERIOD);
			s_cos.origin_frame = s_cos.frame;
		}
		s_snap->star_origin = s_cos.origin;
	}
	s_snap->l = s_latch;
	s_snap->cloud_pos = s_cloud_pos;
	rbx_video_frame_done();
}

static void setup_palette(const rbx_game *g)
{
	for (int i = 0; i < rbx_video.palette_size; i++)
		rbx_video.palette[i] = 0;
	for (int i = 0; i < 8; i++) {
		int r = i & 1, gg, b;
		if (s_m->pal == PAL_RGB) { gg = (i >> 1) & 1; b = (i >> 2) & 1; }
		else { gg = (i >> 2) & 1; b = (i >> 1) & 1; }   // RBG_3BIT
		rbx_video.palette[i] = (uint32_t)((r ? 0xff0000 : 0) | (gg ? 0xff00 : 0) | (b ? 0xff : 0));
	}
	if (s_m->pal == PAL_BW) {
		rbx_video.palette[0] = 0;
		rbx_video.palette[1] = 0xffffff;
	}
	if (s_m->pal == PAL_ROLLINGC) {   // rollingc_palette: 3-bit + intensity, pens 5 and 6 as MAME sets them
		for (int i = 0; i < 8; i++) {
			uint32_t r = (i >> 2) & 1, gg = (i >> 1) & 1, b = i & 1;
			rbx_video.palette[i] = (r ? 0x7f0000u : 0) | (gg ? 0x7f00u : 0) | (b ? 0x7fu : 0);
			rbx_video.palette[i | 8] = (r ? 0xff0000u : 0) | (gg ? 0xff00u : 0) | (b ? 0xffu : 0);
		}
		rbx_video.palette[5] = 0xff0080;
		rbx_video.palette[6] = 0xff8000;
	}
	if (s_m->pal == PAL_COSMO) {   // cosmo_state::palette_init: the stars' 64 pens, 2 bits per colour
		static const uint8_t starmap[4] = { 0, 80, 80, 255 };
		for (int i = 0; i < 64; i++) {
			const uint32_t r = starmap[((i >> 4) & 1) << 1 | ((i >> 1) & 1)];
			const uint32_t gg = starmap[((i >> 5) & 1) << 1 | (i & 1)];
			const uint32_t b = starmap[((i >> 3) & 1) << 1 | ((i >> 2) & 1)];
			rbx_video.palette[8 + i] = r << 16 | gg << 8 | b;
		}
	}
	if (s_m->screen == SCR_VORTEX) {   // pens 8-11: red, magenta, green, cyan
		rbx_video.palette[8] = 0xff0000;
		rbx_video.palette[9] = 0xff00ff;
		rbx_video.palette[10] = 0x00ff00;
		rbx_video.palette[11] = 0x00ffff;
	}
	// colour overlay: the lit pixels take the colour of the overlay rectangle over them (multiply blend on white)
	const ov_rect *ov = NULL;
	for (size_t i = 0; i < sizeof(s_overlays) / sizeof(s_overlays[0]); i++)
		if (!strcmp(s_overlays[i].set, g->set))
			ov = s_overlays[i].ov;
	if (!ov || (s_m->screen != SCR_MW && s_m->screen != SCR_INVADERS))
		return;
	s_overlay = (uint8_t *)malloc(HPIX * VPIX);
	if (!s_overlay)
		return;
	int n = 0;
	for (; ov[n].r; n++)
		rbx_video.palette[8 + n] = (uint32_t)(ov[n].cr << 16 | ov[n].cg << 8 | ov[n].cb);
	for (int row = 0; row < VPIX; row++)
		for (int x = 0; x < HPIX; x++) {
			// ROT270: view x = native row, view y = HPIX - 1 - native x
			int vx = row, vy = HPIX - 1 - x;
			uint8_t c = 0;   // outside every rectangle: black (multiply with nothing)
			for (int k = 0; k < n; k++)
				if (vx >= ov[k].l && vx < ov[k].r && vy >= ov[k].t && vy < ov[k].b)
					c = (uint8_t)(8 + k);
			s_overlay[row * HPIX + x] = c;
		}
}

// ---- machine ----
static const machine_t *find_machine(const char *name)
{
	for (size_t i = 0; i < sizeof(s_machines) / sizeof(s_machines[0]); i++)
		if (!strcmp(s_machines[i].name, name))
			return &s_machines[i];
	return NULL;
}

static void machine_reset(void)
{
	i8080_reset(&s_cpu);
	i8080_set_input(&s_cpu, I8080_INTR_LINE, 0);
	s_shift_data = 0;
	s_shift_count = 0;
	s_wd_count = 0;
	s_cycles = 0;
	memset(&s_gun, 0, sizeof(s_gun));
	if (s_m->map == MAP_INVMULTI) {   // machine_start: bank 0
		s_bank = 0;
		build_pages();
	}
	uint8_t cab = s_latch.cab, cabi = s_latch.cab_invaders;
	memset(&s_latch, 0, sizeof(s_latch));
	s_latch.cab = cab;
	s_latch.cab_invaders = cabi;
	sia_reset();
}

static void si_reset(void)
{
	memset(s_ram, 0, sizeof(s_ram));
	memset(s_ram1800, 0, sizeof(s_ram1800));
	memset(s_colorram2, 0, sizeof(s_colorram2));
	memset(s_colorram, 0, sizeof(s_colorram));
	i8080_init(&s_cpu, 0);
	s_int_enable = 1;   // mw8080bw_state: m_int_enable(true)
	s_cloud_speed = s_cloud_pos = 0;
	s_frac = 0;
	s_afrac = 0;
	s_line = 0;
	s_rand = 1;
	memset(&s_cos, 0, sizeof(s_cos));
	s_cos.speed = 3;   // (cosmo_state::stars_init)
	if (s_m->io == IO_INVRVNGE)
		isnd_reset();
	machine_reset();
}

static void si_exit(void);

static void find_custom(const rbx_game *g, int i, int kind)
{
	s_ck[i] = CK_NONE;
	if (s_port_in[i] < 0)
		return;
	const rbx_ipt_port *p = &g->ports[s_port_in[i]];
	for (int f = p->first; f < p->first + p->count; f++) {
		const rbx_ipt_field *fd = &g->fields[f];
		if (fd->type == RBX_IPT_CUSTOM && fd->mask != 0xff) {
			s_ck[i] = kind;
			s_ck_mask[i] = fd->mask;
			int sh = 0;
			while (!((fd->mask >> sh) & 1))
				sh++;
			s_ck_shift[i] = sh;
		}
	}
}

static int si_init(const rbx_game *g)
{
	s_m = find_machine(g->machine);
	if (!s_m) {
		rbx_fail("%s: machine %s is not emulated", g->set, g->machine);
		return -1;
	}
	s_rom = rbx_region("maincpu", &s_rom_size);
	if (!s_rom || s_rom_size < 0x10000) {
		rbx_fail("%s: ROM regions missing", g->set);
		return -1;
	}
	if (!strcmp(g->set, "attackfc")) {   // init_attackfc: swap A8 / A9
		for (uint32_t i = 0; i + 0x400 <= s_rom_size; i += 0x400)
			for (uint32_t j = 0; j < 0x100; j++) {
				uint8_t t = s_rom[i + 0x100 + j];
				s_rom[i + 0x100 + j] = s_rom[i + 0x200 + j];
				s_rom[i + 0x200 + j] = t;
			}
	} else if (!strcmp(g->set, "vortex")) {   // init_vortex: A0 A3 A9 (A3 A9 from 0x6000) inverted
		uint8_t *buf = (uint8_t *)malloc(s_rom_size);
		if (!buf) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		for (uint32_t x = 0; x < s_rom_size; x++)
			buf[x ^ ((x & 0xe000) < 0x6000 ? 0x0209u : 0x0208u)] = s_rom[x];
		memcpy(s_rom, buf, s_rom_size);
		free(buf);
	} else if (!strcmp(g->set, "spacecom")) {   // init_spacecom: bad byte, should be push a at RST 10h
		s_rom[0x10] = 0xf5;
	} else if (s_m->map == MAP_INVMULTI) {   // init_invmulti: unscramble user1 into maincpu
		uint32_t usize;
		const uint8_t *src = rbx_region("user1", &usize);
		if (!src || s_rom_size < usize || usize < 0x20000) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		for (uint32_t i = 0; i < usize; i++) {
			uint32_t h = (i >> 8) & 0xff;   // bitswap<8>(h, 7,3,4,5,0,6,1,2)
			uint32_t hs = ((h >> 7) & 1) << 7 | ((h >> 3) & 1) << 6 | ((h >> 4) & 1) << 5 | ((h >> 5) & 1) << 4 |
			              (h & 1) << 3 | ((h >> 6) & 1) << 2 | ((h >> 1) & 1) << 1 | ((h >> 2) & 1);
			uint8_t v = src[(i & 0x100ff) | (hs << 8)];   // bitswap<8>(v, 0,6,5,7,4,3,1,2)
			s_rom[i] = (uint8_t)((v & 1) << 7 | ((v >> 6) & 1) << 6 | ((v >> 5) & 1) << 5 | ((v >> 7) & 1) << 4 |
			                     ((v >> 4) & 1) << 3 | ((v >> 3) & 1) << 2 | ((v >> 1) & 1) << 1 | ((v >> 2) & 1));
		}
		eepser_init(&s_eeprom, EEPSER_93CXX, 64, 8, s_m->clock);
		eepser_default(&s_eeprom, NULL, 0);
		eepser_nv_load(&s_eeprom, g->set);
	}
	if (s_m->io == IO_INVRVNGE) {   // init_invrvnge (not the Game World set): bits 3 and 4 of the sound ROMs swapped
		uint32_t ssize;
		uint8_t *srom = rbx_region("audiocpu", &ssize);
		if (!srom || ssize < 0x10000) {
			rbx_fail("%s: ROM regions missing", g->set);
			return -1;
		}
		if (strcmp(g->set, "invrvngegw"))
			for (uint32_t i = 0; i < 0x800; i++)
				for (uint32_t b = 0xc000; b <= 0xe000; b += 0x2000) {
					const uint8_t v = srom[b + i];
					srom[b + i] = (uint8_t)((v & 0xe7) | ((v >> 1) & 0x08) | ((v << 1) & 0x10));
				}
		s_isnd_rom = srom;
		ay8910_init(&s_iay, AY8910_TYPE_AY8910, INV_SND_CLOCK, AY8910_LEGACY_OUTPUT, 192, 1, 0);   // (0.75)
		s_iay.port_a_read = isnd_port_a;
		s_iay.port_b_read = isnd_port_b;
	}
	s_prom = rbx_region("proms", &s_prom_size);
	uint32_t csize;
	s_cloud = rbx_region("user1", &csize);
	if (s_m->screen != SCR_POLARIS)
		s_cloud = NULL;
	s_port_in[0] = rbx_port_find(s_m->io == IO_SHUTTLEI ? "DSW" : "IN0");
	s_port_in[1] = rbx_port_find(s_m->io == IO_DARTHVDR ? "P1" : s_m->io == IO_SHUTTLEI ? "INPUTS" : "IN1");
	s_port_in[2] = rbx_port_find(s_m->io == IO_DARTHVDR ? "P2" : "IN2");
	s_port_in[3] = rbx_port_find("IN3");
	s_port_cab = rbx_port_find("CAB");
	s_port_contp[0] = rbx_port_find("CONTP1");
	s_port_contp[1] = rbx_port_find("CONTP2");
	s_port_p2gate = rbx_port_find("P2GATE");
	s_port_gunx = rbx_port_find("GUNX");
	s_port_guny = rbx_port_find("GUNY");
	// which control reader the custom bits use: invadpt2 couples the players with the 3-bit cabinet DIP
	int pt2 = 0;
	if (s_port_cab >= 0) {
		const rbx_ipt_port *cp = &g->ports[s_port_cab];
		for (int f = cp->first; f < cp->first + cp->count; f++)
			if (g->fields[f].mask == 0x07)
				pt2 = 1;
	}
	find_custom(g, 0, CK_NONE);
	find_custom(g, 3, CK_NONE);
	find_custom(g, 1, pt2 ? CK_PT2_1 : CK_P1);
	find_custom(g, 2, pt2 ? CK_PT2_2 : s_port_p2gate >= 0 ? CK_SICV : CK_CAB);
	if (s_m->io == IO_SHUTTLEI)   // (INPUTS d1 is the vblank, set by port_ff_r)
		s_ck[1] = CK_NONE;
	if (s_m->map == MAP_COSMO) {   // stars_init: the LFSR fed with bit 12 XOR NOT bit 0
		s_stars = (uint8_t *)malloc(STAR_RNG_PERIOD);
		if (!s_stars) {
			rbx_fail("%s: out of memory", g->set);
			return -1;
		}
		uint32_t sr = 0;
		for (int i = 0; i < STAR_RNG_PERIOD; i++) {
			const int enabled = (sr & 0x0fe00) == 0x0fe00;
			s_stars[i] = (uint8_t)(((~sr & 0x1f8) >> 3) | (enabled << 7));
			sr = (sr >> 1) | ((((sr >> 12) ^ ~sr) & 1) << 16);
		}
	}
	s_snap = (snap_t *)calloc(1, sizeof(snap_t));
	if (!s_snap) {
		rbx_fail("%s: out of memory", g->set);
		return -1;
	}
	if (rbx_video_setup(s_m->screen == SCR_SPACECOM || s_m->screen == SCR_SHUTTLEI ? 256 :
	                    s_m->screen == SCR_COSMO ? COSMO_W : HPIX,
	                    s_m->screen == SCR_SHUTTLEI ? SH_VIS : VPIX, s_m->pal == PAL_COSMO ? 72 : 16)) {
		si_exit();
		return -1;
	}
	setup_palette(g);
	if (rbx_audio_setup(SIA_RATE) || sia_init(s_m->sound, g->set)) {
		si_exit();
		return -1;
	}
	memset(&s_cpu, 0, sizeof(s_cpu));
	s_cpu.read = mem_r;
	s_cpu.write = mem_w;
	s_cpu.in = io_r;
	s_cpu.out = io_w;
	s_cpu.irq_ack = irq_ack;
	s_cpu.inte = inte_w;
	build_pages();
	memset(&s_latch, 0, sizeof(s_latch));
	si_reset();
	return 0;
}

static void si_exit(void)
{
	if (s_m && s_m->map == MAP_INVMULTI)
		eepser_nv_save(&s_eeprom);
	sia_exit();
	free(s_snap);
	s_snap = NULL;
	free(s_overlay);
	s_overlay = NULL;
	free(s_stars);
	s_stars = NULL;
}

// claybust_state::gun_trigger (IN1 d1 rising, PORT_IMPULSE): the gun position latched for 250 ms
static void vblank_tick(void)
{
	vblank_capture();
	if (s_m->screen == SCR_POLARIS && ++s_cloud_speed >= 4) {   // every 4 frames
		s_cloud_speed = 0;
		s_cloud_pos++;
	}
	if (s_m->watchdog && ++s_wd_count >= s_m->watchdog) {
		rbx_log("si8080: watchdog reset");
		machine_reset();
	}
}

static void claybust_gun(void)
{
	const int trig = s_port_in[1] >= 0 ? (int)((rbx_port_read(s_port_in[1]) >> 1) & 1) : 0;
	if (trig && !s_gun.trig) {
		const uint32_t gx = s_port_gunx >= 0 ? rbx_port_read(s_port_gunx) & 0xff : 0;
		const uint32_t gy = s_port_guny >= 0 ? rbx_port_read(s_port_guny) & 0xff : 0;
		s_gun.pos = (uint16_t)(((gx >> 3) | (gy << 5)) + 2);
		s_gun.off_at = s_cycles + s_m->clock / 4;
	}
	s_gun.trig = (uint8_t)trig;
}

static void si_frame(void)
{
	if (s_m->io == IO_CLAYBUST)
		claybust_gun();
	// spacecom: its own 260-line screen; shuttlei: 256 lines at 60 Hz
	const int shuttlei = s_m->screen == SCR_SHUTTLEI;
	const int vtotal = s_m->io == IO_SPACECOM ? 260 : shuttlei ? SH_VTOTAL : VTOTAL;
	const uint32_t line_rate = shuttlei ? 60 * SH_VTOTAL : LINE_RATE;
	// (shuttlei's screen, set up by its refresh rate, starts at the vblank: its frame runs from line 192 to 191)
	for (int i = 0; i < vtotal; i++) {
		const int line = shuttlei ? (SH_VIS + i) % SH_VTOTAL : i;
		if (s_gun.pos && s_cycles >= s_gun.off_at)   // (the timer: the latch reset)
			s_gun.pos = 0;
		s_line = line;
		if (s_m->irq == IRQ_VBLANK_RST7) {
			if (line == VBSTART)   // screen_vblank -> set_inputline(0, ASSERT_LINE)
				i8080_set_input(&s_cpu, I8080_INTR_LINE, 1);
		} else if (line == 0x60 || line == VBSTART) {
			// interrupt_trigger: counter 0x80 (vpos 0x60) and 0xda (vpos 0xe0)
			i8080_set_input(&s_cpu, I8080_INTR_LINE, s_int_enable);
		}
		if (line == VBSTART && !shuttlei)
			vblank_tick();
		s_vbl = (uint8_t)(line >= SH_VIS && line < SH_VBLANK_END);
		for (int half = 0; half < 2; half++) {
			int n = rbx_line_cycles(&s_frac, s_m->clock, line_rate * 2, 1000);
			if (shuttlei && line == SH_VBLANK_END && half == 0) {   // (the vblank's end within the line)
				s_vbl = 1;
				s_cycles += (uint64_t)i8080_run(&s_cpu, SH_VBLANK_TAIL);
				n -= SH_VBLANK_TAIL;   // (the overrun stays in the CPU's count)
				s_vbl = 0;
			}
			s_cycles += (uint64_t)i8080_run(&s_cpu, n);
			if (s_m->io == IO_INVRVNGE)
				rbx_audio_put(isnd_half());
			else if (!shuttlei)
				rbx_audio_put(sia_sample());
			else   // (SIA_RATE / 60 = 524 samples over the 512 half lines)
				for (s_afrac += SIA_RATE / 60; s_afrac >= 2 * SH_VTOTAL; s_afrac -= 2 * SH_VTOTAL)
					rbx_audio_put(sia_sample());
		}
	}
	if (shuttlei)
		vblank_tick();
	s_cos.frame++;   // (screen frame_number: counted at the vblank's end)
}

static int si_state(void *ctx, int load)
{
	int rc = 0;
	rc |= rbx_state_io(ctx, "cpu", &s_cpu.s, sizeof(s_cpu.s));
	rc |= rbx_state_io(ctx, "ram", s_ram, sizeof(s_ram));
	rc |= rbx_state_io(ctx, "colorram", s_colorram, sizeof(s_colorram));
	rc |= rbx_state_io(ctx, "shift", &s_shift_data, sizeof(s_shift_data));
	rc |= rbx_state_io(ctx, "shiftc", &s_shift_count, 1);
	rc |= rbx_state_io(ctx, "inte", &s_int_enable, 1);
	rc |= rbx_state_io(ctx, "wd", &s_wd_count, sizeof(s_wd_count));
	rc |= rbx_state_io(ctx, "cloud", &s_cloud_pos, 1);
	rc |= rbx_state_io(ctx, "cloudsp", &s_cloud_speed, 1);
	rc |= rbx_state_io(ctx, "latch", &s_latch, sizeof(s_latch));
	rc |= rbx_state_io(ctx, "frac", &s_frac, sizeof(s_frac));
	rc |= rbx_state_io(ctx, "rand", &s_rand, sizeof(s_rand));
	rc |= sia_state(ctx, load);
	if (s_m->map == MAP_DARTHVDR || s_m->map == MAP_SHUTTLEI)
		rc |= rbx_state_io(ctx, "ram1800", s_ram1800, sizeof(s_ram1800));
	if (s_m->map == MAP_SHUTTLEI)
		rc |= rbx_state_io(ctx, "afrac", &s_afrac, sizeof(s_afrac));
	if (s_m->map == MAP_ROLLINGC)
		rc |= rbx_state_io(ctx, "colorram2", s_colorram2, sizeof(s_colorram2));
	if (s_m->map == MAP_COSMO)
		rc |= rbx_state_io(ctx, "cosmo", &s_cos, sizeof(s_cos));
	if (s_m->io == IO_INVRVNGE) {
		rc |= rbx_state_io(ctx, "isnd", &s_isnd, M6800_STATE_SIZE);
		rc |= rbx_state_io(ctx, "isnd_ram", s_isnd_ram, sizeof(s_isnd_ram));
		rc |= rbx_state_io(ctx, "isnd_ay", &s_iay, ay8910_state_size());
		rc |= rbx_state_io(ctx, "inv", &s_inv, sizeof(s_inv));
	}
	if (s_m->io == IO_CLAYBUST) {
		rc |= rbx_state_io(ctx, "gun", &s_gun, sizeof(s_gun));
		rc |= rbx_state_io(ctx, "cycles", &s_cycles, sizeof(s_cycles));
	}
	if (s_m->map == MAP_INVMULTI) {
		rc |= rbx_state_io(ctx, "bank", &s_bank, 1);
		rc |= rbx_state_io(ctx, "cycles", &s_cycles, sizeof(s_cycles));
		rc |= eepser_state(&s_eeprom, ctx, load, "eeprom");
		if (load && !rc)
			build_pages();
	}
	return rc ? -1 : 0;
}

static int si_save(void *ctx) { return si_state(ctx, 0); }
static int si_load(void *ctx) { return si_state(ctx, 1); }
static int si_supported(const char *machine) { return find_machine(machine) != NULL; }

const rbx_driver rbx_drv_si8080 = { "Space Invaders (8080)", si_init, si_exit, si_reset, si_frame, si_save, si_load,
                                    si_supported, si_render };
