/*  Namco System 12 (Tekken 3, Tekken Tag Tournament, Soul Calibur, Ehrgeiz ...) on the ReSys12 core (ADR-401, ADR-404).
    The board follows MAME src/mame/namco/namcos12.cpp (BSD-3-Clause, copyright-holders: smf, ...) through ReSys12
    (the user's own System 12 emulator, E:\Dev\Vita Port\Vitakken): the PS1 side is pcsx_rearmed c8816799 with the
    ReSys12 changes (src/core/psx: 4 MB RAM, 2 MB VRAM, the ari64 recompiler, gpu_neon), the H8/3002 sub CPU
    (src/core/cpu/h8), the board, the C352 sound batches and the save states (namco/machine/s12_*).
    This file is the ReBOX driver around it: ROM regions from the core loader (the MAME 0.289 table, gen/namcos12.inc;
    the ReSys12 set table s12_games.h only for the board type and protection of each set), MAME ioports to the board's
    inputs, the GPU's displayed VRAM to rbx_video, the C352 batches to rbx_audio (rendered on the aux worker one frame
    behind, as ReSys12's sound thread), the EEPROM in <set>.nv.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "psxcommon.h"
#include "s12.h"
#include "s12_games.h"
#include "h8.h"
#include "psxdrv.h"
#include "s12_state.h"

// the states' blocks after the PS1 part (s12_state.c): the board, the sub CPU side (H8) and the C352 batches
uint32_t s12_board_state_size(void);
void s12_board_state_save(void *dst);
void s12_board_state_load(const void *src);
uint32_t s12_sub_state_size(void);
void s12_sub_state_save(void *dst);
void s12_sub_state_load(const void *src);
static const S12StateBlock s_state_blocks[3] = {
	{ s12_board_state_size, s12_board_state_save, s12_board_state_load },
	{ s12_sub_state_size, s12_sub_state_save, s12_sub_state_load },
	{ s12_sound_state_size, s12_sound_state_save, s12_sound_state_load },
};

// ---- the ROM loader's parts ReSys12's board code asks for (ReBOX loads every region before init) ----
volatile int s12_rom_all_ready = 1;
void s12_rom_wait(int rg, uint32_t off, uint32_t len) { (void)rg; (void)off; (void)len; }

// ---- state (the PS1 core, the picture, the sound, the EEPROM file and the states: psxdrv.c) ----
static S12Rom s_rom;
static const rbx_game *s_game;
static const S12Game *s_meta;
static int s_ports[16];
static int s_dsw;
static float s_gun[2][2];

// ---- inputs: the MAME ports (JVS layout of MAME 0.289) to ReSys12's S12Input ----
static void read_inputs(void)
{
	uint32_t pl[2] = { 0, 0 }, sys = 0;
	// (each field of the game's ports by its type; the JVS bits are active high, MAME's other ports active low: a
	// field is on when its bits differ from their default)
	for (int pi = 0; pi < 16 && s_ports[pi] >= 0; pi++) {
		const rbx_ipt_port *port = &s_game->ports[s_ports[pi]];
		const rbx_ipt_field *f = s_game->fields + port->first;
		const int n = port->count;
		const uint32_t v = rbx_port_read(s_ports[pi]);
		// (the JVS player ports by their bits, as MAME's in_r and JVS reader do: a game's own port types may sit on
		// other wires, e.g. tekken3's IPT_BUTTON3/4 on the BUTTON4/5 bits, issue #41)
		const int jvs = !strcmp(port->tag, "JVS_PLAYER1") ? 0 : !strcmp(port->tag, "JVS_PLAYER2") ? 1 : -1;
		if (jvs >= 0) {
			static const struct { uint32_t bit, in; } wires[] = {
				{ 0x80, S12_IN_START }, { 0x40, S12_IN_SERVICE }, { 0x20, S12_IN_UP }, { 0x10, S12_IN_DOWN },
				{ 0x08, S12_IN_LEFT }, { 0x04, S12_IN_RIGHT }, { 0x02, S12_IN_B1 }, { 0x01, S12_IN_B2 },
				{ 0x8000, S12_IN_B3 }, { 0x4000, S12_IN_B4 }, { 0x2000, S12_IN_B5 }, { 0x1000, S12_IN_B6 },
				{ 0x0800, S12_IN_B7 }, { 0x0400, S12_IN_B8 } };
			uint32_t act = 0;   // (the bits pressed: active high fields away from their default)
			for (int i = 0; i < n; i++)
				if (f[i].type != RBX_IPT_UNUSED)
					act |= (v ^ f[i].def) & f[i].mask;
			for (int w = 0; w < (int)(sizeof(wires) / sizeof(wires[0])); w++)
				if (act & wires[w].bit)
					pl[jvs] |= wires[w].in;
			continue;
		}
		for (int i = 0; i < n; i++) {
			const int on = ((v ^ f[i].def) & f[i].mask) != 0;
			if (!on)
				continue;
			const int p = f[i].player >= 2 ? 1 : 0;
			switch (f[i].type) {
			case RBX_IPT_JOYSTICK_UP: pl[p] |= S12_IN_UP; break;
			case RBX_IPT_JOYSTICK_DOWN: pl[p] |= S12_IN_DOWN; break;
			case RBX_IPT_JOYSTICK_LEFT: pl[p] |= S12_IN_LEFT; break;
			case RBX_IPT_JOYSTICK_RIGHT: pl[p] |= S12_IN_RIGHT; break;
			case RBX_IPT_BUTTON1: pl[p] |= S12_IN_B1; break;
			case RBX_IPT_BUTTON2: pl[p] |= S12_IN_B2; break;
			case RBX_IPT_BUTTON3: pl[p] |= S12_IN_B3; break;
			case RBX_IPT_BUTTON4: pl[p] |= S12_IN_B4; break;
			case RBX_IPT_BUTTON5: pl[p] |= S12_IN_B5; break;
			case RBX_IPT_BUTTON6: pl[p] |= S12_IN_B6; break;
			case RBX_IPT_BUTTON7: pl[p] |= S12_IN_B7; break;
			case RBX_IPT_BUTTON8: pl[p] |= S12_IN_B8; break;
			case RBX_IPT_START1: pl[0] |= S12_IN_START; break;
			case RBX_IPT_START2: pl[1] |= S12_IN_START; break;
			case RBX_IPT_SERVICE1: pl[0] |= S12_IN_SERVICE; break;
			case RBX_IPT_SERVICE2: pl[1] |= S12_IN_SERVICE; break;
			case RBX_IPT_SERVICE: sys |= S12_SYS_TEST; break;
			case RBX_IPT_COIN1: sys |= S12_SYS_COIN1; break;
			case RBX_IPT_COIN2: sys |= S12_SYS_COIN2; break;
			default: break;
			}
		}
	}
	// the DSW's service mode switch (bit 7, active low)
	if (s_dsw >= 0 && !(rbx_port_read(s_dsw) & 0x80))
		sys |= S12_SYS_DSW_SERVICE;
	// (golgo13's "Trigger" IPT_BUTTON1 on the BUTTON2 wire, "Sensor" IPT_BUTTON2 on BUTTON7, "Enter" IPT_BUTTON3 on
	// BUTTON1, ADR-425: now by the JVS bits above, no remap)
	if (getenv("RBX_S12_INDBG") && (pl[0] | pl[1] | sys))
		fprintf(stderr, "s12 in %x %x %x\n", pl[0], pl[1], sys);
	s12.in.player[0] = pl[0];
	s12.in.player[1] = pl[1];
	s12.in.system = sys;
	switch (s12_analog_kind(s12.game)) {
	case S12_ANALOG_GUN:
		for (int p = 0; p < 2; p++) {
			float ax, ay;
			if (psxdrv_gun(p + 1, &ax, &ay)) {   // (the frontend's aim: ADR-425)
				s12_set_gun(p, ax, ay);
				s_gun[p][0] = ax;
				s_gun[p][1] = ay;
			} else {
				for (int a = 0; a < 2; a++) {
					float v = s_gun[p][a] + rbx_analog(p + 1, a ? RBX_IPT_LIGHTGUN_Y : RBX_IPT_LIGHTGUN_X) / 512.0f;
					s_gun[p][a] = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
				}
				s12_set_gun(p, s_gun[p][0], s_gun[p][1]);
			}
			if (s12.game->state == S12_S_GOLGO13) {
				if (!p) {
					rbx_gun_log("golgo13 adc", 1, 0, s12.in.adc[1]);
					rbx_gun_log("golgo13 adc", 1, 1, s12.in.adc[2]);
				}
			} else {
				rbx_gun_log("s12", p + 1, 0, s12.in.gun[p * 2]);
				rbx_gun_log("s12", p + 1, 1, s12.in.gun[p * 2 + 1]);
			}
		}
		break;
	case S12_ANALOG_WHEEL: {
		// (gas / brake: buttons 1 / 2, or the pedals' keys; the frontend's wheel, rbx_set_wheel, steers finely)
		const uint32_t in = rbx_input_bits(1);
		int wv;
		const float steer = rbx_wheel_abs(1, &wv) ? (float)wv / 32767.0f
		                  : (in & RBX_IN_LEFT) ? -1.0f : (in & RBX_IN_RIGHT) ? 1.0f : 0.0f;
		s12_set_wheel(steer, (in & (RBX_IN_B1 | RBX_IN_PEDAL1)) ? 1.0f : 0.0f,
		              (in & (RBX_IN_B2 | RBX_IN_PEDAL2)) ? 1.0f : 0.0f);
		if (s12.game->machine == S12_M_TECHNODR)
			rbx_gun_log("s12 wheel", 1, 0, s12.in.jvs_analog[0]);
		else
			rbx_gun_log("s12 wheel", 1, 0, s12.in.adc[s12.game->machine == S12_M_KARTDUEL ? 2 : 0]);
		break;
	}
	case S12_ANALOG_LEVER: {
		const uint32_t in = rbx_input_bits(1);
		int lv;
		s12_set_lever(rbx_lever_abs(1, &lv) ? (float)lv / 32767.0f
		              : (in & RBX_IN_UP) ? 1.0f : (in & RBX_IN_DOWN) ? -1.0f : 0.0f);
		rbx_gun_log("s12 lever", 1, 1, s12.in.adc[0]);
		break;
	}
	default:
		break;
	}
}

// ---- driver ----
static const S12Game *find_meta(const char *set)
{
	for (int i = 0; i < S12_NUM_GAMES; i++)
		if (!strcmp(s12_games[i].name, set))
			return &s12_games[i];
	return NULL;
}

static int s12_supported(const char *machine)
{
	// (the CD-XA board, truckk's and ujlnow's, is not emulated by ReSys12)
	return strcmp(machine, "cdxa_pcb") != 0;
}

// ---- driver ----
static void h8_down(void) { h8_set_rom(NULL, 0); }   // (the H8's tables and blocks)

static psxdrv_board s_board = { "namcos12", &s12_board, S12_CYCLE_MULTIPLIER, S12_CYCLE_MULTIPLIER_DYNAREC, read_inputs,
                                s12_sub_sound_frame, h8_down, s12.eeprom, sizeof(s12.eeprom), &s12.eeprom_dirty, NULL };

static int s12_init(const rbx_game *g)
{
	s_game = g;
	s_meta = find_meta(g->set);
	if (!s_meta || s_meta->machine == S12_M_CDXA) {
		rbx_fail("%s: not supported", g->set);
		return -1;
	}
	memset(&s_rom, 0, sizeof(s_rom));
	s_rom.game = s_meta;
	s_rom.rgn[S12_RGN_MAIN] = rbx_region("maincpu:rom", &s_rom.rgn_size[S12_RGN_MAIN]);
	s_rom.rgn[S12_RGN_BANK] = rbx_region("bankedroms", &s_rom.rgn_size[S12_RGN_BANK]);
	s_rom.rgn[S12_RGN_SUB] = rbx_region("sub", &s_rom.rgn_size[S12_RGN_SUB]);
	s_rom.rgn[S12_RGN_C352] = rbx_region("c352", &s_rom.rgn_size[S12_RGN_C352]);
	s_rom.rgn[S12_RGN_EEPROM] = rbx_region_opt("at28c16", &s_rom.rgn_size[S12_RGN_EEPROM]);
	s_rom.rgn[S12_RGN_M148] = rbx_region_opt("m148", &s_rom.rgn_size[S12_RGN_M148]);
	s_rom.rgn[S12_RGN_IOCPU] = rbx_region_opt("iocpu", &s_rom.rgn_size[S12_RGN_IOCPU]);
	if (!s_rom.rgn[S12_RGN_MAIN] || !s_rom.rgn[S12_RGN_SUB] || !s_rom.rgn[S12_RGN_C352])
		return -1;
	// tektagtc1a: its 4 MB wave ROMs are the halves of tektagt's 8 MB chips (wave0 = l0 + h0, wave1 = l1 + h1); MAME
	// loads them l0, l1, h0, h1 (ReSys12 ADR-043): l1 and h0 change places
	if (!strcmp(g->set, "tektagtc1a") && s_rom.rgn_size[S12_RGN_C352] >= 0xc00000) {
		uint8_t *a = s_rom.rgn[S12_RGN_C352] + 0x400000, *b = s_rom.rgn[S12_RGN_C352] + 0x800000;
		for (uint32_t i = 0; i < 0x400000; i++) {
			const uint8_t t = a[i];
			a[i] = b[i];
			b[i] = t;
		}
	}
	if (getenv("RBX_S12_RGN"))   // (comparison with ReSys12's loader: out/rgn)
		for (int i = 0; i < S12_RGN_COUNT; i++) {
			uint64_t h = 1469598103934665603ull;
			for (uint32_t k = 0; k < s_rom.rgn_size[i]; k++) {
				h ^= s_rom.rgn[i][k];
				h *= 1099511628211ull;
			}
			fprintf(stderr, "rgn %d size %x hash %016llx\n", i, (unsigned)s_rom.rgn_size[i], (unsigned long long)h);
		}
	s_board.desc = s_meta->keycus;
	if (psxdrv_alloc(g, &s_board))
		return -1;

	// ports: every port of the game (DSW apart)
	{
		static const char *const names[] = { "JVS_SYSTEM", "JVS_PLAYER1", "JVS_PLAYER2", "JVS_COIN1", "JVS_COIN2",
			"IN01", "IN23", "SERVICE", "IN0", "IN1", "IN2", "IN3" };
		int n = 0;
		for (int i = 0; i < (int)(sizeof(names) / sizeof(names[0])) && n < 15; i++) {
			const int p = rbx_port_find(names[i]);
			if (p >= 0)
				s_ports[n++] = p;
		}
		s_ports[n] = -1;
		s_dsw = rbx_port_find("DSW");
	}
	s_gun[0][0] = s_gun[0][1] = s_gun[1][0] = s_gun[1][1] = 0.5f;

	s12_attach(&s_rom);
	s12_state_board(s12.game ? s12.game->name : NULL, s12.game, s_state_blocks, 3);
	s12.rtc_base = 946684800;   // (2000-01-01 00:00:00 UTC, as ReBOX's other clocks: the same run every time)
	psxdrv_nv_load();
	return psxdrv_start(s_rom.rgn[S12_RGN_C352], s_rom.rgn_size[S12_RGN_C352]);
}

static void s12_exit(void)
{
	psxdrv_exit();
	s12_state_board(NULL, NULL, NULL, 0);
	s_meta = NULL;
}

const rbx_driver rbx_drv_namcos12 = { "Namco System 12", s12_init, s12_exit, psxdrv_reset, psxdrv_frame, psxdrv_save,
                                      psxdrv_load, s12_supported, psxdrv_render };
