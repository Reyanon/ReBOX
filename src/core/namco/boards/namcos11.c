/*  Namco System 11 (Tekken, Tekken 2, Soul Edge, Dunk Mania, Xevious 3D/G, Prime Goal EX, Dancing Eyes, Pocket Racer,
    Star Sweep, Kosodate Quiz My Angel 3, Point Blank 2 ...) on the ReSys12 PS1 core (ADR-401, ADR-412).
    The board follows MAME src/mame/namco/namcos11.cpp (BSD-3-Clause, copyright-holders: smf, Ryan Holtz, R. Belmont):
    the PS1 CPU, GTE and GPU are System 12's core (src/core/psx: pcsx_rearmed c8816799 with the ReSys12 changes), the
    board (bank switching, keycus, EEPROM, C76 sound CPU + C352) is namco/machine/s11.c, the picture, the sound
    batches, the EEPROM file and the states are the shared frame of the Namco PS1 boards (psx/drv/psxdrv.c).
    This file is the ReBOX driver around it: ROM regions from the core loader (the MAME 0.289 table, gen/namcos11.inc),
    the C76's MAME ports, Point Blank 2's guns.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../../rbx.h"
#include "../../rbx_core.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "psxcommon.h"
#include "s11.h"
#include "psxdrv.h"

extern int rs12_gpu_type1;   // (gpulib: the CXD8538Q's command layout)

// ---- the sets' machine configurations (MAME namcos11_state machine_config functions) ----
static const struct { const char *machine; int map, keycus; const char *name; int gpu1; } s_machines[] = {   // (gpu1: COH-100, the CXD8538Q)
	{ "tekken", S11_MAP_ROM8, S11_KEY_C406, "C406", 1 },
	{ "tekken2o", S11_MAP_ROM8, S11_KEY_C406, "C406", 1 },
	{ "tekken2", S11_MAP_ROM8, S11_KEY_C406, "C406" },
	{ "souledge", S11_MAP_ROM8, S11_KEY_C409, "C409" },
	{ "dunkmnia", S11_MAP_ROM8, S11_KEY_C410, "C410" },
	{ "primglex", S11_MAP_ROM8, S11_KEY_C411, "C411" },
	{ "xevi3dg", S11_MAP_ROM8, S11_KEY_C430, "C430" },
	{ "danceyes", S11_MAP_ROM8, S11_KEY_C431, "C431" },
	{ "pocketrc", S11_MAP_ROM8, S11_KEY_C432, "C432" },
	{ "fambowl", S11_MAP_ROM8, S11_KEY_C432, "C432" },   // (no keycus on the board; MAME's driver needs one)
	{ "starswep", S11_MAP_PLAIN, S11_KEY_C442, "C442" },
	{ "myangel3", S11_MAP_ROM8_64, S11_KEY_C443, "C443" },
	{ "ptblank2ua", S11_MAP_PTBLANK2UA, S11_KEY_C443, "C443" },
};

static const rbx_game *s_game;
static S11Config s_cfg;
static int s_gun_on;
static float s_gun[2][2];

// Point Blank 2's guns (MAME GUN1X .. GUN2Y: X 0xd8..0x387, Y 0x2c..0x11b across the screen)
static uint16_t lerp_u16(float f, int lo, int hi)
{
	if (f < 0.0f)
		f = 0.0f;
	if (f > 1.0f)
		f = 1.0f;
	return (uint16_t)(lo + (int)(f * (float)(hi - lo) + 0.5f));
}

static void read_inputs(void)
{
	// (the C76 reads the ports and the ADC as it runs: rbx_port_read in s11.c)
	if (!s_gun_on)
		return;
	for (int p = 0; p < 2; p++) {
		if (!psxdrv_gun(p + 1, &s_gun[p][0], &s_gun[p][1]))   // (else the frontend's aim: ADR-425)
			for (int a = 0; a < 2; a++) {
				const float v = s_gun[p][a] + rbx_analog(p + 1, a ? RBX_IPT_LIGHTGUN_Y : RBX_IPT_LIGHTGUN_X) / 512.0f;
				s_gun[p][a] = v < 0.0f ? 0.0f : v > 1.0f ? 1.0f : v;
			}
		const uint16_t gx = lerp_u16(s_gun[p][0], 0xd8, 0x387), gy = lerp_u16(s_gun[p][1], 0x2c, 0x11b);
		s11_set_gun(p * 2, gx);
		s11_set_gun(p * 2 + 1, gy);
		rbx_gun_log("s11", p + 1, 0, gx);
		rbx_gun_log("s11", p + 1, 1, gy);
	}
}

static void s11_exit(void);
static psxdrv_board s_board = { "namcos11", &s11_board, 200, 178, read_inputs, s11_sound_frame, NULL, NULL, 0x800,
                                NULL, NULL };

static int s11_init(const rbx_game *g)
{
	s_game = g;
	memset(&s_cfg, 0, sizeof(s_cfg));
	int m = -1;
	for (int i = 0; i < (int)(sizeof(s_machines) / sizeof(s_machines[0])); i++)
		if (!strcmp(s_machines[i].machine, g->machine))
			m = i;
	if (m < 0) {
		rbx_fail("%s: not supported", g->set);
		return -1;
	}
	s_cfg.set = g->set;
	s_cfg.map = s_machines[m].map;
	s_cfg.keycus = s_machines[m].keycus;
	s_cfg.main = rbx_region("maincpu:rom", &s_cfg.main_size);
	s_cfg.bank = rbx_region_opt("bankedroms", &s_cfg.bank_size);
	s_cfg.c76 = rbx_region("c76", &s_cfg.c76_size);
	s_cfg.c352 = rbx_region("c352", &s_cfg.c352_size);
	uint32_t bios_size = 0;
	s_cfg.bios = rbx_region("mcu", &bios_size);
	if (!s_cfg.main || !s_cfg.c76 || !s_cfg.c352 || !s_cfg.bios || bios_size < 0x4000)
		return -1;
	static const char *const ports[4] = { "PLAYER4", "SWITCH", "PLAYER1", "PLAYER2" };
	for (int i = 0; i < 4; i++)
		s_cfg.port[i] = rbx_port_find(ports[i]);
	for (int i = 0; i < 8; i++) {
		char t[8];
		snprintf(t, sizeof(t), "ADC%d", i);
		s_cfg.adc[i] = rbx_port_find(t);
	}
	s_gun_on = s_cfg.map == S11_MAP_PTBLANK2UA;
	s_gun[0][0] = s_gun[0][1] = s_gun[1][0] = s_gun[1][1] = 0.5f;

	s_board.desc = s_machines[m].name;
	rs12_gpu_type1 = s_machines[m].gpu1;
	if (psxdrv_alloc(g, &s_board))
		return -1;
	if (s11_attach(&s_cfg)) {
		rbx_fail("%s: out of memory", g->set);
		s11_exit();
		return -1;
	}
	s_board.nv = s11_eeprom;
	s_board.nv_dirty = s11_eeprom_dirty;
	for (int p = 0; p < 2; p++) {   // (the guns centred)
		s11_set_gun(p * 2, lerp_u16(0.5f, 0xd8, 0x387));
		s11_set_gun(p * 2 + 1, lerp_u16(0.5f, 0x2c, 0x11b));
	}
	psxdrv_nv_load();
	return psxdrv_start(s_cfg.c352, s_cfg.c352_size);
}

static void s11_exit(void)
{
	psxdrv_exit();
	rs12_gpu_type1 = 0;
	s11_detach();
	s_board.nv = NULL;
	s_board.nv_dirty = NULL;
}

const rbx_driver rbx_drv_namcos11 = { "Namco System 11", s11_init, s11_exit, psxdrv_reset, psxdrv_frame, psxdrv_save,
                                      psxdrv_load, NULL, psxdrv_render };
