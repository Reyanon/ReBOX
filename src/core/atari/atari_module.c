/*  The Atari module (rbx_module.h): the Atari Games 68000 boards (Gauntlet, System 1), their drivers and game tables, and the
    game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/gauntlet.inc"
#include "gen/atarisy1.inc"
#include "gen/klax.inc"
#include "gen/rampart.inc"
#include "gen/xybots.inc"
#include "gen/blstroid.inc"
#include "gen/eprom.inc"
#include "gen/skullxbo.inc"
#include "gen/toobin.inc"
#include "gen/cyberbal.inc"
#include "gen/atetris.inc"
#include "gen/centiped.inc"
#include "gen/missile.inc"
#include "gen/ccastles.inc"
#include "gen/foodf.inc"
#include "gen/cloak.inc"
#include "gen/vindictr.inc"
#include "gen/atarig1.inc"
#include "gen/atarig42.inc"
#include "gen/atarigx2.inc"
#include "gen/badlands.inc"
#include "gen/thunderj.inc"
#include "gen/batman.inc"
#include "gen/relief.inc"
#include "gen/offtwall.inc"
#include "gen/shuuz.inc"
#include "gen/arcadecl.inc"
#include "gen/atarisy2.inc"
#include "gen/asteroid.inc"
#include "gen/bwidow.inc"
#include "gen/tempest.inc"
#include "gen/bzone.inc"
#include "gen/starwars.inc"
#include "gen/mhavoc.inc"
#include "gen/avalnche.inc"
#include "gen/sprint2.inc"
#include "gen/atarifb.inc"

extern const rbx_driver rbx_drv_gauntlet;
extern const rbx_driver rbx_drv_atarisy1;
extern const rbx_driver rbx_drv_klax;
extern const rbx_driver rbx_drv_rampart;
extern const rbx_driver rbx_drv_xybots;
extern const rbx_driver rbx_drv_blstroid;
extern const rbx_driver rbx_drv_eprom;
extern const rbx_driver rbx_drv_skullxbo;
extern const rbx_driver rbx_drv_toobin;
extern const rbx_driver rbx_drv_cyberbal;
extern const rbx_driver rbx_drv_atetris;
extern const rbx_driver rbx_drv_centiped;
extern const rbx_driver rbx_drv_missile;
extern const rbx_driver rbx_drv_ccastles;
extern const rbx_driver rbx_drv_foodf;
extern const rbx_driver rbx_drv_cloak;
extern const rbx_driver rbx_drv_vindictr;
extern const rbx_driver rbx_drv_atarig1;
extern const rbx_driver rbx_drv_atarig42;
extern const rbx_driver rbx_drv_atarigx2;
extern const rbx_driver rbx_drv_badlands;
extern const rbx_driver rbx_drv_atarivad;
extern const rbx_driver rbx_drv_arcadecl;
extern const rbx_driver rbx_drv_atarisy2;
extern const rbx_driver rbx_drv_asteroid;
extern const rbx_driver rbx_drv_bwidow;
extern const rbx_driver rbx_drv_tempest;
extern const rbx_driver rbx_drv_bzone;
extern const rbx_driver rbx_drv_starwars;
extern const rbx_driver rbx_drv_mhavoc;
extern const rbx_driver rbx_drv_avalnche;
extern const rbx_driver rbx_drv_sprint2;
extern const rbx_driver rbx_drv_atarifb;

static const rbx_board_tab s_boards[] = {
	{ gauntlet_games, GAUNTLET_GAME_COUNT, &rbx_drv_gauntlet },
	{ atarisy1_games, ATARISY1_GAME_COUNT, &rbx_drv_atarisy1 },
	{ klax_games, KLAX_GAME_COUNT, &rbx_drv_klax },
	{ rampart_games, RAMPART_GAME_COUNT, &rbx_drv_rampart },
	{ xybots_games, XYBOTS_GAME_COUNT, &rbx_drv_xybots },
	{ blstroid_games, BLSTROID_GAME_COUNT, &rbx_drv_blstroid },
	{ eprom_games, EPROM_GAME_COUNT, &rbx_drv_eprom },
	{ skullxbo_games, SKULLXBO_GAME_COUNT, &rbx_drv_skullxbo },
	{ toobin_games, TOOBIN_GAME_COUNT, &rbx_drv_toobin },
	{ cyberbal_games, CYBERBAL_GAME_COUNT, &rbx_drv_cyberbal },
	{ atetris_games, ATETRIS_GAME_COUNT, &rbx_drv_atetris },
	{ centiped_games, CENTIPED_GAME_COUNT, &rbx_drv_centiped },
	{ missile_games, MISSILE_GAME_COUNT, &rbx_drv_missile },
	{ ccastles_games, CCASTLES_GAME_COUNT, &rbx_drv_ccastles },
	{ foodf_games, FOODF_GAME_COUNT, &rbx_drv_foodf },
	{ cloak_games, CLOAK_GAME_COUNT, &rbx_drv_cloak },
	{ vindictr_games, VINDICTR_GAME_COUNT, &rbx_drv_vindictr },
	{ atarig1_games, ATARIG1_GAME_COUNT, &rbx_drv_atarig1 },
	{ atarig42_games, ATARIG42_GAME_COUNT, &rbx_drv_atarig42 },
	{ atarigx2_games, ATARIGX2_GAME_COUNT, &rbx_drv_atarigx2 },
	{ badlands_games, BADLANDS_GAME_COUNT, &rbx_drv_badlands },
	{ thunderj_games, THUNDERJ_GAME_COUNT, &rbx_drv_atarivad },
	{ batman_games, BATMAN_GAME_COUNT, &rbx_drv_atarivad },
	{ relief_games, RELIEF_GAME_COUNT, &rbx_drv_atarivad },
	{ offtwall_games, OFFTWALL_GAME_COUNT, &rbx_drv_atarivad },
	{ shuuz_games, SHUUZ_GAME_COUNT, &rbx_drv_atarivad },
	{ arcadecl_games, ARCADECL_GAME_COUNT, &rbx_drv_arcadecl },
	{ atarisy2_games, ATARISY2_GAME_COUNT, &rbx_drv_atarisy2 },
	{ asteroid_games, ASTEROID_GAME_COUNT, &rbx_drv_asteroid },
	{ bwidow_games, BWIDOW_GAME_COUNT, &rbx_drv_bwidow },
	{ tempest_games, TEMPEST_GAME_COUNT, &rbx_drv_tempest },
	{ bzone_games, BZONE_GAME_COUNT - 1, &rbx_drv_bzone },
	{ starwars_games, STARWARS_GAME_COUNT, &rbx_drv_starwars },
	{ mhavoc_games, MHAVOC_GAME_COUNT, &rbx_drv_mhavoc },
	{ avalnche_games, AVALNCHE_GAME_COUNT, &rbx_drv_avalnche },
	{ sprint2_games, SPRINT2_GAME_COUNT, &rbx_drv_sprint2 },
	{ atarifb_games, ATARIFB_GAME_COUNT, &rbx_drv_atarifb },
};

static const char *const s_groups[] = { "Gauntlet", "System 1", "Klax", "Rampart", "Xybots", "Blasteroids", "Escape", "Skull & Crossbones", "Toobin'", "Cyberball", "Tetris", "Centipede", "Missile Command", "Crystal Castles", "Food Fight", "Cloak & Dagger", "Vindicators", "G1", "G42", "GX2", "Bad Lands", "ThunderJaws", "Batman", "Relief Pitcher", "Off the Wall", "Shuuz", "Arcade Classics", "System 2", "Asteroids", "Black Widow", "Tempest", "Battlezone", "Star Wars", "Major Havoc", "Avalanche", "Sprint 2", "Football" };
// the board name of each group (s_groups order)
static const char *const s_group_boards[] = { "Atari Gauntlet", "Atari System 1", "Atari Klax", "Atari Rampart", "Atari Xybots", "Atari Blasteroids", "Atari Escape", "Atari Skull & Crossbones", "Atari Toobin'", "Atari Cyberball", "Atari Tetris", "Atari Centipede", "Atari Missile Command", "Atari Crystal Castles", "Atari Food Fight", "Atari Cloak & Dagger", "Atari Vindicators", "Atari G1", "Atari G42", "Atari GX2", "Atari Bad Lands", "Atari ThunderJaws", "Atari Batman", "Atari Relief Pitcher", "Atari Off the Wall", "Atari Shuuz", "Atari Arcade Classics", "Atari System 2", "Atari Asteroids", "Atari Black Widow", "Atari Tempest", "Atari Battlezone", "Atari Star Wars", "Atari Major Havoc", "Atari Avalanche", "Atari Sprint 2", "Atari Football" };

static int group(const rbx_game *g)
{
	for (int i = 0; i < (int)(sizeof(s_group_boards) / sizeof(s_group_boards[0])); i++)
		if (!strcmp(g->board, s_group_boards[i]))
			return i;
	return 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_atari = {
	"atari", "Atari",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
