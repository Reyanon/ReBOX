/*  The Jaleco module (rbx_module.h): the Mega System 1, Mega System 32 and Tetris Plus 2 boards, the earlier boards
    (the "Classic" tab), their drivers and game tables, and the game list's tabs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/megasys1.inc"
#include "gen/ms32.inc"
#include "gen/tetrisp2.inc"
#include "gen/cischeat.inc"
#include "gen/scudhamm.inc"
#include "gen/armchamp.inc"
#include "gen/aeroboto.inc"
#include "gen/exerion.inc"
#include "gen/homerun.inc"
#include "gen/argus.inc"
#include "gen/psychic5.inc"
#include "gen/ginganin.inc"
#include "gen/momoko.inc"
#include "gen/bigstrkb.inc"
#include "gen/citycon.inc"
#include "gen/fcombat.inc"
#include "gen/blueprnt.inc"
#include "gen/skyfox.inc"
#include "gen/dday.inc"
#include "gen/pturn.inc"
#include "gen/bestleag.inc"

extern const rbx_driver rbx_drv_megasys1;
extern const rbx_driver rbx_drv_ms32;
extern const rbx_driver rbx_drv_tetrisp2;
extern const rbx_driver rbx_drv_cischeat;
extern const rbx_driver rbx_drv_scudhamm;
extern const rbx_driver rbx_drv_armchamp;
extern const rbx_driver rbx_drv_aeroboto;
extern const rbx_driver rbx_drv_fcombat;
extern const rbx_driver rbx_drv_citycon;
extern const rbx_driver rbx_drv_bigstrkb;
extern const rbx_driver rbx_drv_momoko;
extern const rbx_driver rbx_drv_ginganin;
extern const rbx_driver rbx_drv_psychic5;
extern const rbx_driver rbx_drv_argus;
extern const rbx_driver rbx_drv_homerun;
extern const rbx_driver rbx_drv_exerion;
extern const rbx_driver rbx_drv_blueprnt;
extern const rbx_driver rbx_drv_skyfox;
extern const rbx_driver rbx_drv_dday;
extern const rbx_driver rbx_drv_pturn;
extern const rbx_driver rbx_drv_bestleag;

static const rbx_board_tab s_boards[] = {
	{ megasys1_games, MEGASYS1_GAME_COUNT, &rbx_drv_megasys1 },
	{ ms32_games, MS32_GAME_COUNT, &rbx_drv_ms32 },
	{ tetrisp2_games, TETRISP2_GAME_COUNT, &rbx_drv_tetrisp2 },
	{ cischeat_games, CISCHEAT_GAME_COUNT, &rbx_drv_cischeat },
	{ scudhamm_games, SCUDHAMM_GAME_COUNT, &rbx_drv_scudhamm },
	{ armchamp_games, ARMCHAMP_GAME_COUNT, &rbx_drv_armchamp },
	{ aeroboto_games, AEROBOTO_GAME_COUNT, &rbx_drv_aeroboto },
	{ fcombat_games, FCOMBAT_GAME_COUNT, &rbx_drv_fcombat },
	{ citycon_games, CITYCON_GAME_COUNT, &rbx_drv_citycon },
	{ bigstrkb_games, BIGSTRKB_GAME_COUNT, &rbx_drv_bigstrkb },
	{ momoko_games, MOMOKO_GAME_COUNT, &rbx_drv_momoko },
	{ ginganin_games, GINGANIN_GAME_COUNT, &rbx_drv_ginganin },
	{ psychic5_games, PSYCHIC5_GAME_COUNT, &rbx_drv_psychic5 },
	{ argus_games, ARGUS_GAME_COUNT, &rbx_drv_argus },
	{ homerun_games, HOMERUN_GAME_COUNT, &rbx_drv_homerun },
	{ exerion_games, EXERION_GAME_COUNT, &rbx_drv_exerion },
	{ blueprnt_games, BLUEPRNT_GAME_COUNT, &rbx_drv_blueprnt },
	{ skyfox_games, SKYFOX_GAME_COUNT, &rbx_drv_skyfox },
	{ dday_games, DDAY_GAME_COUNT, &rbx_drv_dday },
	{ pturn_games, PTURN_GAME_COUNT, &rbx_drv_pturn },
	{ bestleag_games, BESTLEAG_GAME_COUNT, &rbx_drv_bestleag },
};

static const char *const s_groups[] = { "Mega System 1", "MS32", "Tetris Plus 2", "Classic" };

// the boards in order; those from the fourth on make the "Classic" tab
static const char *const s_order[] = { "Jaleco Mega System 1", "Jaleco Mega System 32", "Jaleco Tetris Plus 2",
                                       "Jaleco Driving Games",
                                       "Jaleco Scud Hammer",
                                       "Jaleco Arm Champs",
                                       "Jaleco Formation Z",
                                       "Jaleco Field Combat",
                                       "Jaleco City Connection",
                                       "Jaleco Big Striker bootleg",
                                       "Jaleco Momoko 120%",
                                       "Jaleco Ginga NinkyouDen",
                                       "Jaleco Psychic 5",
                                       "Jaleco Argus",
                                       "Jaleco Moero!! Pro Yakyuu Homerun",
                                       "Jaleco Exerion" };

static int board_order(const char *board)
{
	for (int i = 0; i < (int)(sizeof(s_order) / sizeof(s_order[0])); i++)
		if (!strcmp(board, s_order[i]))
			return i;
	return 1000;
}

static int group(const rbx_game *g)
{
	const int o = board_order(g->board);
	return o < 3 ? o : 3;
}

const rbx_module rbx_mod_jaleco = {
	"jaleco", "Jaleco",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
