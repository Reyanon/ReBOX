/*  The Nichibutsu module (rbx_module.h): the Nichibutsu boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/armedf.inc"
#include "gen/cclimber.inc"
#include "gen/terracre.inc"
#include "gen/galivan.inc"
#include "gen/magmax.inc"
#include "gen/cop01.inc"
#include "gen/wiping.inc"
#include "gen/seicross.inc"
#include "gen/dacholer.inc"

extern const rbx_driver rbx_drv_armedf;
extern const rbx_driver rbx_drv_cclimber;
extern const rbx_driver rbx_drv_terracre;
extern const rbx_driver rbx_drv_galivan;
extern const rbx_driver rbx_drv_magmax;
extern const rbx_driver rbx_drv_cop01;
extern const rbx_driver rbx_drv_wiping;
extern const rbx_driver rbx_drv_seicross;
extern const rbx_driver rbx_drv_dacholer;

static const rbx_board_tab s_boards[] = {
	{ armedf_games, ARMEDF_GAME_COUNT, &rbx_drv_armedf },
	{ cclimber_games, CCLIMBER_GAME_COUNT, &rbx_drv_cclimber },
	{ terracre_games, TERRACRE_GAME_COUNT, &rbx_drv_terracre },
	{ galivan_games, GALIVAN_GAME_COUNT, &rbx_drv_galivan },
	{ magmax_games, MAGMAX_GAME_COUNT, &rbx_drv_magmax },
	{ cop01_games, COP01_GAME_COUNT, &rbx_drv_cop01 },
	{ wiping_games, WIPING_GAME_COUNT, &rbx_drv_wiping },
	{ seicross_games, SEICROSS_GAME_COUNT, &rbx_drv_seicross },
	{ dacholer_games, DACHOLER_GAME_COUNT, &rbx_drv_dacholer },
};

static const char *const s_groups[] = { "Nichibutsu", "Terra Cresta", "Galivan" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Nichibutsu Terra Cresta"))
		return 1;
	if (!strcmp(g->board, "Nichibutsu Galivan"))
		return 2;
	return 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_nichibutsu = {
	"nichibutsu", "Nichibutsu",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
