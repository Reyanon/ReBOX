/*  The Nichibutsu module (rbx_module.h): the Nichibutsu boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/armedf.inc"
#include "gen/cclimber.inc"

extern const rbx_driver rbx_drv_armedf;
extern const rbx_driver rbx_drv_cclimber;

static const rbx_board_tab s_boards[] = {
	{ armedf_games, ARMEDF_GAME_COUNT, &rbx_drv_armedf },
	{ cclimber_games, CCLIMBER_GAME_COUNT, &rbx_drv_cclimber },
};

static const char *const s_groups[] = { "Nichibutsu" };

static int group(const rbx_game *g)
{
	(void)g;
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
