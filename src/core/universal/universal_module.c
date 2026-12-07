/*  The Universal module (rbx_module.h): Universal's boards (MAME universal/*.cpp), their driver and game table, and
    the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/docastle.inc"
#include "gen/cosmic.inc"
#include "gen/mrdo.inc"
#include "gen/ladybug.inc"
#include "gen/zerohour.inc"

extern const rbx_driver rbx_drv_docastle;
extern const rbx_driver rbx_drv_cosmic;
extern const rbx_driver rbx_drv_mrdo;
extern const rbx_driver rbx_drv_ladybug;
extern const rbx_driver rbx_drv_zerohour;

static const rbx_board_tab s_boards[] = {
	{ docastle_games, DOCASTLE_GAME_COUNT, &rbx_drv_docastle },
	{ cosmic_games, COSMIC_GAME_COUNT, &rbx_drv_cosmic },
	{ mrdo_games, MRDO_GAME_COUNT, &rbx_drv_mrdo },
	{ ladybug_games, LADYBUG_GAME_COUNT, &rbx_drv_ladybug },
	{ zerohour_games, ZEROHOUR_GAME_COUNT, &rbx_drv_zerohour },
};

static const char *const s_groups[] = { "Universal", "Mr. Do!", "Lady Bug" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Universal Mr. Do!"))
		return 1;
	if (!strcmp(g->board, "Universal Lady Bug"))
		return 2;
	return 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_universal = {
	"universal", "Universal",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
