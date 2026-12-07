/*  The Exidy module (rbx_module.h): Exidy's boards (MAME exidy/*.cpp), their driver and game table, and the game list's
    tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/exidy.inc"
#include "gen/exidy440.inc"
#include "gen/circus.inc"
#include "gen/starfire.inc"

extern const rbx_driver rbx_drv_exidy;
extern const rbx_driver rbx_drv_exidy440;
extern const rbx_driver rbx_drv_circus;
extern const rbx_driver rbx_drv_starfire;

static const rbx_board_tab s_boards[] = {
	{ exidy_games, EXIDY_GAME_COUNT, &rbx_drv_exidy },
	{ exidy440_games, EXIDY440_GAME_COUNT, &rbx_drv_exidy440 },
	{ circus_games, CIRCUS_GAME_COUNT, &rbx_drv_circus },
	{ starfire_games, STARFIRE_GAME_COUNT, &rbx_drv_starfire },
};

static const char *const s_groups[] = { "Exidy" };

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

const rbx_module rbx_mod_exidy = {
	"exidy", "Exidy",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
