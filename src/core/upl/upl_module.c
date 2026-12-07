/*  The UPL module (rbx_module.h): UPL's boards (MAME upl/*.cpp), their driver and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/ninjakd2.inc"
#include "gen/nova2001.inc"

extern const rbx_driver rbx_drv_ninjakd2;
extern const rbx_driver rbx_drv_nova2001;

static const rbx_board_tab s_boards[] = {
	{ ninjakd2_games, NINJAKD2_GAME_COUNT, &rbx_drv_ninjakd2 },
	{ nova2001_games, NOVA2001_GAME_COUNT, &rbx_drv_nova2001 },
};

static const char *const s_groups[] = { "UPL" };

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

const rbx_module rbx_mod_upl = {
	"upl", "UPL",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
