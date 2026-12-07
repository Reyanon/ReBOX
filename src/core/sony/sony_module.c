/*  The Sony module (rbx_module.h): the ZN-1 / ZN-2 boards (MAME sony/zn.cpp) on the shared PS1 core (ADR-461,
    ADR-465), their driver and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/zn.inc"

extern const rbx_driver rbx_drv_zn;

static const rbx_board_tab s_boards[] = {
	{ zn_games, ZN_GAME_COUNT, &rbx_drv_zn },
};

static const char *const s_groups[] = { "ZN-1/ZN-2" };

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

const rbx_module rbx_mod_sony = {
	"sony", "Sony",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
