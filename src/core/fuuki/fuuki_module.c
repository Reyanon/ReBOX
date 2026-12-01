/*  The Fuuki module (rbx_module.h): Fuuki's FG-2 board (MAME fuuki/fuukifg2.cpp), its driver and game table, and the
    game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/fuukifg2.inc"

extern const rbx_driver rbx_drv_fuukifg2;

static const rbx_board_tab s_boards[] = {
	{ fuukifg2_games, FUUKIFG2_GAME_COUNT, &rbx_drv_fuukifg2 },
};

static const char *const s_groups[] = { "Fuuki" };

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

const rbx_module rbx_mod_fuuki = {
	"fuuki", "Fuuki",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
