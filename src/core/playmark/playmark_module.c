/*  The Playmark module (rbx_module.h): the Playmark boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/playmark.inc"

extern const rbx_driver rbx_drv_playmark;

static const rbx_board_tab s_boards[] = {
	{ playmark_games, PLAYMARK_GAME_COUNT, &rbx_drv_playmark },
};

static const char *const s_groups[] = { "Playmark" };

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

const rbx_module rbx_mod_playmark = {
	"playmark", "Playmark",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
