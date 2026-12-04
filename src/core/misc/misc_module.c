/*  The Misc module (rbx_module.h): single boards of small makers (MAME misc/*.cpp and the like), their driver and
    game tables, and the game list's tabs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/epos.inc"
#include "gen/phoenix.inc"
#include "gen/bagman.inc"

extern const rbx_driver rbx_drv_epos, rbx_drv_phoenix, rbx_drv_bagman;

static const rbx_board_tab s_boards[] = {
	{ epos_games, EPOS_GAME_COUNT, &rbx_drv_epos },
	{ phoenix_games, PHOENIX_GAME_COUNT, &rbx_drv_phoenix },
	{ bagman_games, BAGMAN_GAME_COUNT, &rbx_drv_bagman },
};

static const char *const s_groups[] = { "Misc", "Phoenix", "Bagman" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Amstar Phoenix"))
		return 1;
	if (!strcmp(g->board, "Valadon Bagman"))
		return 2;
	return 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_misc = {
	"misc", "Misc",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
