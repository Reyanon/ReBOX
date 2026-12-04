/*  The Nintendo module (rbx_module.h): the Nintendo boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/vsnes.inc"
#include "gen/punchout.inc"
#include "gen/dkong.inc"

extern const rbx_driver rbx_drv_vsnes;
extern const rbx_driver rbx_drv_punchout;
extern const rbx_driver rbx_drv_dkong;

static const rbx_board_tab s_boards[] = {
	{ vsnes_games, VSNES_GAME_COUNT, &rbx_drv_vsnes },
	{ punchout_games, PUNCHOUT_GAME_COUNT, &rbx_drv_punchout },
	{ dkong_games, DKONG_GAME_COUNT, &rbx_drv_dkong },
};

static const char *const s_groups[] = { "VS. System", "Classic", "Donkey Kong" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Nintendo VS. System"))
		return 0;
	return strcmp(g->board, "Nintendo Donkey Kong") ? 1 : 2;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_nintendo = {
	"nintendo", "Nintendo",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
