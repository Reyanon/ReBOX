/*  The Nintendo module (rbx_module.h): the Nintendo boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/vsnes.inc"
#include "gen/punchout.inc"

extern const rbx_driver rbx_drv_vsnes;
extern const rbx_driver rbx_drv_punchout;

static const rbx_board_tab s_boards[] = {
	{ vsnes_games, VSNES_GAME_COUNT, &rbx_drv_vsnes },
	{ punchout_games, PUNCHOUT_GAME_COUNT, &rbx_drv_punchout },
};

static const char *const s_groups[] = { "VS. System", "Classic" };

static int group(const rbx_game *g)
{
	return strcmp(g->board, "Nintendo VS. System") ? 1 : 0;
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
