/*  The NMK module (rbx_module.h): the NMK16 boards, their driver and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/nmk16.inc"
#include "gen/quizdna.inc"

extern const rbx_driver rbx_drv_nmk16;
extern const rbx_driver rbx_drv_quizdna;

static const rbx_board_tab s_boards[] = {
	{ nmk16_games, NMK16_GAME_COUNT, &rbx_drv_nmk16 },
	{ quizdna_games, QUIZDNA_GAME_COUNT, &rbx_drv_quizdna },
};

static const char *const s_groups[] = { "NMK16" };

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

const rbx_module rbx_mod_nmk = {
	"nmk", "NMK",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
