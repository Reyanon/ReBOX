/*  The Cinematronics module (rbx_module.h): Cinematronics' raster and vector boards (MAME cinematronics/*.cpp), their driver and game table, and the
    game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/jack.inc"
#include "gen/leland.inc"
#include "gen/cinemat.inc"

extern const rbx_driver rbx_drv_jack;
extern const rbx_driver rbx_drv_leland;
extern const rbx_driver rbx_drv_cinemat;

static const rbx_board_tab s_boards[] = {
	{ jack_games, JACK_GAME_COUNT, &rbx_drv_jack },
	{ leland_games, LELAND_GAME_COUNT, &rbx_drv_leland },
	{ cinemat_games, CINEMAT_GAME_COUNT, &rbx_drv_cinemat },
};

static const char *const s_groups[] = { "Cinematronics" };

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

const rbx_module rbx_mod_cinematronics = {
	"cinematronics", "Cinematronics",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
