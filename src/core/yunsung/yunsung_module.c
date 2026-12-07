/*  The Yun Sung module (rbx_module.h): Yun Sung's boards (MAME yunsung/*.cpp), their driver and game table, and the
    game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/yunsun16.inc"
#include "gen/nmg5.inc"
#include "gen/paradise.inc"
#include "gen/yunsung8.inc"

extern const rbx_driver rbx_drv_yunsun16;
extern const rbx_driver rbx_drv_nmg5;
extern const rbx_driver rbx_drv_paradise;
extern const rbx_driver rbx_drv_yunsung8;

static const rbx_board_tab s_boards[] = {
	{ yunsun16_games, YUNSUN16_GAME_COUNT, &rbx_drv_yunsun16 },
	{ nmg5_games, NMG5_GAME_COUNT, &rbx_drv_nmg5 },
	{ paradise_games, PARADISE_GAME_COUNT, &rbx_drv_paradise },
	{ yunsung8_games, YUNSUNG8_GAME_COUNT, &rbx_drv_yunsung8 },
};

static const char *const s_groups[] = { "Yun Sung" };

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

const rbx_module rbx_mod_yunsung = {
	"yunsung", "Yun Sung",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
