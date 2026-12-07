/*  The Orca module (rbx_module.h): Orca's boards (MAME orca/*.cpp), their driver and game table, and the
    game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include "gen/marineb.inc"
#include "gen/kyugo.inc"
#include "gen/zodiack.inc"
#include "gen/vastar.inc"
#include "gen/espial.inc"

extern const rbx_driver rbx_drv_marineb;
extern const rbx_driver rbx_drv_kyugo;
extern const rbx_driver rbx_drv_zodiack;
extern const rbx_driver rbx_drv_vastar;
extern const rbx_driver rbx_drv_espial;

static const rbx_board_tab s_boards[] = {
	{ marineb_games, MARINEB_GAME_COUNT, &rbx_drv_marineb },
	{ kyugo_games, KYUGO_GAME_COUNT, &rbx_drv_kyugo },
	{ zodiack_games, ZODIACK_GAME_COUNT, &rbx_drv_zodiack },
	{ vastar_games, VASTAR_GAME_COUNT, &rbx_drv_vastar },
	{ espial_games, ESPIAL_GAME_COUNT, &rbx_drv_espial },
};

static const char *const s_groups[] = { "Orca" };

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

const rbx_module rbx_mod_orca = {
	"orca", "Orca",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
