/*  The Gaelco module (rbx_module.h): the Gaelco 68000 boards (gaelco.cpp, gaelco2.cpp, thoop2 / glass / targeth / wrally / blmbycar.cpp), their drivers and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/gaelco.inc"
#include "gen/gaelco2.inc"
#include "gen/thoop2.inc"
#include "gen/glass.inc"
#include "gen/targeth.inc"
#include "gen/wrally.inc"
#include "gen/blmbycar.inc"
#include "gen/splash.inc"

extern const rbx_driver rbx_drv_gaelco;
extern const rbx_driver rbx_drv_gaelco2;
extern const rbx_driver rbx_drv_gaelcods;
extern const rbx_driver rbx_drv_splash;

static const rbx_board_tab s_boards[] = {
	{ gaelco_games, GAELCO_GAME_COUNT, &rbx_drv_gaelco },
	{ gaelco2_games, GAELCO2_GAME_COUNT, &rbx_drv_gaelco2 },
	{ thoop2_games, THOOP2_GAME_COUNT, &rbx_drv_gaelcods },
	{ glass_games, GLASS_GAME_COUNT, &rbx_drv_gaelcods },
	{ targeth_games, TARGETH_GAME_COUNT, &rbx_drv_gaelcods },
	{ wrally_games, WRALLY_GAME_COUNT, &rbx_drv_gaelcods },
	{ blmbycar_games, BLMBYCAR_GAME_COUNT, &rbx_drv_gaelcods },
	{ splash_games, SPLASH_GAME_COUNT, &rbx_drv_splash },
};

static const char *const s_groups[] = { "Gaelco" };

static int group(const rbx_game *g)
{
	(void)g;
	return 0;
}

static int board_order(const char *board)
{
	return strcmp(board, "Gaelco") ? 1 : 0;
}

const rbx_module rbx_mod_gaelco = {
	"gaelco", "Gaelco",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
