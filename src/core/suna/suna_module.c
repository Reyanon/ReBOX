/*  The SunA module (rbx_module.h): the SunA boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/suna8.inc"
#include "gen/suna16.inc"
#include "gen/goindol.inc"

extern const rbx_driver rbx_drv_suna8, rbx_drv_suna16, rbx_drv_goindol;

static const rbx_board_tab s_boards[] = {
	{ suna8_games, SUNA8_GAME_COUNT, &rbx_drv_suna8 },
	{ suna16_games, SUNA16_GAME_COUNT, &rbx_drv_suna16 },
	{ goindol_games, GOINDOL_GAME_COUNT, &rbx_drv_goindol },
};

static const char *const s_groups[] = { "SunA 8 Bit", "SunA 16 Bit" };

static int group(const rbx_game *g)
{
	return !strcmp(g->board, "SunA 16 Bit");   // (Goindol: with the 8-bit boards)
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_suna = {
	"suna", "SunA",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
