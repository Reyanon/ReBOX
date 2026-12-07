/*  The Dooyong module (rbx_module.h): the Dooyong boards (MAME dooyong/dooyong.cpp), their driver and game table,
    and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/dooyong.inc"
#include "gen/gundealr.inc"

extern const rbx_driver rbx_drv_dooyong;
extern const rbx_driver rbx_drv_gundealr;

static const rbx_board_tab s_boards[] = {
	{ dooyong_games, DOOYONG_GAME_COUNT, &rbx_drv_dooyong },
	{ gundealr_games, GUNDEALR_GAME_COUNT, &rbx_drv_gundealr },
};

static const char *const s_groups[] = { "Dooyong", "Gun Dealer" };

static int group(const rbx_game *g)
{
	return !strcmp(g->board, "Gun Dealer") ? 1 : 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_dooyong = {
	"dooyong", "Dooyong",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
