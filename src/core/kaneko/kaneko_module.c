/*  The Kaneko module (rbx_module.h): the Kaneko 16-bit boards, their driver and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/kaneko16.inc"
#include "gen/expro02.inc"
#include "gen/airbustr.inc"
#include "gen/suprnova.inc"
#include "gen/galpanic.inc"
#include "gen/sandscrp.inc"
#include "gen/djboy.inc"
#include "gen/hvyunit.inc"
#include "gen/jchan.inc"

extern const rbx_driver rbx_drv_kaneko16;
extern const rbx_driver rbx_drv_expro02;
extern const rbx_driver rbx_drv_airbustr;
extern const rbx_driver rbx_drv_suprnova;
extern const rbx_driver rbx_drv_galpanic;
extern const rbx_driver rbx_drv_sandscrp;
extern const rbx_driver rbx_drv_djboy;
extern const rbx_driver rbx_drv_jchan;

static const rbx_board_tab s_boards[] = {
	{ kaneko16_games, KANEKO16_GAME_COUNT, &rbx_drv_kaneko16 },
	{ expro02_games, EXPRO02_GAME_COUNT, &rbx_drv_expro02 },
	{ airbustr_games, AIRBUSTR_GAME_COUNT, &rbx_drv_airbustr },
	{ suprnova_games, SUPRNOVA_GAME_COUNT, &rbx_drv_suprnova },
	{ galpanic_games, GALPANIC_GAME_COUNT, &rbx_drv_galpanic },
	{ sandscrp_games, SANDSCRP_GAME_COUNT, &rbx_drv_sandscrp },
	{ djboy_games, DJBOY_GAME_COUNT, &rbx_drv_djboy },
	{ hvyunit_games, HVYUNIT_GAME_COUNT, &rbx_drv_djboy },
	{ jchan_games, JCHAN_GAME_COUNT, &rbx_drv_jchan },
};

static const char *const s_groups[] = { "Kaneko16", "Air Buster", "Super Nova" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Kaneko Super Nova System"))
		return 2;
	// (the Z80 + PANDORA boards: Air Buster, DJ Boy, Heavy Unit)
	return strcmp(g->board, "Kaneko Air Buster") && strcmp(g->board, "Kaneko DJ Boy") && strcmp(g->board, "Kaneko Heavy Unit") ? 0 : 1;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_kaneko = {
	"kaneko", "Kaneko",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
