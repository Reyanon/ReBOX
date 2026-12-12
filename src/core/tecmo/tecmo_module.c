/*  The Tecmo module (rbx_module.h): the Tecmo boards, their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/gaiden.inc"
#include "gen/tecmo16.inc"
#include "gen/spbactn.inc"
#include "gen/bombjack.inc"
#include "gen/tecmo8.inc"
#include "gen/solomon.inc"
#include "gen/tehkanwc.inc"
#include "gen/tbowl.inc"
#include "gen/pbaction.inc"
#include "gen/wc90b.inc"
#include "gen/wc90.inc"
#include "gen/tecmosys.inc"
#include "gen/senjyo.inc"
#include "gen/galspnbl.inc"

extern const rbx_driver rbx_drv_gaiden;
extern const rbx_driver rbx_drv_tecmo16;
extern const rbx_driver rbx_drv_spbactn;
extern const rbx_driver rbx_drv_bombjack;
extern const rbx_driver rbx_drv_tecmo8;
extern const rbx_driver rbx_drv_solomon;
extern const rbx_driver rbx_drv_tehkanwc;
extern const rbx_driver rbx_drv_tbowl;
extern const rbx_driver rbx_drv_pbaction;
extern const rbx_driver rbx_drv_wc90b;
extern const rbx_driver rbx_drv_wc90;
extern const rbx_driver rbx_drv_tecmosys;
extern const rbx_driver rbx_drv_senjyo;
extern const rbx_driver rbx_drv_galspnbl;

static const rbx_board_tab s_boards[] = {
	{ gaiden_games, GAIDEN_GAME_COUNT, &rbx_drv_gaiden },
	{ tecmo16_games, TECMO16_GAME_COUNT, &rbx_drv_tecmo16 },
	{ spbactn_games, SPBACTN_GAME_COUNT, &rbx_drv_spbactn },
	{ bombjack_games, BOMBJACK_GAME_COUNT, &rbx_drv_bombjack },
	{ tecmo8_games, TECMO8_GAME_COUNT, &rbx_drv_tecmo8 },
	{ solomon_games, SOLOMON_GAME_COUNT, &rbx_drv_solomon },
	{ tehkanwc_games, TEHKANWC_GAME_COUNT, &rbx_drv_tehkanwc },
	{ tbowl_games, TBOWL_GAME_COUNT, &rbx_drv_tbowl },
	{ pbaction_games, PBACTION_GAME_COUNT, &rbx_drv_pbaction },
	{ wc90_games, WC90_GAME_COUNT, &rbx_drv_wc90 },
	{ wc90b_games, WC90B_GAME_COUNT, &rbx_drv_wc90b },
	{ senjyo_games, SENJYO_GAME_COUNT, &rbx_drv_senjyo },
	{ tecmosys_games, TECMOSYS_GAME_COUNT, &rbx_drv_tecmosys },
	{ galspnbl_games, GALSPNBL_GAME_COUNT, &rbx_drv_galspnbl },
};

static const char *const s_groups[] = { "Ninja Gaiden", "Tecmo 16", "Super Pinball Action", "Bomb Jack", "Rygar",
                                        "Solomon's Key", "World Cup", "Tecmo Bowl", "Pinball Action",
                                        "Star Force", "Tecmo System" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Tecmo 16"))
		return 1;
	if (!strcmp(g->board, "Tecmo Super Pinball Action") || !strcmp(g->board, "Comad Gals Pinball"))
		return 2;
	if (!strcmp(g->board, "Tecmo Bomb Jack"))
		return 3;
	if (!strcmp(g->board, "Tecmo Rygar"))
		return 4;
	if (!strcmp(g->board, "Tecmo Solomon's Key"))
		return 5;
	if (!strcmp(g->board, "Tehkan World Cup") || !strcmp(g->board, "Tecmo World Cup '90 bootleg") ||
	    !strcmp(g->board, "Tecmo World Cup '90"))
		return 6;
	if (!strcmp(g->board, "Tecmo Bowl"))
		return 7;
	if (!strcmp(g->board, "Tehkan Pinball Action"))
		return 8;
	if (!strcmp(g->board, "Tehkan Senjyo"))
		return 9;
	if (!strcmp(g->board, "Tecmo System"))
		return 10;
	return 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_tecmo = {
	"tecmo", "Tecmo",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
