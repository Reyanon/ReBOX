/*  The Namco module (rbx_module.h): the Namco boards (System 1, 2, 86, NA-1 / NA-2, NB-1 / NB-2, System 12, Baraduke, Sky Kid, Pac-Land, Mappy, Rally-X, Galaga, Gaplus, Pac-Man, Sega Pengo, Galaxian), their driver and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/namcos1.inc"
#include "gen/namcos2.inc"
#include "gen/namcos86.inc"
#include "gen/baraduke.inc"
#include "gen/skykid.inc"
#include "gen/pacland.inc"
#include "gen/mappy.inc"
#include "gen/pacman.inc"
#include "gen/pengo.inc"
#include "gen/jrpacman.inc"
#include "gen/rallyx.inc"
#include "gen/galaga.inc"
#include "gen/polepos.inc"
#include "gen/toypop.inc"
#include "gen/gaplus.inc"
#include "gen/warpwarp.inc"
#include "gen/tankbatt.inc"
#include "gen/galaxian.inc"
#include "gen/scramble.inc"
#include "gen/scobra.inc"
#include "gen/galaxold.inc"
#include "gen/dambustr.inc"
#include "gen/fastfred.inc"
#include "gen/namcona1.inc"
#include "gen/namconb1.inc"
#include "gen/namcos12.inc"
#include "gen/namcos11.inc"
#include "gen/namcos10.inc"

extern const rbx_driver rbx_drv_namcos1;
extern const rbx_driver rbx_drv_namcos2;
extern const rbx_driver rbx_drv_namcos86;
extern const rbx_driver rbx_drv_baraduke;
extern const rbx_driver rbx_drv_skykid;
extern const rbx_driver rbx_drv_pacland;
extern const rbx_driver rbx_drv_mappy;
extern const rbx_driver rbx_drv_pacman;
extern const rbx_driver rbx_drv_pengo;
extern const rbx_driver rbx_drv_rallyx;
extern const rbx_driver rbx_drv_galaga;
extern const rbx_driver rbx_drv_polepos;
extern const rbx_driver rbx_drv_toypop;
extern const rbx_driver rbx_drv_gaplus;
extern const rbx_driver rbx_drv_warpwarp;
extern const rbx_driver rbx_drv_tankbatt;
extern const rbx_driver rbx_drv_galaxian;
extern const rbx_driver rbx_drv_galaxold;
extern const rbx_driver rbx_drv_fastfred;
extern const rbx_driver rbx_drv_namcona1;
extern const rbx_driver rbx_drv_namconb1;
extern const rbx_driver rbx_drv_namcos12;
extern const rbx_driver rbx_drv_namcos11;
extern const rbx_driver rbx_drv_namcos10;

static const rbx_board_tab s_boards[] = {
	{ namcos1_games, NAMCOS1_GAME_COUNT, &rbx_drv_namcos1 },
	{ namcos2_games, NAMCOS2_GAME_COUNT, &rbx_drv_namcos2 },
	{ namcos86_games, NAMCOS86_GAME_COUNT, &rbx_drv_namcos86 },
	{ baraduke_games, BARADUKE_GAME_COUNT, &rbx_drv_baraduke },
	{ skykid_games, SKYKID_GAME_COUNT, &rbx_drv_skykid },
	{ pacland_games, PACLAND_GAME_COUNT, &rbx_drv_pacland },
	{ mappy_games, MAPPY_GAME_COUNT, &rbx_drv_mappy },
	{ pacman_games, PACMAN_GAME_COUNT, &rbx_drv_pacman },
	{ pengo_games, PENGO_GAME_COUNT, &rbx_drv_pengo },
	{ jrpacman_games, JRPACMAN_GAME_COUNT, &rbx_drv_pacman },
	{ rallyx_games, RALLYX_GAME_COUNT, &rbx_drv_rallyx },
	{ galaga_games, GALAGA_GAME_COUNT, &rbx_drv_galaga },
	{ polepos_games, POLEPOS_GAME_COUNT, &rbx_drv_polepos },
	{ toypop_games, TOYPOP_GAME_COUNT, &rbx_drv_toypop },
	{ gaplus_games, GAPLUS_GAME_COUNT, &rbx_drv_gaplus },
	{ warpwarp_games, WARPWARP_GAME_COUNT, &rbx_drv_warpwarp },
	{ tankbatt_games, TANKBATT_GAME_COUNT, &rbx_drv_tankbatt },
	{ galaxian_games, GALAXIAN_GAME_COUNT, &rbx_drv_galaxian },
	{ scramble_games, SCRAMBLE_GAME_COUNT, &rbx_drv_galaxian },
	{ scobra_games, SCOBRA_GAME_COUNT, &rbx_drv_galaxian },
	{ galaxold_games, GALAXOLD_GAME_COUNT, &rbx_drv_galaxold },
	{ dambustr_games, DAMBUSTR_GAME_COUNT, &rbx_drv_galaxold },
	{ fastfred_games, FASTFRED_GAME_COUNT, &rbx_drv_fastfred },
	{ namcona1_games, NAMCONA1_GAME_COUNT, &rbx_drv_namcona1 },
	{ namconb1_games, NAMCONB1_GAME_COUNT, &rbx_drv_namconb1 },
	{ namcos12_games, NAMCOS12_GAME_COUNT, &rbx_drv_namcos12 },
	{ namcos11_games, NAMCOS11_GAME_COUNT, &rbx_drv_namcos11 },
	{ namcos10_games, NAMCOS10_GAME_COUNT, &rbx_drv_namcos10 },
};

static const char *const s_groups[] = { "Namco System 1", "Namco System 2", "Namco System 86", "Namco NA-1/NA-2", "Namco NB-1/NB-2", "Namco 8-bit", "Pac-Man", "Galaxian", "Namco System 12", "Namco System 11", "Namco System 10" };

static int group(const rbx_game *g)
{
	return !strcmp(g->board, "Namco System 1") ? 0 : !strcmp(g->board, "Namco System 2") ? 1
	     : !strcmp(g->board, "Namco System 86") ? 2 : !strcmp(g->board, "Namco NA-1/NA-2") ? 3
	     : !strcmp(g->board, "Namco NB-1/NB-2") ? 4 : (!strcmp(g->board, "Namco Pac-Man") || !strcmp(g->board, "Sega Pengo")) ? 6
	     : !strcmp(g->board, "Namco Galaxian") ? 7 : !strcmp(g->board, "Namco System 12") ? 8
	     : !strcmp(g->board, "Namco System 11") ? 9 : !strcmp(g->board, "Namco System 10") ? 10
	     : 5;   // (5: Baraduke, Sky Kid, Pac-Land, Mappy, Rally-X, Galaga, Gaplus)
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_namco = {
	"namco", "Namco",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
