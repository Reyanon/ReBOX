/*  The SNK module (rbx_module.h): the Neo Geo MVS, its driver and game table, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/neogeo.inc"
#include "gen/neopcb.inc"
#include "gen/snk68.inc"
#include "gen/prehisle.inc"
#include "gen/alpha68k.inc"
#include "gen/alpha68k_i.inc"
#include "gen/alpha68k_n.inc"
#include "gen/snk.inc"
#include "gen/snk6502.inc"
#include "gen/bbusters.inc"
#include "gen/mechatt.inc"
#include "gen/mainsnk.inc"
#include "gen/munchmo.inc"
#include "gen/lasso.inc"
#include "gen/equites.inc"
#include "gen/splendor.inc"
#include "gen/champbas.inc"
#include "hacks.inc"   // (Neo Geo hacks added on request, ADR-232)

extern const rbx_driver rbx_drv_neogeo;
extern const rbx_driver rbx_drv_snk68;
extern const rbx_driver rbx_drv_prehisle;
extern const rbx_driver rbx_drv_alpha68k;
extern const rbx_driver rbx_drv_alpha68k_n;
extern const rbx_driver rbx_drv_snk;
extern const rbx_driver rbx_drv_snk6502;
extern const rbx_driver rbx_drv_bbusters;
extern const rbx_driver rbx_drv_mainsnk;
extern const rbx_driver rbx_drv_munchmo;
extern const rbx_driver rbx_drv_lasso;
extern const rbx_driver rbx_drv_equites;
extern const rbx_driver rbx_drv_champbas;

static const rbx_board_tab s_boards[] = {
	{ neogeo_games, NEOGEO_GAME_COUNT, &rbx_drv_neogeo },
	{ neogeo_hack_games, NEOGEO_HACK_GAME_COUNT, &rbx_drv_neogeo },
	{ neopcb_games, NEOPCB_GAME_COUNT, &rbx_drv_neogeo },
	{ snk68_games, SNK68_GAME_COUNT, &rbx_drv_snk68 },
	{ prehisle_games, PREHISLE_GAME_COUNT, &rbx_drv_prehisle },
	{ alpha68k_games, ALPHA68K_GAME_COUNT, &rbx_drv_alpha68k },
	{ alpha68k_i_games, ALPHA68K_I_GAME_COUNT, &rbx_drv_alpha68k_n },
	{ alpha68k_n_games, ALPHA68K_N_GAME_COUNT, &rbx_drv_alpha68k_n },
	{ snk_games, SNK_GAME_COUNT, &rbx_drv_snk },
	{ snk6502_games, SNK6502_GAME_COUNT, &rbx_drv_snk6502 },
	{ bbusters_games, BBUSTERS_GAME_COUNT, &rbx_drv_bbusters },
	{ mechatt_games, MECHATT_GAME_COUNT, &rbx_drv_bbusters },
	{ mainsnk_games, MAINSNK_GAME_COUNT, &rbx_drv_mainsnk },
	{ munchmo_games, MUNCHMO_GAME_COUNT, &rbx_drv_munchmo },
	{ lasso_games, LASSO_GAME_COUNT, &rbx_drv_lasso },
	{ equites_games, EQUITES_GAME_COUNT, &rbx_drv_equites },
	{ splendor_games, SPLENDOR_GAME_COUNT, &rbx_drv_equites },
	{ champbas_games, CHAMPBAS_GAME_COUNT, &rbx_drv_champbas },
};

static const char *const s_groups[] = { "Neo Geo", "SNK 68000", "Prehistoric Isle", "Alpha 68K", "Alpha 68K I", "Alpha 68K N", "SNK Triple Z80",
                                     "SNK 6502", "Beast Busters", "SNK Z80", "Alpha Denshi" };

static int group(const rbx_game *g)
{
	return !strcmp(g->board, "SNK 68000") ? 1 : !strcmp(g->board, "SNK Prehistoric Isle") ? 2
	     : !strcmp(g->board, "SNK Alpha 68K") ? 3 : !strcmp(g->board, "SNK Alpha 68K I") ? 4
	     : !strcmp(g->board, "SNK Alpha 68K N") ? 5 : !strcmp(g->board, "SNK Triple Z80") ? 6
	     : (!strcmp(g->board, "SNK 6502") || !strcmp(g->board, "SNK Lasso")) ? 7
	     : (!strcmp(g->board, "SNK Beast Busters") || !strcmp(g->board, "SNK Mechanized Attack")) ? 8
	     : (!strcmp(g->board, "SNK Main Event") || !strcmp(g->board, "SNK Munch Mobile")) ? 9
	     : !strncmp(g->board, "Alpha Denshi", 12) ? 10 : 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_snk = {
	"snk", "SNK",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
