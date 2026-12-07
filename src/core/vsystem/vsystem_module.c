/*  The Video System module (rbx_module.h): the boards of MAME's vsystem/pspikes.cpp, aerofgt.cpp and the others, their drivers and
    game tables, and the game list's tabs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/pspikes.inc"
#include "gen/aerofgt.inc"
#include "gen/welltris.inc"
#include "gen/pipedrm.inc"
#include "gen/tail2nos.inc"
#include "gen/rpunch.inc"
#include "gen/taotaido.inc"
#include "gen/suprslam.inc"
#include "gen/crshrace.inc"
#include "gen/f1gp.inc"
#include "gen/inufuku.inc"
#include "gen/gstriker.inc"

extern const rbx_driver rbx_drv_pspikes, rbx_drv_aerofgt, rbx_drv_welltris, rbx_drv_pipedrm, rbx_drv_tail2nos, rbx_drv_rpunch, rbx_drv_taotaido, rbx_drv_suprslam, rbx_drv_crshrace, rbx_drv_f1gp;
extern const rbx_driver rbx_drv_inufuku;
extern const rbx_driver rbx_drv_gstriker;

static const rbx_board_tab s_boards[] = {
	{ pspikes_games, PSPIKES_GAME_COUNT, &rbx_drv_pspikes },
	{ aerofgt_games, AEROFGT_GAME_COUNT, &rbx_drv_aerofgt },
	{ welltris_games, WELLTRIS_GAME_COUNT, &rbx_drv_welltris },
	{ pipedrm_games, PIPEDRM_GAME_COUNT, &rbx_drv_pipedrm },
	{ tail2nos_games, TAIL2NOS_GAME_COUNT, &rbx_drv_tail2nos },
	{ rpunch_games, RPUNCH_GAME_COUNT, &rbx_drv_rpunch },
	{ taotaido_games, TAOTAIDO_GAME_COUNT, &rbx_drv_taotaido },
	{ suprslam_games, SUPRSLAM_GAME_COUNT, &rbx_drv_suprslam },
	{ crshrace_games, CRSHRACE_GAME_COUNT, &rbx_drv_crshrace },
	{ f1gp_games, F1GP_GAME_COUNT, &rbx_drv_f1gp },
	{ inufuku_games, INUFUKU_GAME_COUNT, &rbx_drv_inufuku },
	{ gstriker_games, GSTRIKER_GAME_COUNT, &rbx_drv_gstriker },
};

static const char *const s_groups[] = { "Power Spikes", "Aero Fighters", "Misc" };

// the boards after the first two, in the order of their tab (Misc)
static const char *const s_others[] = { "Video System F-1 Grand Prix", "Video System Lethal Crash Race", "Video System Super Slams", "Video System Tao Taido", "Video System Rabbit Punch", "Video System Tail to Nose", "Video System Pipe Dream", "Video System Welltris" };

static int board_order(const char *board)
{
	if (!strcmp(board, "Video System Power Spikes"))
		return 0;
	if (!strcmp(board, "Video System Aero Fighters"))
		return 1;
	for (int i = 0; i < (int)(sizeof(s_others) / sizeof(s_others[0])); i++)
		if (!strcmp(board, s_others[i]))
			return 2 + i;
	return 1000;
}

static int group(const rbx_game *g)
{
	const int o = board_order(g->board);
	return o < 2 ? o : 2;
}

const rbx_module rbx_mod_vsystem = {
	"vsystem", "Video System",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
