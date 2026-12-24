/*  The Sega module (rbx_module.h): Sega's boards (System 1 / 2, System 16A / 16B / 18, Out Run, Hang-On, X / Y-Board, System 24, System 32, System C / C2, ST-V, Mega Drive bootlegs, System E, VIC Dual, Zaxxon, Z80-3D, G80 vector / raster, the small boards of the Misc tab), their drivers and game tables, and the game list's tab.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/segas16a.inc"
#include "gen/segas16b.inc"
#include "gen/segas18.inc"
#include "gen/segaxbd.inc"
#include "gen/segaybd.inc"
#include "gen/segaorun.inc"
#include "gen/segahang.inc"
#include "gen/segas24.inc"
#include "gen/segas32.inc"
#include "gen/system1.inc"
#include "gen/segac2.inc"
#include "gen/stv.inc"
#include "gen/mdboot.inc"
#include "gen/ybox.inc"
#include "gen/megatech.inc"
#include "gen/megaplay.inc"
#include "gen/segae.inc"
#include "gen/vicdual.inc"
#include "gen/zaxxon.inc"
#include "gen/segag80v.inc"
#include "gen/segag80r.inc"
#include "gen/dotrikun.inc"
#include "gen/bankp.inc"
#include "gen/appoooh.inc"
#include "gen/suprloco.inc"
#include "gen/angelkds.inc"
#include "gen/blockade.inc"
#include "gen/deniam.inc"
#include "gen/turbo.inc"
#include "gen/model2.inc"

extern const rbx_driver rbx_drv_segas16a;
extern const rbx_driver rbx_drv_segas16b;
extern const rbx_driver rbx_drv_segas18;
extern const rbx_driver rbx_drv_segaxbd;
extern const rbx_driver rbx_drv_segaybd;
extern const rbx_driver rbx_drv_segaorun;
extern const rbx_driver rbx_drv_segahang;
extern const rbx_driver rbx_drv_segas24;
extern const rbx_driver rbx_drv_segas32;
extern const rbx_driver rbx_drv_system1;
extern const rbx_driver rbx_drv_segac2;
extern const rbx_driver rbx_drv_stv;
extern const rbx_driver rbx_drv_mdboot;
extern const rbx_driver rbx_drv_segae;
extern const rbx_driver rbx_drv_vicdual;
extern const rbx_driver rbx_drv_zaxxon;
extern const rbx_driver rbx_drv_segag80v;
extern const rbx_driver rbx_drv_segag80r;
extern const rbx_driver rbx_drv_dotrikun;
extern const rbx_driver rbx_drv_bankp;
extern const rbx_driver rbx_drv_appoooh;
extern const rbx_driver rbx_drv_suprloco;
extern const rbx_driver rbx_drv_angelkds;
extern const rbx_driver rbx_drv_blockade;
extern const rbx_driver rbx_drv_deniam;
extern const rbx_driver rbx_drv_turbo;
extern const rbx_driver rbx_drv_model2;

static const rbx_board_tab s_boards[] = {
	{ segas16a_games, SEGAS16A_GAME_COUNT, &rbx_drv_segas16a },
	{ segas16b_games, SEGAS16B_GAME_COUNT, &rbx_drv_segas16b },
	{ segas18_games, SEGAS18_GAME_COUNT, &rbx_drv_segas18 },
	{ segaxbd_games, SEGAXBD_GAME_COUNT, &rbx_drv_segaxbd },
	{ segaybd_games, SEGAYBD_GAME_COUNT, &rbx_drv_segaybd },
	{ segaorun_games, SEGAORUN_GAME_COUNT, &rbx_drv_segaorun },
	{ segahang_games, SEGAHANG_GAME_COUNT, &rbx_drv_segahang },
	{ segas24_games, SEGAS24_GAME_COUNT, &rbx_drv_segas24 },
	{ segas32_games, SEGAS32_GAME_COUNT, &rbx_drv_segas32 },
	{ system1_games, SYSTEM1_GAME_COUNT, &rbx_drv_system1 },
	{ segac2_games, SEGAC2_GAME_COUNT, &rbx_drv_segac2 },
	{ stv_games, STV_GAME_COUNT, &rbx_drv_stv },
	{ mdboot_games, MDBOOT_GAME_COUNT, &rbx_drv_mdboot },
	{ ybox_games, YBOX_GAME_COUNT, &rbx_drv_mdboot },
	{ megatech_games, MEGATECH_GAME_COUNT, &rbx_drv_mdboot },
	{ megaplay_games, MEGAPLAY_GAME_COUNT, &rbx_drv_mdboot },
	{ segae_games, SEGAE_GAME_COUNT, &rbx_drv_segae },
	{ vicdual_games, VICDUAL_GAME_COUNT, &rbx_drv_vicdual },
	{ zaxxon_games, ZAXXON_GAME_COUNT, &rbx_drv_zaxxon },
	{ segag80v_games, SEGAG80V_GAME_COUNT, &rbx_drv_segag80v },
	{ segag80r_games, SEGAG80R_GAME_COUNT, &rbx_drv_segag80r },
	{ dotrikun_games, DOTRIKUN_GAME_COUNT, &rbx_drv_dotrikun },
	{ bankp_games, BANKP_GAME_COUNT, &rbx_drv_bankp },
	{ appoooh_games, APPOOOH_GAME_COUNT, &rbx_drv_appoooh },
	{ suprloco_games, SUPRLOCO_GAME_COUNT, &rbx_drv_suprloco },
	{ angelkds_games, ANGELKDS_GAME_COUNT, &rbx_drv_angelkds },
	{ blockade_games, BLOCKADE_GAME_COUNT, &rbx_drv_blockade },
	{ deniam_games, DENIAM_GAME_COUNT, &rbx_drv_deniam },
	{ turbo_games, TURBO_GAME_COUNT, &rbx_drv_turbo },
	{ model2_games, MODEL2_GAME_COUNT, &rbx_drv_model2 },
};

static const char *const s_groups[] = { "System 16", "X-Board", "Y-Board", "System 24", "System 32", "Out Run", "System 1", "System C", "Mega Drive", "System E", "VIC Dual", "Zaxxon", "G80", "Misc", "ST-V", "Model 2" };

static int group(const rbx_game *g)
{
	return strcmp(g->board, "Sega X-Board") == 0 ? 1 : strcmp(g->board, "Sega Y-Board") == 0 ? 2
	     : strcmp(g->board, "Sega System 24") == 0 ? 3 : strcmp(g->board, "Sega System 32") == 0 ? 4
	     : strcmp(g->board, "Sega Out Run") == 0 || strcmp(g->board, "Sega Hang-On") == 0 ? 5 : strcmp(g->board, "Sega System 1") == 0 ? 6
	     : strcmp(g->board, "Sega System C2") == 0 ? 7
	     : strcmp(g->board, "Sega Mega Drive Bootleg") == 0 || strcmp(g->board, "Sega Mega-Tech") == 0 ||
	       strcmp(g->board, "Sega Mega Play") == 0 ? 8
	     : strcmp(g->board, "Sega System E") == 0 ? 9
	     : strcmp(g->board, "Sega VIC Dual") == 0 ? 10
	     : strcmp(g->board, "Sega Zaxxon") == 0 ? 11
	     : strncmp(g->board, "Sega G80", 8) == 0 ? 12
	     : strcmp(g->board, "Sega Dottori Kun") == 0 || strcmp(g->board, "Sanritsu Bank Panic") == 0
	       || strcmp(g->board, "Sanritsu Appoooh") == 0
	       || strcmp(g->board, "Sega Super Locomotive") == 0
	       || strcmp(g->board, "Sega Angel Kids") == 0
	       || strcmp(g->board, "Sega Z80-3D") == 0
	       || strcmp(g->board, "Deniam 16") == 0 ? 13
	     : strcmp(g->board, "Sega ST-V") == 0 ? 14 : strcmp(g->board, "Sega Model 2") == 0 ? 15 : 0;
}

static int board_order(const char *board)
{
	return strcmp(board, "Sega System 16A") == 0 ? 0 : strcmp(board, "Sega System 16B") == 0 ? 1
	     : strcmp(board, "Sega System 18") == 0 ? 2 : strcmp(board, "Sega System 32") == 0 ? 4
	     : strcmp(board, "Sega System 1") == 0 ? 5 : 3;
}

const rbx_module rbx_mod_sega = {
	"sega", "Sega",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
