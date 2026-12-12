/*  The Misc module (rbx_module.h): single boards of small makers (MAME misc/*.cpp and the like), their driver and
    game tables, and the game list's tabs.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "../rbx_module.h"

#include <string.h>

#include "gen/epos.inc"
#include "gen/phoenix.inc"
#include "gen/bagman.inc"
#include "gen/ambush.inc"
#include "gen/astinvad.inc"
#include "gen/crgolf.inc"
#include "gen/kangaroo.inc"
#include "gen/funkybee.inc"
#include "gen/arabian.inc"
#include "gen/k3.inc"
#include "gen/gumbo.inc"
#include "gen/uapce.inc"
#include "gen/stlforce.inc"
#include "gen/crospang.inc"
#include "gen/route16.inc"
#include "gen/freekick.inc"
#include "gen/gcpinbal.inc"
#include "gen/shangkid.inc"
#include "gen/shanghai.inc"
#include "gen/shangha3.inc"
#include "gen/markham.inc"
#include "gen/ikki.inc"
#include "gen/flower.inc"
#include "gen/mermaid.inc"
#include "gen/gotya.inc"
#include "gen/spiders.inc"
#include "gen/vamphalf.inc"
#include "gen/limenko.inc"
#include "gen/gottlieb.inc"
#include "gen/ddenlovr.inc"
#include "gen/itech8.inc"
#include "gen/itech32.inc"
#include "gen/cvs.inc"
#include "gen/unico.inc"
#include "gen/dreamwld.inc"
#include "gen/tickee.inc"
#include "gen/lethalj.inc"
#include "gen/tugboat.inc"
#include "gen/naughtyb.inc"
#include "gen/lazercmd.inc"
#include "gen/meadows.inc"
#include "gen/realbrk.inc"
#include "gen/fantland.inc"
#include "gen/fitfight.inc"
#include "gen/killcom.inc"
#include "gen/thief.inc"
#include "gen/oneshot.inc"
#include "gen/gotcha.inc"
#include "gen/cedmag.inc"
#include "gen/ohmygod.inc"
#include "gen/zerozone.inc"
#include "gen/twins.inc"

extern const rbx_driver rbx_drv_cvs, rbx_drv_unico, rbx_drv_dreamwld, rbx_drv_tickee, rbx_drv_lethalj, rbx_drv_tugboat, rbx_drv_naughtyb, rbx_drv_lazercmd, rbx_drv_meadows, rbx_drv_realbrk, rbx_drv_fantland, rbx_drv_fitfight,
                         rbx_drv_killcom, rbx_drv_thief;
extern const rbx_driver rbx_drv_oneshot, rbx_drv_gotcha;
extern const rbx_driver rbx_drv_cedmag;
extern const rbx_driver rbx_drv_flower, rbx_drv_mermaid;
extern const rbx_driver rbx_drv_gotya, rbx_drv_spiders;
extern const rbx_driver rbx_drv_epos, rbx_drv_phoenix, rbx_drv_bagman;
extern const rbx_driver rbx_drv_ambush;
extern const rbx_driver rbx_drv_astinvad;
extern const rbx_driver rbx_drv_crgolf;
extern const rbx_driver rbx_drv_kangaroo;
extern const rbx_driver rbx_drv_funkybee;
extern const rbx_driver rbx_drv_arabian;
extern const rbx_driver rbx_drv_ohmygod;
extern const rbx_driver rbx_drv_zerozone;
extern const rbx_driver rbx_drv_twins;
extern const rbx_driver rbx_drv_k3, rbx_drv_crospang, rbx_drv_route16, rbx_drv_freekick;
extern const rbx_driver rbx_drv_gumbo, rbx_drv_stlforce, rbx_drv_uapce;
extern const rbx_driver rbx_drv_gcpinbal, rbx_drv_shanghai, rbx_drv_shangha3, rbx_drv_markham;
extern const rbx_driver rbx_drv_shangkid, rbx_drv_gottlieb, rbx_drv_ddenlovr;
extern const rbx_driver rbx_drv_vamphalf, rbx_drv_limenko, rbx_drv_itech8, rbx_drv_itech32;

static const rbx_board_tab s_boards[] = {
	{ epos_games, EPOS_GAME_COUNT, &rbx_drv_epos },
	{ phoenix_games, PHOENIX_GAME_COUNT, &rbx_drv_phoenix },
	{ bagman_games, BAGMAN_GAME_COUNT, &rbx_drv_bagman },
	{ ambush_games, AMBUSH_GAME_COUNT, &rbx_drv_ambush },
	{ astinvad_games, ASTINVAD_GAME_COUNT, &rbx_drv_astinvad },
	{ crgolf_games, CRGOLF_GAME_COUNT, &rbx_drv_crgolf },
	{ kangaroo_games, KANGAROO_GAME_COUNT, &rbx_drv_kangaroo },
	{ funkybee_games, FUNKYBEE_GAME_COUNT, &rbx_drv_funkybee },
	{ arabian_games, ARABIAN_GAME_COUNT, &rbx_drv_arabian },
	{ k3_games, K3_GAME_COUNT, &rbx_drv_k3 },
	{ gumbo_games, GUMBO_GAME_COUNT, &rbx_drv_gumbo },
	{ uapce_games, UAPCE_GAME_COUNT, &rbx_drv_uapce },
	{ stlforce_games, STLFORCE_GAME_COUNT, &rbx_drv_stlforce },
	{ crospang_games, CROSPANG_GAME_COUNT, &rbx_drv_crospang },
	{ route16_games, ROUTE16_GAME_COUNT, &rbx_drv_route16 },
	{ freekick_games, FREEKICK_GAME_COUNT, &rbx_drv_freekick },
	{ gcpinbal_games, GCPINBAL_GAME_COUNT, &rbx_drv_gcpinbal },
	{ shangkid_games, SHANGKID_GAME_COUNT, &rbx_drv_shangkid },
	{ shanghai_games, SHANGHAI_GAME_COUNT, &rbx_drv_shanghai },
	{ shangha3_games, SHANGHA3_GAME_COUNT, &rbx_drv_shangha3 },
	{ markham_games, MARKHAM_GAME_COUNT, &rbx_drv_markham },
	{ ikki_games, IKKI_GAME_COUNT, &rbx_drv_markham },
	{ flower_games, FLOWER_GAME_COUNT, &rbx_drv_flower },
	{ mermaid_games, MERMAID_GAME_COUNT, &rbx_drv_mermaid },
	{ gotya_games, GOTYA_GAME_COUNT, &rbx_drv_gotya },
	{ spiders_games, SPIDERS_GAME_COUNT, &rbx_drv_spiders },
	{ vamphalf_games, VAMPHALF_GAME_COUNT, &rbx_drv_vamphalf },
	{ limenko_games, LIMENKO_GAME_COUNT, &rbx_drv_limenko },
	{ gottlieb_games, GOTTLIEB_GAME_COUNT, &rbx_drv_gottlieb },
	{ ddenlovr_games, DDENLOVR_GAME_COUNT, &rbx_drv_ddenlovr },
	{ itech8_games, ITECH8_GAME_COUNT, &rbx_drv_itech8 },
	{ itech32_games, ITECH32_GAME_COUNT, &rbx_drv_itech32 },
	{ cvs_games, CVS_GAME_COUNT, &rbx_drv_cvs },
	{ unico_games, UNICO_GAME_COUNT, &rbx_drv_unico },
	{ dreamwld_games, DREAMWLD_GAME_COUNT, &rbx_drv_dreamwld },
	{ tickee_games, TICKEE_GAME_COUNT, &rbx_drv_tickee },
	{ lethalj_games, LETHALJ_GAME_COUNT, &rbx_drv_lethalj },
	{ tugboat_games, TUGBOAT_GAME_COUNT, &rbx_drv_tugboat },
	{ naughtyb_games, NAUGHTYB_GAME_COUNT, &rbx_drv_naughtyb },
	{ lazercmd_games, LAZERCMD_GAME_COUNT, &rbx_drv_lazercmd },
	{ meadows_games, MEADOWS_GAME_COUNT, &rbx_drv_meadows },
	{ realbrk_games, REALBRK_GAME_COUNT, &rbx_drv_realbrk },
	{ fantland_games, FANTLAND_GAME_COUNT, &rbx_drv_fantland },
	{ fitfight_games, FITFIGHT_GAME_COUNT, &rbx_drv_fitfight },
	{ killcom_games, KILLCOM_GAME_COUNT, &rbx_drv_killcom },
	{ thief_games, THIEF_GAME_COUNT, &rbx_drv_thief },
	{ oneshot_games, ONESHOT_GAME_COUNT, &rbx_drv_oneshot },
	{ gotcha_games, GOTCHA_GAME_COUNT, &rbx_drv_gotcha },
	{ cedmag_games, CEDMAG_GAME_COUNT, &rbx_drv_cedmag },
	{ ohmygod_games, OHMYGOD_GAME_COUNT, &rbx_drv_ohmygod },
	{ zerozone_games, ZEROZONE_GAME_COUNT, &rbx_drv_zerozone },
	{ twins_games, TWINS_GAME_COUNT, &rbx_drv_twins },
};

static const char *const s_groups[] = { "Misc", "Phoenix", "Bagman", "Sun Electronics", "Hyperstone", "Gottlieb",
                                        "Dynax", "Incredible Tech", "Century", "Unico", "SemiCom" };

static int group(const rbx_game *g)
{
	if (!strcmp(g->board, "Amstar Phoenix"))
		return 1;
	if (!strcmp(g->board, "Valadon Bagman"))
		return 2;
	if (!strncmp(g->board, "Sun Electronics", 15))
		return 3;
	if (!strncmp(g->board, "Hyperstone", 10) || !strncmp(g->board, "Limenko", 7))
		return 4;
	if (!strcmp(g->board, "Gottlieb System 80"))
		return 5;
	if (!strcmp(g->board, "Dynax / Nakanihon") || !strcmp(g->board, "Nakanihon Real Break"))
		return 6;
	if (!strncmp(g->board, "Incredible Technologies", 23))
		return 7;
	if (!strcmp(g->board, "Century CVS"))
		return 8;
	if (!strcmp(g->board, "Unico"))
		return 9;
	if (!strcmp(g->board, "SemiCom 68020"))
		return 10;
	return 0;
}

static int board_order(const char *board)
{
	(void)board;
	return 0;
}

const rbx_module rbx_mod_misc = {
	"misc", "Misc",
	s_boards, (int)(sizeof(s_boards) / sizeof(s_boards[0])),
	s_groups, (int)(sizeof(s_groups) / sizeof(s_groups[0])),
	group, board_order,
};
