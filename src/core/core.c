/*  ReBOX core: game table, ROM loading, MAME-style input ports and DIP switches, video
    conversion, audio resampling and save states. Board drivers live in boards/.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "rbx.h"
#include "rbx_core.h"
#include "rbx_module.h"
#include "zip.h"
#include "cheat_cpu.h"
#include "cpu/tms57002/tms57002.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <zlib.h>
#if defined(__NEWLIB__) || defined(__GLIBC__)
#include <malloc.h>   // (mallinfo: the loading's heap log)
#endif

// ---- the sampled activity (rbx_prof.h, ADR-155) ----
volatile uint8_t rbx_prof_cur;
volatile uint32_t rbx_prof_pc;
int rbx_prof_pc_on;
volatile uint32_t *volatile rbx_prof_pc_src = &rbx_prof_pc;
#ifdef RBX_PROF_CNT
unsigned long long rbx_prof_cnt;
#endif
static const char *s_prof_names[RBX_PROF_IDS] = {
	"other", "front", "draw", "swap", "input", "driver", "video out", "audio out", "wait", "rom read", "io wait",
	"fe pad", "fe audio", "fe ticks",
};
void rbx_prof_name(unsigned first, const char *const *names, unsigned n)
{
	for (unsigned i = 0; i < n && first + i < RBX_PROF_IDS; i++)
		s_prof_names[first + i] = names[i];
}
const char *rbx_prof_get_name(unsigned id)
{
	return id < RBX_PROF_IDS && s_prof_names[id] ? s_prof_names[id] : "";
}

// ---- game tables: the modules' boards, in this order (rbx_module.h) ----
#ifdef RBX_MOD_TAITO
extern const rbx_module rbx_mod_taito;
#endif
#ifdef RBX_MOD_DECO
extern const rbx_module rbx_mod_deco;
#endif
#ifdef RBX_MOD_KONAMI
extern const rbx_module rbx_mod_konami;
#endif
#ifdef RBX_MOD_SETA
extern const rbx_module rbx_mod_seta;
#endif
#ifdef RBX_MOD_IREM
extern const rbx_module rbx_mod_irem;
#endif
#ifdef RBX_MOD_IGS
extern const rbx_module rbx_mod_igs;
#endif
#ifdef RBX_MOD_CAVE
extern const rbx_module rbx_mod_cave;
#endif
#ifdef RBX_MOD_TOAPLAN
extern const rbx_module rbx_mod_toaplan;
#endif
#ifdef RBX_MOD_CAPCOM
extern const rbx_module rbx_mod_capcom;
#endif
#ifdef RBX_MOD_SNK
extern const rbx_module rbx_mod_snk;
#endif
#ifdef RBX_MOD_SEGA
extern const rbx_module rbx_mod_sega;
#endif
#ifdef RBX_MOD_PSIKYO
extern const rbx_module rbx_mod_psikyo;
#endif
#ifdef RBX_MOD_NMK
extern const rbx_module rbx_mod_nmk;
#endif
#ifdef RBX_MOD_NAMCO
extern const rbx_module rbx_mod_namco;
#endif
#ifdef RBX_MOD_KANEKO
extern const rbx_module rbx_mod_kaneko;
#endif
#ifdef RBX_MOD_VSYSTEM
extern const rbx_module rbx_mod_vsystem;
#endif
#ifdef RBX_MOD_JALECO
extern const rbx_module rbx_mod_jaleco;
#endif
#ifdef RBX_MOD_SEIBU
extern const rbx_module rbx_mod_seibu;
#endif
#ifdef RBX_MOD_TECHNOS
extern const rbx_module rbx_mod_technos;
#endif
#ifdef RBX_MOD_ATARI
extern const rbx_module rbx_mod_atari;
#endif
#ifdef RBX_MOD_TECMO
extern const rbx_module rbx_mod_tecmo;
#endif
#ifdef RBX_MOD_MIDWAY
extern const rbx_module rbx_mod_midway;
#endif
#ifdef RBX_MOD_METRO
extern const rbx_module rbx_mod_metro;
#endif
#ifdef RBX_MOD_FUUKI
extern const rbx_module rbx_mod_fuuki;
#endif
#ifdef RBX_MOD_EOLITH
extern const rbx_module rbx_mod_eolith;
#endif
#ifdef RBX_MOD_GAELCO
extern const rbx_module rbx_mod_gaelco;
#endif
#ifdef RBX_MOD_ESD
extern const rbx_module rbx_mod_esd;
#endif
#ifdef RBX_MOD_YUNSUNG
extern const rbx_module rbx_mod_yunsung;
#endif
#ifdef RBX_MOD_DOOYONG
extern const rbx_module rbx_mod_dooyong;
#endif
#ifdef RBX_MOD_NINTENDO
extern const rbx_module rbx_mod_nintendo;
#endif
#ifdef RBX_MOD_SUNA
extern const rbx_module rbx_mod_suna;
#endif
#ifdef RBX_MOD_ORCA
extern const rbx_module rbx_mod_orca;
#endif
#ifdef RBX_MOD_CINEMATRONICS
extern const rbx_module rbx_mod_cinematronics;
#endif
#ifdef RBX_MOD_MISC
extern const rbx_module rbx_mod_misc;
#endif
#ifdef RBX_MOD_UNIVERSAL
extern const rbx_module rbx_mod_universal;
#endif
#ifdef RBX_MOD_UPL
extern const rbx_module rbx_mod_upl;
#endif
#ifdef RBX_MOD_EXIDY
extern const rbx_module rbx_mod_exidy;
#endif
#ifdef RBX_MOD_PLAYMARK
extern const rbx_module rbx_mod_playmark;
#endif
#ifdef RBX_MOD_NICHIBUTSU
extern const rbx_module rbx_mod_nichibutsu;
#endif
#ifdef RBX_MOD_SONY
extern const rbx_module rbx_mod_sony;
#endif
static const rbx_module *const s_modules[] = {
#ifdef RBX_MOD_TAITO
	&rbx_mod_taito,
#endif
#ifdef RBX_MOD_DECO
	&rbx_mod_deco,
#endif
#ifdef RBX_MOD_KONAMI
	&rbx_mod_konami,
#endif
#ifdef RBX_MOD_SETA
	&rbx_mod_seta,
#endif
#ifdef RBX_MOD_IREM
	&rbx_mod_irem,
#endif
#ifdef RBX_MOD_IGS
	&rbx_mod_igs,
#endif
#ifdef RBX_MOD_CAVE
	&rbx_mod_cave,
#endif
#ifdef RBX_MOD_TOAPLAN
	&rbx_mod_toaplan,
#endif
#ifdef RBX_MOD_CAPCOM
	&rbx_mod_capcom,
#endif
#ifdef RBX_MOD_SNK
	&rbx_mod_snk,
#endif
#ifdef RBX_MOD_SEGA
	&rbx_mod_sega,
#endif
#ifdef RBX_MOD_PSIKYO
	&rbx_mod_psikyo,
#endif
#ifdef RBX_MOD_NMK
	&rbx_mod_nmk,
#endif
#ifdef RBX_MOD_NAMCO
	&rbx_mod_namco,
#endif
#ifdef RBX_MOD_KANEKO
	&rbx_mod_kaneko,
#endif
#ifdef RBX_MOD_VSYSTEM
	&rbx_mod_vsystem,
#endif
#ifdef RBX_MOD_JALECO
	&rbx_mod_jaleco,
#endif
#ifdef RBX_MOD_SEIBU
	&rbx_mod_seibu,
#endif
#ifdef RBX_MOD_TECHNOS
	&rbx_mod_technos,
#endif
#ifdef RBX_MOD_ATARI
	&rbx_mod_atari,
#endif
#ifdef RBX_MOD_TECMO
	&rbx_mod_tecmo,
#endif
#ifdef RBX_MOD_MIDWAY
	&rbx_mod_midway,
#endif
#ifdef RBX_MOD_METRO
	&rbx_mod_metro,
#endif
#ifdef RBX_MOD_FUUKI
	&rbx_mod_fuuki,
#endif
#ifdef RBX_MOD_EOLITH
	&rbx_mod_eolith,
#endif
#ifdef RBX_MOD_GAELCO
	&rbx_mod_gaelco,
#endif
#ifdef RBX_MOD_ESD
	&rbx_mod_esd,
#endif
#ifdef RBX_MOD_YUNSUNG
	&rbx_mod_yunsung,
#endif
#ifdef RBX_MOD_DOOYONG
	&rbx_mod_dooyong,
#endif
#ifdef RBX_MOD_NINTENDO
	&rbx_mod_nintendo,
#endif
#ifdef RBX_MOD_SUNA
	&rbx_mod_suna,
#endif
#ifdef RBX_MOD_ORCA
	&rbx_mod_orca,
#endif
#ifdef RBX_MOD_CINEMATRONICS
	&rbx_mod_cinematronics,
#endif
#ifdef RBX_MOD_MISC
	&rbx_mod_misc,
#endif
#ifdef RBX_MOD_UNIVERSAL
	&rbx_mod_universal,
#endif
#ifdef RBX_MOD_UPL
	&rbx_mod_upl,
#endif
#ifdef RBX_MOD_EXIDY
	&rbx_mod_exidy,
#endif
#ifdef RBX_MOD_PLAYMARK
	&rbx_mod_playmark,
#endif
#ifdef RBX_MOD_NICHIBUTSU
	&rbx_mod_nichibutsu,
#endif
#ifdef RBX_MOD_SONY
	&rbx_mod_sony,
#endif
};
#define NMODULES ((int)(sizeof(s_modules) / sizeof(s_modules[0])))

// the users' sets (rbx_user_game_add): after the built-in games, each the game of its base (a built-in index)
#define MAX_USER_GAMES 512
static RBX_KEEP struct { char set[32], parent[32], title[192]; int base; } s_user[MAX_USER_GAMES];
static RBX_KEEP int s_nuser;
static int s_builtin = -1;   // (the built-in games' count, counted once)
static const char *s_user_zip;   // (the running user's set: its zip read first, load_roms)

static int builtin_count(void)
{
	if (s_builtin < 0) {
		int n = 0;
		for (int m = 0; m < NMODULES; m++)
			for (int b = 0; b < s_modules[m]->nboards; b++)
				n += s_modules[m]->boards[b].count;
		s_builtin = n;
	}
	return s_builtin;
}

// the boards' first game numbers, made once: a game's board by a binary search (the walk over every module's boards
// was in each name / title / flags lookup: thousands of them in the list's scan and sort at start)
#define MAX_BOARD_IDX 1024
static struct { int start; const rbx_board_tab *t; int m; } s_bidx[MAX_BOARD_IDX];
static int s_nbidx = -1;
static void board_index(void)
{
	int n = 0, at = 0;
	for (int m = 0; m < NMODULES; m++)
		for (int b = 0; b < s_modules[m]->nboards && n < MAX_BOARD_IDX; b++) {
			s_bidx[n].start = at;
			s_bidx[n].t = &s_modules[m]->boards[b];
			s_bidx[n].m = m;
			at += s_modules[m]->boards[b].count;
			n++;
		}
	s_nbidx = n;
}
static const rbx_game *game_at_mod(int i, const rbx_driver **drv, int *mod)
{
	if (i >= builtin_count() && i - builtin_count() < s_nuser)
		i = s_user[i - builtin_count()].base;
	if (s_nbidx < 0)
		board_index();
	if (i < 0 || !s_nbidx)
		return NULL;
	int lo = 0, hi = s_nbidx - 1;   // (the last board whose start is <= i)
	while (lo < hi) {
		const int mid = (lo + hi + 1) / 2;
		if (s_bidx[mid].start <= i)
			lo = mid;
		else
			hi = mid - 1;
	}
	const rbx_board_tab *t = s_bidx[lo].t;
	i -= s_bidx[lo].start;
	if (i >= t->count)
		return NULL;
	if (drv)
		*drv = t->drv;
	if (mod)
		*mod = s_bidx[lo].m;
	return &t->games[i];
}
static const rbx_game *game_at(int i, const rbx_driver **drv) { return game_at_mod(i, drv, NULL); }

int rbx_game_count(void) { return builtin_count() + s_nuser; }

static int user_of(int i) { return i >= builtin_count() && i - builtin_count() < s_nuser ? i - builtin_count() : -1; }

int rbx_user_game_add(const char *set, const char *parent, const char *title)
{
	if (!set || !set[0] || !parent || strlen(set) >= sizeof(s_user[0].set) || strlen(parent) >= sizeof(s_user[0].parent) ||
	    s_nuser >= MAX_USER_GAMES || rbx_game_find(set) >= 0)
		return -1;
	int base = rbx_game_find(parent);
	if (base < 0)
		return -1;
	if (user_of(base) >= 0)   // (a user's set made from another: the same built-in game)
		base = s_user[user_of(base)].base;
	const int u = s_nuser;
	snprintf(s_user[u].set, sizeof(s_user[u].set), "%s", set);
	snprintf(s_user[u].parent, sizeof(s_user[u].parent), "%s", parent);
	if (title && title[0])
		snprintf(s_user[u].title, sizeof(s_user[u].title), "%s", title);
	else
		snprintf(s_user[u].title, sizeof(s_user[u].title), "%s [%s]", rbx_game_title(rbx_game_find(parent)), set);
	s_user[u].base = base;
	s_nuser++;
	return builtin_count() + u;
}

int rbx_module_count(void) { return NMODULES; }
const char *rbx_module_id(int m) { return m >= 0 && m < NMODULES ? s_modules[m]->id : NULL; }
const char *rbx_module_name(int m) { return m >= 0 && m < NMODULES ? s_modules[m]->name : NULL; }
int rbx_game_module(int i)
{
	int m = -1;
	game_at_mod(i, NULL, &m);
	return m;
}
// the game's tab (the module's group) and its place in the tab order (modules in order, then their groups)
const char *rbx_game_group(int i)
{
	int m = -1;
	const rbx_game *g = game_at_mod(i, NULL, &m);
	return g ? s_modules[m]->groups[s_modules[m]->group(g)] : NULL;
}
int rbx_game_group_order(int i)
{
	int m = -1;
	const rbx_game *g = game_at_mod(i, NULL, &m);
	return g ? m * 100 + s_modules[m]->group(g) : 100 * NMODULES;
}
int rbx_board_order(const char *board)
{
	for (int m = 0; m < NMODULES; m++) {   // (the first module that knows the board; modules in order)
		const int o = s_modules[m]->board_order(board);
		if (o < 1000)
			return m * 10000 + o;
	}
	return 10000 * NMODULES + 1000;
}
const char *rbx_game_set(int i)
{
	if (user_of(i) >= 0)
		return s_user[user_of(i)].set;
	const rbx_game *g = game_at(i, NULL);
	return g ? g->set : NULL;
}
const char *rbx_game_parent(int i)
{
	if (user_of(i) >= 0)
		return s_user[user_of(i)].parent;
	const rbx_game *g = game_at(i, NULL);
	return g ? g->parent : NULL;
}
static const rbx_game *find_game(const char *set);
int rbx_game_rom_files(int i, void (*cb)(const char *name, uint32_t size, uint32_t crc, void *user), void *user)
{
	const rbx_game *g = game_at(i, NULL);
	if (!g || !g->loads)
		return 0;
	int n = 0;
	for (const rbx_rom_load *l = g->loads; l->op != RBX_ROM_END; l++) {
		if (l->op != RBX_ROM_LOAD || !l->file || !l->crc)
			continue;
		int seen = 0;   // (a file loaded twice, e.g. into two regions: once)
		for (const rbx_rom_load *q = g->loads; q < l && !seen; q++)
			seen = q->op == RBX_ROM_LOAD && q->file && q->crc == l->crc && !strcmp(q->file, l->file);
		if (seen)
			continue;
		uint32_t size = l->length;   // (the file: the load and the CONTINUEs after it)
		for (const rbx_rom_load *q = l + 1; q->op == RBX_ROM_CONTINUE; q++)
			size += q->length;
		if (cb)
			cb(l->file, size, l->crc, user);
		n++;
	}
	return n;
}
int rbx_game_in_merged_zip(int i, const char *parent_zip)
{
	if (user_of(i) >= 0)
		return 0;
	const rbx_game *g = game_at(i, NULL);
	const rbx_game *p = g && g->parent ? find_game(g->parent) : NULL;
	if (!g || !p || !g->loads)
		return 0;
	// the clone's first ROM file that its parent does not load: in a merged set it is in the parent's zip
	uint32_t crc = 0;
	for (const rbx_rom_load *l = g->loads; l->op != RBX_ROM_END && !crc; l++) {
		if (l->op != RBX_ROM_LOAD || !l->file || !l->crc)
			continue;
		int shared = 0;
		for (const rbx_rom_load *q = p->loads; q && q->op != RBX_ROM_END && !shared; q++)
			shared = q->op == RBX_ROM_LOAD && q->crc == l->crc;
		if (!shared)
			crc = l->crc;
	}
	if (!crc)
		return 0;
	// (the parent's zips one at a time: the clones of a parent come together in the tables, so keep the last one;
	// the list's refresh and the check behind it may both scan: a lock)
	static RBX_KEEP rbx_zip *z;   // (RBX_KEEP: kept across games, the list's threads use it)
	static RBX_KEEP char zpath[256];
	static RBX_KEEP int lock;
	while (__atomic_exchange_n(&lock, 1, __ATOMIC_ACQUIRE))
		;
	if (strcmp(zpath, parent_zip)) {
		if (z)
			rbx_zip_close(z);
		z = rbx_zip_open(parent_zip);
		snprintf(zpath, sizeof(zpath), "%s", parent_zip);
	}
	int found = 0;
	for (int k = 0; z && k < rbx_zip_count(z) && !found; k++)
		found = rbx_zip_get(z, k) && rbx_zip_get(z, k)->crc == crc;
	__atomic_store_n(&lock, 0, __ATOMIC_RELEASE);
	return found;
}

const char *rbx_game_title(int i)
{
	if (user_of(i) >= 0)
		return s_user[user_of(i)].title;
	const rbx_game *g = game_at(i, NULL);
	return g ? g->title : NULL;
}
const char *rbx_game_year(int i) { const rbx_game *g = game_at(i, NULL); return g ? g->year : NULL; }
const char *rbx_game_maker(int i) { const rbx_game *g = game_at(i, NULL); return g ? g->maker : NULL; }
const char *rbx_game_board(int i) { const rbx_game *g = game_at(i, NULL); return g ? g->board : NULL; }
int rbx_game_rot(int i) { const rbx_game *g = game_at(i, NULL); return g ? g->rot : 0; }
#include "mahjong_sets.inc"
static int cmp_set(const void *k, const void *e) { return strcmp((const char *)k, *(const char *const *)e); }
int rbx_game_flags(int i)
{
	const rbx_driver *drv;
	const rbx_game *g = game_at(i, &drv);
	if (!g)
		return 0;
	const int mahjong = bsearch(g->set, k_mahjong_sets, sizeof(k_mahjong_sets) / sizeof(k_mahjong_sets[0]),
	                            sizeof(k_mahjong_sets[0]), cmp_set) != NULL;   // (no mahjong keys: mahjong_sets.inc)
	// (sets a driver turns down by name, its machine shared with a set it runs: 12-07 RC check, puzzloopkbl listed
	// as playable but its init failed)
	// (and the CPS3 sets without the SIMM flash, the CD sets: cps3.c turns them down, 12-07 RC check)
	// (mp_mazin: its title never comes after a coin, so it cannot be started yet)
	static const char *const not_run[] = { "puzzloopkbl", "mp_mazin",
		"cps3boota", "cps3bootao", "cps3bootao2", "cps3booto", "cps3booto2", "cps3bs32", "cps3bs32a", "jojoa", "jojoar1",
		"jojoar2", "jojobajr1", "jojobajr2", "jojobar1", "jojobar2", "jojoj", "jojojr1", "jojojr2", "jojor1", "jojor2",
		"jojou", "jojour1", "jojour2", "redearthr1", "sfiii2a", "sfiii2h", "sfiii2j", "sfiii3j", "sfiii3jr1", "sfiii3r1",
		"sfiii3u", "sfiii3ur1", "sfiiia", "sfiiih", "sfiiij", "sfiiiu", "warzard", "warzardr1" };
	int named = 0;
	for (size_t k = 0; k < sizeof(not_run) / sizeof(not_run[0]); k++)
		named |= !strcmp(g->set, not_run[k]);
	return g->flags | (mahjong || named || (drv->supported && !drv->supported(g->machine)) ? RBX_GF_UNSUPPORTED : 0);
}
int rbx_game_find(const char *set)
{
	int n = rbx_game_count();
	for (int i = 0; i < n; i++)
		if (!strcmp(rbx_game_set(i), set))
			return i;
	return -1;
}

static void game_controls(const rbx_game *g, int *players, int *buttons)
{
	int pl = 0, bt = 0;
	for (const rbx_ipt_port *p = g->ports; p->tag; p++)
		for (int f = p->first; f < p->first + p->count; f++) {
			const rbx_ipt_field *fd = &g->fields[f];
			if (fd->type >= RBX_IPT_JOYSTICK_UP && fd->type <= RBX_IPT_AD_STICK_Y) {
				if (fd->player > pl)
					pl = fd->player;
				if (fd->player == 1 && fd->type >= RBX_IPT_BUTTON1 && fd->type <= RBX_IPT_BUTTON6 &&
				    fd->type - RBX_IPT_BUTTON1 + 1 > bt)
					bt = fd->type - RBX_IPT_BUTTON1 + 1;
			}
		}
	*players = pl;
	*buttons = bt;
}
int rbx_game_players(int i) { int p = 0, b = 0; const rbx_game *g = game_at(i, NULL); if (g) game_controls(g, &p, &b); return p; }
int rbx_game_buttons(int i) { int p = 0, b = 0; const rbx_game *g = game_at(i, NULL); if (g) game_controls(g, &p, &b); return b; }
static int s_rstick_dial;   // (the running game's driver: its dial on the right stick, rbx_set_rstick_dial)
void rbx_set_rstick_dial(int on) { s_rstick_dial = on; }
int rbx_game_twin_stick(int i)
{
	if (i >= 0 && i == rbx_running_game() && s_rstick_dial)
		return 1;
	const rbx_game *g = game_at(i, NULL);
	if (g)
		for (const rbx_ipt_port *p = g->ports; p->tag; p++)
			for (int f = p->first; f < p->first + p->count; f++)
				if (g->fields[f].type >= RBX_IPT_JOYSTICKRIGHT_UP && g->fields[f].type <= RBX_IPT_JOYSTICKRIGHT_RIGHT)
					return 1;
	return 0;
}
int rbx_game_spin(int i)
{
	if (!rbx_game_twin_stick(i))
		return 0;
	for (int t = RBX_IPT_JOYSTICKRIGHT_UP; t <= RBX_IPT_JOYSTICKRIGHT_RIGHT; t++)
		if (rbx_game_has_input(i, t, 0))
			return 0;
	if (rbx_game_has_input(i, RBX_IPT_POSITIONAL, 0) || rbx_game_has_input(i, RBX_IPT_POSITIONAL_V, 0))
		return 1;
	return rbx_game_has_input(i, RBX_IPT_DIAL, 0) ? 2 : 0;
}
static int field_aimed(const rbx_game *g, int k);
int rbx_game_gun(int i)
{
	int m = 0;
	const rbx_game *g = game_at(i, NULL);
	if (g)
		for (const rbx_ipt_port *p = g->ports; p->tag; p++)
			for (int f = p->first; f < p->first + p->count; f++)
				if (field_aimed(g, f)) {
					const int pl = g->fields[f].player >= 1 && g->fields[f].player <= 4 ? g->fields[f].player : 1;
					m |= 1 << (pl - 1);
				}
	return m;
}
int rbx_game_wheel(int i)
{
	return rbx_game_has_input(i, RBX_IPT_PADDLE, 1) | rbx_game_has_input(i, RBX_IPT_PADDLE, 2) << 1;
}
int rbx_game_lever(int i)
{
	if (!rbx_game_has_input(i, RBX_IPT_AD_STICK_Y, 1) || rbx_game_has_input(i, RBX_IPT_AD_STICK_X, 1) || rbx_game_gun(i) ||
	    rbx_game_wheel(i))
		return 0;
	return 1 | rbx_game_has_input(i, RBX_IPT_AD_STICK_Y, 2) << 1;
}
int rbx_game_dual_stick(int i)
{
	int n = 0;
	const rbx_game *g = game_at(i, NULL);
	if (g)
		for (const rbx_ipt_port *p = g->ports; p->tag; p++)
			for (int f = p->first; f < p->first + p->count; f++)
				if (g->fields[f].type == RBX_IPT_AD_STICK_X && (g->fields[f].player ? g->fields[f].player : 1) == 1)
					n++;
	return n >= 2;
}
int rbx_game_has_input(int i, int type, int player)
{
	const rbx_game *g = game_at(i, NULL);
	if (g)
		for (const rbx_ipt_port *p = g->ports; p->tag; p++)
			for (int f = p->first; f < p->first + p->count; f++)
				if (g->fields[f].type == type && (!player || (g->fields[f].player ? g->fields[f].player : 1) == player))
					return 1;
	return 0;
}
int rbx_game_pedals(int i, int player)
{
	int m = 0;
	const rbx_game *g = game_at(i, NULL);
	if (g)
		for (const rbx_ipt_port *p = g->ports; p->tag; p++)
			for (int f = p->first; f < p->first + p->count; f++) {
				const rbx_ipt_field *fd = &g->fields[f];
				if (fd->type >= RBX_IPT_PEDAL && fd->type <= RBX_IPT_PEDAL3 && (fd->player ? fd->player : 1) == player)
					m |= 1 << (fd->type - RBX_IPT_PEDAL);
			}
	return m;
}
int rbx_game_has_test(int i)   // (a MAME IPT_SERVICE field: the board's test menu switch)
{
	const rbx_game *g = game_at(i, NULL);
	if (g)
		for (const rbx_ipt_port *p = g->ports; p->tag; p++)
			for (int f = p->first; f < p->first + p->count; f++)
				if (g->fields[f].type == RBX_IPT_SERVICE)
					return 1;
	return 0;
}
// what a game button does (b = 0..5): its MAME name, or button 1, 2, 3 work the game's pedal, pedal 2, pedal 3 when
// it has no such button (field_pressed and the drivers: no analog pedal, button N = pressed)
const char *rbx_game_button_label(int i, int b)
{
	static const char *const ped[3] = { "Pedal", "Pedal 2", "Pedal 3" };
	const rbx_game *g = game_at(i, NULL);
	if (!g || b < 0 || b > 5)
		return NULL;
	int button = 0, pedal = 0;
	for (const rbx_ipt_port *p = g->ports; p->tag; p++)
		for (int f = p->first; f < p->first + p->count; f++) {
			const rbx_ipt_field *fd = &g->fields[f];
			if (fd->player != 1)
				continue;
			if (fd->type == RBX_IPT_BUTTON1 + b) {
				if (fd->name && fd->name[0])   // (MAME's PORT_NAME: Toobin's paddles, Street Fighter's punches)
					return fd->name;
				button = 1;
			}
			pedal |= b <= 2 && fd->type == RBX_IPT_PEDAL + b;
		}
	return pedal && !button ? ped[b] : NULL;
}
// the game's pedal k (0..2) is worked by its button k + 1 (rbx_game_button_label's "Pedal": no such button)
static int game_pedal_button(const rbx_game *g, int k)
{
	int button = 0, pedal = 0;
	for (const rbx_ipt_port *p = g->ports; p->tag; p++)
		for (int f = p->first; f < p->first + p->count; f++) {
			const rbx_ipt_field *fd = &g->fields[f];
			if (fd->player != 1)
				continue;
			button |= fd->type == RBX_IPT_BUTTON1 + k;
			pedal |= fd->type == RBX_IPT_PEDAL + k;
		}
	return pedal && !button;
}

// ---- general inputs (rbx_core.h RBX_GEN_*) ----
static const char *const s_gen_name[RBX_GEN_COUNT] = { "Test switch", "Service 1", "Service 2", "Service 3", "Service 4",
	"Tilt", "Door", "Coin 3", "Coin 4", "Pedal", "Pedal 2", "Pedal 3", "Throttle Up", "Throttle Down", "Gamble High",
	"Gamble Low", "Half Gamble", "Key In", "Key Out" };
static const char *const s_gen_id[RBX_GEN_COUNT] = { "test", "service1", "service2", "service3", "service4", "tilt", "door",
	"coin3", "coin4", "pedal1", "pedal2", "pedal3", "throttle_up", "throttle_down", "gamble_high", "gamble_low",
	"gamble_half", "keyin", "keyout" };
// the MAME field type each one works (0: by its own rule)
static const uint16_t s_gen_type[RBX_GEN_COUNT] = { RBX_IPT_SERVICE, RBX_IPT_SERVICE1, RBX_IPT_SERVICE2, RBX_IPT_SERVICE3,
	RBX_IPT_SERVICE4, RBX_IPT_TILT, RBX_IPT_DOOR, RBX_IPT_COIN3, RBX_IPT_COIN4, 0, 0, 0, RBX_IPT_AD_STICK_Z,
	RBX_IPT_AD_STICK_Z, RBX_IPT_GAMBLE_HIGH, RBX_IPT_GAMBLE_LOW, RBX_IPT_GAMBLE_HALF, RBX_IPT_GAMBLE_KEYIN,
	RBX_IPT_GAMBLE_KEYOUT };
static int s_throttle_read;   // (the running game's driver reads rbx_throttle)
const char *rbx_general_name(int g) { return g >= 0 && g < RBX_GEN_COUNT ? s_gen_name[g] : NULL; }
const char *rbx_general_id(int g) { return g >= 0 && g < RBX_GEN_COUNT ? s_gen_id[g] : NULL; }
int rbx_game_general(int i, int g)
{
	const rbx_game *gm = game_at(i, NULL);
	if (!gm || g < 0 || g >= RBX_GEN_COUNT)
		return 0;
	if (g >= RBX_GEN_PEDAL1 && g <= RBX_GEN_PEDAL3)   // (user 12-03: a player's control, each player's Pedal keys; not a
		return 0;                                     // general input any more)
	// (a throttle field some drivers read as something else, hwchamp's punches: the running game's only when read)
	if (s_gen_type[g] == RBX_IPT_AD_STICK_Z && i == rbx_running_game() && !s_throttle_read)
		return 0;
	for (const rbx_ipt_port *p = gm->ports; p->tag; p++)
		for (int f = p->first; f < p->first + p->count; f++)
			if (gm->fields[f].type == s_gen_type[g])
				return 1;
	return 0;
}

// ---- logging / errors ----
static rbx_config s_cfg;
static char s_archive_dir[512];
static char s_error[256];

uint64_t rbx_clock_us(void) { return s_cfg.time_us ? s_cfg.time_us() : 0; }
// executable memory: one block from the frontend for the app's life, its parts given out once each (the code in
// them is only ever added to, never rewritten: ADR-012); the emulation thread
#define RBX_JIT_BLOCK 0x1000000
void *rbx_jit_alloc(unsigned size)
{
	static uint8_t *base;
	static unsigned used;
	static int none;
	static volatile int lock;   // (JITs set up on several threads: the sound worker's ADSP, the emulation thread's)
	while (__atomic_exchange_n(&lock, 1, __ATOMIC_ACQUIRE))
		;
	void *r = NULL;
	static unsigned cap;
	size = (size + 63) & ~63u;
	if (!base && !none && s_cfg.jit_alloc) {
		base = (uint8_t *)s_cfg.jit_alloc(RBX_JIT_BLOCK);
		cap = RBX_JIT_BLOCK;
		if (!base && size < RBX_JIT_BLOCK) {
			// (a Vita without the enlarged memory mode has too little left for the whole block: this part alone, in
			// 1 MB units; the later parts of this game that do not fit run their interpreters)
			cap = (size + 0xfffff) & ~0xfffffu;
			base = (uint8_t *)s_cfg.jit_alloc(cap);
		}
		none = !base;
	}
	if (base && size <= cap - used) {
		used += size;
		r = base + used - size;
	}
	__atomic_store_n(&lock, 0, __ATOMIC_RELEASE);
	return r;
}
void *rbx_big_alloc(size_t size, int *big)
{
	*big = 1;
	if (s_cfg.big_alloc) {   // (beyond the heap: memory blocks, then the slower CDRAM; never the heap)
		void *p = s_cfg.big_alloc(size, 0);
		return p ? p : s_cfg.big_alloc(size, 1);
	}
	*big = 0;
	return malloc(size);
}
void rbx_big_free(void *p, int big)
{
	if (!p)
		return;
	if (big && s_cfg.big_free)
		s_cfg.big_free(p);
	else if (!big)
		free(p);
}
void rbx_jit_write_begin(void) { if (s_cfg.jit_write_begin) s_cfg.jit_write_begin(); }
void rbx_jit_write_end(void *code, unsigned size) { if (s_cfg.jit_write_end) s_cfg.jit_write_end(code, size); }

void rbx_log(const char *fmt, ...)
{
	char buf[512];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (s_cfg.log)
		s_cfg.log(buf);
	else
		fprintf(stderr, "%s\n", buf);
}

static int s_fail_sticky;   // (a missing ROM reported by rbx_region: the driver's own message after it kept out)
void rbx_fail(const char *fmt, ...)
{
	if (s_fail_sticky)
		return;
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(s_error, sizeof(s_error), fmt, ap);
	va_end(ap);
	rbx_log("error: %s", s_error);
}
const char *rbx_error(void) { return s_error; }
const char *rbx_nvram_dir(void) { return s_cfg.nvram_dir; }
const char *rbx_cache_dir(void) { return s_cfg.cache_dir; }
const char *rbx_rom_dir(int i)
{
	if (s_archive_dir[0] && i >= 0) {
		if (i == 0)
			return s_archive_dir;
		i--;
	}
	return i >= 0 && i < s_cfg.rom_dir_count ? s_cfg.rom_dirs[i] : NULL;
}

// ---- running game state ----
static const rbx_game *s_game;
static const rbx_driver *s_drv;
static int s_game_index = -1;

// ROM regions
#define MAX_REGIONS 48   // (CPS3: the BIOS and up to 40 flash chips)
static uint8_t *s_reg_data[MAX_REGIONS];
static uint32_t s_reg_size[MAX_REGIONS];
static uint8_t s_reg_mb[MAX_REGIONS];   // (ADR-539) 1: the region's bytes from rbx_config.big_alloc (a memory block)
// a region's first missing file: reported when the driver asks for the region (a region it never uses, a PROM or PLD
// of a later MAME's set, does not keep the game from running)
static const rbx_rom_load *s_reg_missing[MAX_REGIONS];
static int s_nreg;
// rbx_driver.file_regions: 1 = to be kept in a file, s_reg_fp its open cache file (NULL: the region is in memory)
static uint8_t s_reg_isfile[MAX_REGIONS];
static FILE *s_reg_fp[MAX_REGIONS];
// a file region loaded with ROM_LOAD16_WORD_SWAP: rbx_region_read gives the file's bytes (each pair not swapped)
static uint8_t s_reg_swap16[MAX_REGIONS];
// rbx_driver.region_preload: 1 = the region's bytes given by the driver (its ROM loads skipped, no post-processing)
static uint8_t s_reg_pre[MAX_REGIONS];

// a region the driver can do without (a newer dump than the user's ROM set): NULL when it is missing, no error
uint8_t *rbx_region_opt(const char *name, uint32_t *size)
{
	for (int i = 0; s_game && i < s_nreg; i++)
		if (!strcmp(s_game->regions[i].name, name) && s_reg_missing[i]) {
			if (size)
				*size = 0;
			return NULL;
		}
	return rbx_region(name, size);
}

static int region_index(const char *name)
{
	for (int i = 0; s_game && i < s_nreg; i++)
		if (!strcmp(s_game->regions[i].name, name))
			return i;
	return -1;
}

uint32_t rbx_region_file(const char *name)
{
	const int i = region_index(name);
	if (i < 0 || !s_reg_isfile[i])
		return 0;
	if (s_reg_missing[i]) {
		rbx_fail("%s: missing %s (crc %08x)", s_game->set, s_reg_missing[i]->file, (unsigned)s_reg_missing[i]->crc);
		s_fail_sticky = 1;
		return 0;
	}
	return s_reg_size[i];
}

int rbx_region_file_swap16(const char *name)
{
	for (int i = 0; s_game && i < s_nreg; i++)
		if (!strcmp(s_game->regions[i].name, name))
			return s_reg_isfile[i] && s_reg_swap16[i];
	return 0;
}

/* (ADR-178) A file region's cache file is read without stdio's buffer: newlib (the Vita) reads a buffered stream
   BUFSIZ = 1 KB a system call (a 16.5 KB NAND chunk = 17 sceIoRead, and fseek reads a block too); unbuffered, fread
   is one read of the whole length into the caller's memory. The bytes are the same. RBX_IO_STDBUF=1: buffered as
   before (set before the first open) */
static void region_unbuffered(FILE *f)
{
	static int keep = -1;
	if (keep < 0)
		keep = getenv("RBX_IO_STDBUF") && atoi(getenv("RBX_IO_STDBUF"));
	if (f && !keep)
		setvbuf(f, NULL, _IONBF, 0);
}

/* (testing, ADR-177: RBX_IO_SLOW=us,us_per_KB: every card read of a file region, here and on the io worker, waits that
   long after it (us a system call: with RBX_IO_STDBUF=1 one per KB and one for the seek), as a slow memory card would
   take; the bytes are the same) */
static int s_io_slow_set;
static uint32_t s_io_slow_us, s_io_slow_kb;
static void io_slow(uint32_t len)
{
	if (!s_io_slow_set) {
		const char *e = getenv("RBX_IO_SLOW");
		if (e)
			sscanf(e, "%u,%u", &s_io_slow_us, &s_io_slow_kb);
		s_io_slow_set = 1;
	}
	// (a buffered stream: a system call each BUFSIZ and one for the fseek, ADR-178)
	const uint32_t calls = getenv("RBX_IO_STDBUF") && atoi(getenv("RBX_IO_STDBUF")) ? (len + 1023) / 1024 + 1 : 1;
	const uint64_t us = (uint64_t)s_io_slow_us * calls + (uint64_t)s_io_slow_kb * len / 1024;
	if (us && s_cfg.time_us) {
		const uint64_t t0 = rbx_clock_us();
		while (rbx_clock_us() - t0 < us)
			;
	}
}

// zips of the set and its parents, in lookup order
#define MAX_ZIPS 8
static rbx_zip *s_zips[MAX_ZIPS];
static int s_nzips;

// ---- block regions (ADR-222, rbx_driver.block_regions) ----
// A region of word-interleaved pairs (ROM_LOAD32_WORD) kept as its 8 KB chunks, each distinct chunk stored once (slabs
// of BLK_SLAB chunks), found again by a hash table while the region loads (freed after). A pair's two files are read
// side by side, so no chunk is ever held twice
#define BLK_SIZE 8192
#define BLK_SLAB 128
typedef struct { uint32_t h; uint8_t *p; } blk_slot;
typedef struct {
	uint8_t **chunk;
	uint32_t nchunk;
	uint8_t **slab;
	uint8_t *slab_big;   // 1: the slab from rbx_config.big_alloc (else malloc)
	int nslab, slab_cap;
	uint32_t slab_used;   // chunks taken in the last slab
	blk_slot *hash;
	uint32_t hmask, nblk;
	uint8_t fill;
} blk_region;
static blk_region *s_reg_blk[MAX_REGIONS];

static uint32_t blk_hash(const uint8_t *d)
{
	const uint32_t *w = (const uint32_t *)d;
	uint32_t h = 0x811c9dc5u;
	for (int i = 0; i < BLK_SIZE / 4; i++)
		h = (h ^ w[i]) * 0x01000193u;
	return h ? h : 1;
}

// the region's chunk with these bytes (stored if new): NULL = no memory
static uint8_t *blk_store(blk_region *b, const uint8_t *d)
{
	const uint32_t h = blk_hash(d);
	uint32_t i = h & b->hmask;
	for (; b->hash[i].h; i = (i + 1) & b->hmask)
		if (b->hash[i].h == h && !memcmp(b->hash[i].p, d, BLK_SIZE))
			return b->hash[i].p;
	if (!b->nslab || b->slab_used == BLK_SLAB) {
		if (b->nslab == b->slab_cap) {
			const int cap = b->slab_cap ? b->slab_cap * 2 : 64;
			uint8_t **s = (uint8_t **)realloc(b->slab, (size_t)cap * sizeof(*s));
			uint8_t *f = s ? (uint8_t *)realloc(b->slab_big, (size_t)cap) : NULL;
			if (s)
				b->slab = s;
			if (!f)
				return NULL;
			b->slab_big = f;
			b->slab_cap = cap;
		}
		// (memory beyond the heap first: the heap is left to the driver's and the frontend's buffers)
		uint8_t *s = s_cfg.big_alloc ? (uint8_t *)s_cfg.big_alloc((size_t)BLK_SLAB * BLK_SIZE, 0) : NULL;
		b->slab_big[b->nslab] = s != NULL;
		if (!s && !(s = (uint8_t *)malloc((size_t)BLK_SLAB * BLK_SIZE))) {
			if (!s_cfg.big_alloc || !(s = (uint8_t *)s_cfg.big_alloc((size_t)BLK_SLAB * BLK_SIZE, 1)))
				return NULL;
			b->slab_big[b->nslab] = 1;
		}
		b->slab[b->nslab++] = s;
		b->slab_used = 0;
	}
	uint8_t *p = b->slab[b->nslab - 1] + (size_t)b->slab_used++ * BLK_SIZE;
	memcpy(p, d, BLK_SIZE);
	b->hash[i].h = h;
	b->hash[i].p = p;
	b->nblk++;
	return p;
}

static void blk_free(blk_region *b)
{
	if (!b)
		return;
	for (int k = 0; k < b->nslab; k++)
		if (b->slab_big[k] && s_cfg.big_free)
			s_cfg.big_free(b->slab[k]);
		else
			free(b->slab[k]);
	free(b->slab);
	free(b->slab_big);
	free(b->hash);
	free(b->chunk);
	free(b);
}

// a region whose loads all fit the block layout (ROM_LOAD32_WORD files on 8 KB chunks)
static int blk_layout_ok(const rbx_game *g, int reg, uint32_t size)
{
	if (!size || (size & (BLK_SIZE - 1)))
		return 0;
	int n = 0;
	for (const rbx_rom_load *l = g->loads; l->op != RBX_ROM_END; l++)
		if (l->region == reg) {
			if (l->op != RBX_ROM_LOAD || l->group != 2 || l->skip != 2 || l->reverse || (l->offset & 1) ||
			    ((l->offset & ~3u) & (BLK_SIZE - 1)) || (l->length & 1) ||
			    (uint64_t)(l->offset & ~3u) + 2ull * l->length > size)
				return 0;
			n++;
		}
	(void)n;
	return 1;   // (no file at all: every chunk the fill, one chunk)
}

static blk_region *blk_new(uint32_t size, uint8_t fill)
{
	blk_region *b = (blk_region *)calloc(1, sizeof(blk_region));
	if (!b)
		return NULL;
	b->nchunk = size / BLK_SIZE;
	b->fill = fill;
	uint32_t hs = 1024;
	while (hs < 2 * b->nchunk + 2)
		hs <<= 1;
	b->hmask = hs - 1;
	b->chunk = (uint8_t **)calloc(b->nchunk, sizeof(uint8_t *));
	b->hash = (blk_slot *)calloc(hs, sizeof(blk_slot));
	if (!b->chunk || !b->hash) {
		blk_free(b);
		return NULL;
	}
	return b;
}

// a ROM file in zip k: by CRC, then name (rbx_zip_find). A default EEPROM / NVRAM (".nv") none of the zips has under its
// name stands in by another ".nv" of its size: the same chip's defaults of another region, as older sets name them
// (MAME 0.260 sailormn.zip: sailormn_europe.nv, 0.289 sailormn: sailormn_japan.nv; blank, the game came up flipped,
// issue #7)
static int rom_find(int k, const rbx_rom_load *l)
{
	const int zi = rbx_zip_find(s_zips[k], l->file, l->crc, l->length);
	const size_t n = strlen(l->file);
	if (zi >= 0 || n < 3 || strcmp(l->file + n - 3, ".nv"))
		return zi;
	for (int j = 0; j < s_nzips; j++)
		if (rbx_zip_find(s_zips[j], l->file, l->crc, l->length) >= 0)
			return -1;   // (in another zip: that one)
	for (int i = 0; i < rbx_zip_count(s_zips[k]); i++) {
		const rbx_zip_entry *e = rbx_zip_get(s_zips[k], i);
		const size_t m = strlen(e->name);
		if (e->size == l->length && m >= 3 && !strcmp(e->name + m - 3, ".nv")) {
			rbx_log("%s: %s for %s (not in the set)", s_game ? s_game->set : "", e->name, l->file);
			return i;
		}
	}
	return -1;
}

static rbx_zip_stream *blk_stream(const rbx_rom_load *l, uint32_t *crc)
{
	for (int k = 0; l && k < s_nzips; k++) {
		const int zi = rom_find(k, l);
		if (zi >= 0) {
			*crc = rbx_zip_get(s_zips[k], zi)->crc;
			return rbx_zip_stream_open(s_zips[k], zi);
		}
	}
	return NULL;
}

// a pair of files (lane 0 at a chunk, lane 1 two bytes on; either may be NULL: that lane keeps the fill) into the
// block region, chunk by chunk: 0 = ok, -1 = a file missing or bad (in s_reg_missing), -2 = no memory
static int blk_pair_load(int reg, const rbx_rom_load *l0, const rbx_rom_load *l1, int done, int total)
{
	blk_region *b = s_reg_blk[reg];
	const rbx_rom_load *ls[2] = { l0, l1 };
	rbx_zip_stream *st[2] = { NULL, NULL };
	uint32_t crc[2] = { 0, 0 }, len = 0, base = 0;
	int rc = 0;
	for (int k = 0; k < 2; k++)
		if (ls[k]) {
			base = ls[k]->offset & ~3u;
			if (ls[k]->length > len)
				len = ls[k]->length;
			if (!(st[k] = blk_stream(ls[k], &crc[k]))) {
				rbx_log("%s: missing %s (crc %08x)", s_game->set, ls[k]->file, (unsigned)ls[k]->crc);
				if (!s_reg_missing[reg])
					s_reg_missing[reg] = ls[k];
				rc = -1;
			}
		}
	uint8_t *in = (uint8_t *)malloc(BLK_SIZE), *out = (uint8_t *)malloc(BLK_SIZE);
	if (!in || !out) {
		rc = -2;
		goto done;
	}
	for (uint32_t pos = 0, c = base / BLK_SIZE; !rc && pos < len && c < b->nchunk; pos += BLK_SIZE / 2, c++) {
		uint8_t *d = b->chunk[c];   // (an earlier load's chunk under this one: its bytes kept where this has none)
		if (d)
			memcpy(out, d, BLK_SIZE);
		else
			memset(out, b->fill, BLK_SIZE);
		for (int k = 0; k < 2; k++) {
			if (!st[k] || pos >= ls[k]->length)
				continue;
			const uint32_t want = ls[k]->length - pos < BLK_SIZE / 2 ? ls[k]->length - pos : BLK_SIZE / 2;
			const int got = rbx_zip_stream_read(st[k], in, want);
			if (got != (int)want) {
				rc = -1;
				break;
			}
			for (uint32_t j = 0; j < want; j += 2) {   // (the file's word j / 2: the chunk's word j + k)
				out[j * 2 + k * 2] = in[j];
				out[j * 2 + k * 2 + 1] = in[j + 1];
			}
		}
		if (!rc && !(b->chunk[c] = blk_store(b, out)))
			rc = -2;
		if (s_cfg.progress && total && len)
			s_cfg.progress((int)(((uint64_t)done * len + pos) * 900 / ((uint64_t)total * len)), s_cfg.progress_user);
	}
	for (int k = 0; !rc && k < 2; k++)
		if (st[k] && rbx_zip_stream_crc(st[k]) != crc[k])
			rc = -1;
	if (rc == -1)
		for (int k = 0; k < 2; k++)
			if (ls[k] && !s_reg_missing[reg])
				s_reg_missing[reg] = ls[k];
	if (rc == -2)
		rbx_fail("out of memory (%s blocks)", s_game->regions[reg].name);
done:
	free(in);
	free(out);
	for (int k = 0; k < 2; k++)
		rbx_zip_stream_close(st[k]);
	return rc;
}

// the region's loads done: chunks no file filled get the fill chunk, the hash table goes
static int blk_region_finish(int reg)
{
	blk_region *b = s_reg_blk[reg];
	if (!b)
		return 0;
	uint8_t *fill = (uint8_t *)malloc(BLK_SIZE);
	if (!fill)
		return -1;
	memset(fill, b->fill, BLK_SIZE);
	int rc = 0;
	for (uint32_t c = 0; c < b->nchunk && !rc; c++)
		if (!b->chunk[c] && !(b->chunk[c] = blk_store(b, fill)))
			rc = -1;
	free(fill);
	free(b->hash);
	b->hash = NULL;
	if (rc) {
		rbx_fail("out of memory (%s blocks)", s_game->regions[reg].name);
		return -1;
	}
	rbx_log("%s: %s %u MB as %u chunks (%u MB)", s_game->set, s_game->regions[reg].name, (unsigned)(s_reg_size[reg] >> 20),
	        (unsigned)b->nblk, (unsigned)(((uint64_t)b->nblk * BLK_SIZE) >> 20));
	return 0;
}

uint8_t **rbx_region_blocks(const char *name, uint32_t *size)
{
	const int i = region_index(name);
	if (size)
		*size = 0;
	if (i < 0 || !s_reg_blk[i])
		return NULL;
	if (s_reg_missing[i]) {
		rbx_fail("%s: missing %s (crc %08x)", s_game->set, s_reg_missing[i]->file, (unsigned)s_reg_missing[i]->crc);
		s_fail_sticky = 1;
		return NULL;
	}
	if (size)
		*size = s_reg_size[i];
	return s_reg_blk[i]->chunk;
}

void rbx_region_blocks_each(const char *name, void (*fn)(uint8_t *chunk, void *user), void *user)
{
	const int i = region_index(name);
	if (i < 0 || !s_reg_blk[i])
		return;
	blk_region *b = s_reg_blk[i];
	for (int k = 0; k < b->nslab; k++) {
		const uint32_t n = k == b->nslab - 1 ? b->slab_used : BLK_SLAB;
		for (uint32_t j = 0; j < n; j++)
			fn(b->slab[k] + (size_t)j * BLK_SIZE, user);
	}
}

int rbx_region_read(const char *name, uint32_t offset, void *dst, uint32_t len)
{
	const int i = region_index(name);
	if (i < 0 || s_reg_missing[i] || offset > s_reg_size[i] || len > s_reg_size[i] - offset)
		return -1;
	const unsigned pa = rbx_prof_enter(RBX_PA_ROMREAD);
	int rc = 0;
	if (s_reg_data[i])
		memcpy(dst, s_reg_data[i] + offset, len);
	else if (!s_reg_fp[i] || fseek(s_reg_fp[i], 16 + (long)offset, SEEK_SET))
		rc = -1;
	else
		rc = fread(dst, 1, len, s_reg_fp[i]) == len ? 0 : -1;
	if (!s_reg_data[i])
		io_slow(len);
	rbx_prof_leave(pa);
	return rc;
}

// ---- reads ahead of a file region on a worker thread (ADR-160) ----
// The emulation thread queues reads it will soon need (rbx_io_submit); the worker reads them with its own FILE of the
// region's cache file, in order. The emulation thread needing one takes it back unread (and reads it itself) when the
// worker has not started it, or waits for it when it has: the bytes are the file's either way.
// Requests live here (not in the driver), so a worker still holding an old id never touches freed memory.
#define IO_N 64
#define IO_RING 256
enum { IO_FREE, IO_QUEUED, IO_READING, IO_DONE, IO_FAILED };
static struct io_req { volatile int state; int reg; uint32_t off, len; void *dst; } s_io[IO_N];
static int s_io_ring[IO_RING];
static volatile unsigned s_io_head, s_io_tail;   // pushed by the emulation thread / popped by the worker
static volatile int s_io_on;
static void (*volatile s_io_wake)(void);
static char *s_reg_path[MAX_REGIONS];   // a file region's cache file (the worker opens its own)
static char *path_dup(const char *p)
{
	const size_t n = strlen(p) + 1;
	char *d = (char *)malloc(n);
	if (d)
		memcpy(d, p, n);
	return d;
}
static RBX_KEEP volatile int s_io_close;        // the regions released: the worker closes its file
static struct { uint64_t worker, taken, waits, wait_us, reads; } s_io_st;   // (the driver's statistics: rbx_io_stat)
static void wait_some(void);

int rbx_io_on(void) { return __atomic_load_n(&s_io_on, __ATOMIC_ACQUIRE); }
void rbx_set_io_thread(int on) { __atomic_store_n(&s_io_on, on, __ATOMIC_RELEASE); }
void rbx_set_io_wake(void (*wake)(void)) { s_io_wake = wake; }
// (ADR-357) a driver job on the io worker (CPU1 on the Vita): 0 idle, 1 posted, 2 running
static void (*volatile s_c1_job)(void);
static volatile int s_c1_state;
static int c1_take(void)   // (whoever gets a posted job first runs it)
{
	int st = 1;
	if (!__atomic_compare_exchange_n(&s_c1_state, &st, 2, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
		return 0;
	s_c1_job();
	__atomic_store_n(&s_c1_state, 0, __ATOMIC_RELEASE);
	return 1;
}
void rbx_cpu1_sync(void)
{
	if (!__atomic_load_n(&s_c1_state, __ATOMIC_ACQUIRE) || c1_take())
		return;   // (none, or not started: done here)
	for (int spins = 0; __atomic_load_n(&s_c1_state, __ATOMIC_ACQUIRE); spins++)
		if (spins >= 4000)
			rbx_wait();
}
void rbx_cpu1_set_job(void (*job)(void))
{
	rbx_cpu1_sync();
	s_c1_job = job;
}
int rbx_cpu1_post(void)
{
	if (!s_c1_job || !rbx_io_on())
		return 0;
	rbx_cpu1_sync();
	__atomic_store_n(&s_c1_state, 1, __ATOMIC_RELEASE);
	void (*wake)(void) = s_io_wake;
	if (wake)
		wake();
	return 1;
}

int rbx_cpu1_busy(void) { return __atomic_load_n(&s_c1_state, __ATOMIC_ACQUIRE) != 0; }

static volatile int s_c1_bg;   // (ADR-521)
void rbx_cpu1_set_background(int on) { __atomic_store_n(&s_c1_bg, on, __ATOMIC_RELEASE); }
int rbx_cpu1_background(void) { return __atomic_load_n(&s_c1_bg, __ATOMIC_ACQUIRE); }

static int s_io_req;   // (rbx_io_request: cleared as a game's ROMs load)
void rbx_io_request(void) { s_io_req = 1; }

int rbx_io_wanted(void)
{
	if (s_io_req)
		return 1;
	for (int i = 0; i < s_nreg; i++)
		if (s_reg_fp[i] && s_reg_path[i])
			return 1;
	return 0;
}

int rbx_io_submit(const char *name, uint32_t offset, void *dst, uint32_t len)
{
	if (!rbx_io_on())
		return -1;
	const int i = region_index(name);
	if (i < 0 || !s_reg_fp[i] || !s_reg_path[i] || offset > s_reg_size[i] || len > s_reg_size[i] - offset)
		return -1;
	const unsigned head = s_io_head;
	if (head - __atomic_load_n(&s_io_tail, __ATOMIC_ACQUIRE) >= IO_RING)
		return -1;
	int id = -1;
	for (int k = 0; k < IO_N && id < 0; k++)
		if (__atomic_load_n(&s_io[k].state, __ATOMIC_ACQUIRE) == IO_FREE)
			id = k;
	if (id < 0)
		return -1;
	struct io_req *r = &s_io[id];
	r->reg = i;
	r->off = offset;
	r->len = len;
	r->dst = dst;
	__atomic_store_n(&r->state, IO_QUEUED, __ATOMIC_RELEASE);
	s_io_ring[head % IO_RING] = id;
	__atomic_store_n(&s_io_head, head + 1, __ATOMIC_RELEASE);
	void (*wake)(void) = s_io_wake;
	if (wake)
		wake();
	return id;
}

int rbx_io_ready(int id)   // read by the worker (or failed there): rbx_io_finish will not wait
{
	const int st = __atomic_load_n(&s_io[id].state, __ATOMIC_ACQUIRE);
	return st == IO_DONE || st == IO_FAILED;
}

int rbx_io_queued(int id) { return __atomic_load_n(&s_io[id].state, __ATOMIC_ACQUIRE) == IO_QUEUED; }

// the request's bytes in place (0) or not readable (-1); the id is free again after
int rbx_io_finish(int id)
{
	struct io_req *r = &s_io[id];
	int st = IO_QUEUED;
	if (__atomic_compare_exchange_n(&r->state, &st, IO_FREE, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
		s_io_st.taken++;   // (not started: read here)
		return rbx_region_read(s_game->regions[r->reg].name, r->off, r->dst, r->len);
	}
	if (st == IO_READING) {
		const unsigned pa = rbx_prof_enter(RBX_PA_IOWAIT);
		const uint64_t t0 = rbx_clock_us();
		s_io_st.waits++;
		for (int spin = 0; __atomic_load_n(&r->state, __ATOMIC_ACQUIRE) == IO_READING; spin++)
			if (spin >= 200)
				wait_some();
		s_io_st.wait_us += rbx_clock_us() - t0;
		rbx_prof_leave(pa);
	}
	const int rc = __atomic_load_n(&r->state, __ATOMIC_ACQUIRE) == IO_DONE ? 0 : -1;
	__atomic_store_n(&r->state, IO_FREE, __ATOMIC_RELEASE);
	return rc;
}

// not needed any more: taken back unread, or waited for while the worker reads into it
void rbx_io_drop(int id)
{
	struct io_req *r = &s_io[id];
	int st = IO_QUEUED;
	if (__atomic_compare_exchange_n(&r->state, &st, IO_FREE, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
		return;
	if (__atomic_load_n(&r->state, __ATOMIC_ACQUIRE) == IO_READING) {
		const unsigned pa = rbx_prof_enter(RBX_PA_IOWAIT);
		while (__atomic_load_n(&r->state, __ATOMIC_ACQUIRE) == IO_READING)
			wait_some();
		rbx_prof_leave(pa);
	}
	__atomic_store_n(&r->state, IO_FREE, __ATOMIC_RELEASE);
}

int rbx_io_cancel(int id)
{
	int st = IO_QUEUED;
	return __atomic_compare_exchange_n(&s_io[id].state, &st, IO_FREE, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

/* (ADR-177) The worker reads requests that follow each other in the file (the queued ones right after it in the ring,
   the same region, each starting where the one before ends) with one read of up to s_io_merge bytes: the card's
   time per read is mostly its own, not the bytes (a burst of the CV1000's 16.5 KB chunks). Into their buffers when
   those follow each other in memory too, else into the worker's buffer and copied. The bytes are the file's either
   way. RBX_IO_MERGE = bytes (0: one request a read, as before) */
#define IO_MERGE_MAX (256 * 1024)
static uint32_t s_io_merge = 64 * 1024;
static int s_io_merge_set;

// the worker: the queued requests read in order; the number read (0: none queued, the thread may sleep)
// ---- files written by the io worker (ADR-224) ----
#define WQ_N 16
enum { WQ_FREE, WQ_QUEUED, WQ_WRITING };
static struct { volatile int state; char path[272]; uint8_t *data; uint32_t len; } s_wq[WQ_N];
static int s_wq_ring[WQ_N];
static volatile unsigned s_wq_head, s_wq_tail;   // pushed by the emulation thread / popped by the worker or a flush

static int file_write(const char *path, const void *data, uint32_t len)
{
	FILE *f = fopen(path, "wb");
	if (!f)
		return -1;
	const int ok = fwrite(data, 1, len, f) == len;
	return fclose(f) || !ok ? -1 : 0;
}

// the oldest queued write done (by the caller); 0 = none left
static int wq_one(void)
{
	const unsigned tail = __atomic_load_n(&s_wq_tail, __ATOMIC_ACQUIRE);
	if (tail == __atomic_load_n(&s_wq_head, __ATOMIC_ACQUIRE))
		return 0;
	const int id = s_wq_ring[tail % WQ_N];
	if (!__atomic_compare_exchange_n(&s_wq_tail, &(unsigned){ tail }, tail + 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
		return 1;   // (the other thread took it: look again)
	__atomic_store_n(&s_wq[id].state, WQ_WRITING, __ATOMIC_RELEASE);
	if (file_write(s_wq[id].path, s_wq[id].data, s_wq[id].len))
		rbx_log("io: %s not written", s_wq[id].path);
	free(s_wq[id].data);
	s_wq[id].data = NULL;
	__atomic_store_n(&s_wq[id].state, WQ_FREE, __ATOMIC_RELEASE);
	return 1;
}

// every queued write done (here, or waited for on the worker)
static void wq_flush(void)
{
	while (wq_one())
		;
	for (int i = 0; i < WQ_N; i++)
		while (__atomic_load_n(&s_wq[i].state, __ATOMIC_ACQUIRE) == WQ_WRITING)
			wait_some();
}

int rbx_file_put_now(const char *path, const void *data, uint32_t len)
{
	wq_flush();
	return file_write(path, data, len);
}

int rbx_file_put(const char *path, const void *data, uint32_t len)
{
	if (!rbx_io_on() || strlen(path) >= sizeof(s_wq[0].path))
		return rbx_file_put_now(path, data, len);
	const unsigned head = s_wq_head;
	int id = -1;
	for (int k = 0; k < WQ_N && id < 0; k++)
		if (__atomic_load_n(&s_wq[k].state, __ATOMIC_ACQUIRE) == WQ_FREE)
			id = k;
	uint8_t *copy = id >= 0 && head - __atomic_load_n(&s_wq_tail, __ATOMIC_ACQUIRE) < WQ_N ? (uint8_t *)malloc(len ? len : 1) : NULL;
	if (!copy)
		return rbx_file_put_now(path, data, len);
	memcpy(copy, data, len);
	strcpy(s_wq[id].path, path);
	s_wq[id].data = copy;
	s_wq[id].len = len;
	__atomic_store_n(&s_wq[id].state, WQ_QUEUED, __ATOMIC_RELEASE);
	s_wq_ring[head % WQ_N] = id;
	__atomic_store_n(&s_wq_head, head + 1, __ATOMIC_RELEASE);
	void (*wake)(void) = s_io_wake;
	if (wake)
		wake();
	return 0;
}

#define IO_FILES 8
static void io_close_all(FILE **fps)
{
	for (int f = 0; f < IO_FILES; f++)
		if (fps[f]) {
			fclose(fps[f]);
			fps[f] = NULL;
		}
}

int rbx_io_run(void)
{
	// (RBX_KEEP: the worker's own, kept across games. The core's statics are put back to their first values at each
	// game's start (ADR-210): the stage buffer made again each CV1000 game, 256 KB of heap lost a game (12-05), and the
	// last game's file never closed)
	// (ADR-454) the files kept open, one per region read (System 10's NANDs are 15 files, read in turn: an open each
	// switch cost the worker a card access more than the read)
	static RBX_KEEP FILE *fps[IO_FILES];
	static RBX_KEEP char paths[IO_FILES][512];
	static RBX_KEEP unsigned fp_next;
	static RBX_KEEP uint8_t *stage;
	FILE *fp = NULL;
	int n = 0;
	if (!s_io_merge_set) {
		const char *e = getenv("RBX_IO_MERGE");
		if (e)
			s_io_merge = (uint32_t)atoi(e) < IO_MERGE_MAX ? (uint32_t)atoi(e) : IO_MERGE_MAX;
		s_io_merge_set = 1;
	}
	if (c1_take())   // (ADR-357: the driver's job first, the emulation thread soon waits for it)
		return 1;
	if (wq_one())   // (a file to write: one at a time, the reads waiting for it are taken back by the emulation thread)
		return 1;
	if (__atomic_load_n(&s_io_close, __ATOMIC_ACQUIRE)) {   // (the last game's files: closed before this one's reads)
		io_close_all(fps);
		__atomic_store_n(&s_io_close, 0, __ATOMIC_RELEASE);
	}
	for (;;) {
		const unsigned tail = s_io_tail;
		if (tail == __atomic_load_n(&s_io_head, __ATOMIC_ACQUIRE))
			break;
		const int id = s_io_ring[tail % IO_RING];
		__atomic_store_n(&s_io_tail, tail + 1, __ATOMIC_RELEASE);
		struct io_req *r = &s_io[id];
		int st = IO_QUEUED;
		if (!__atomic_compare_exchange_n(&r->state, &st, IO_READING, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
			continue;   // (taken back, or a second entry of an id queued again)
		const char *p = s_reg_path[r->reg];
		fp = NULL;
		for (int f = 0; p && f < IO_FILES && !fp; f++)
			if (fps[f] && !strcmp(p, paths[f]))
				fp = fps[f];
		if (!fp && p && strlen(p) < sizeof(paths[0])) {   // (opened in a free place, else in the next one in turn)
			int f = 0;
			while (f < IO_FILES && fps[f])
				f++;
			if (f == IO_FILES) {
				f = (int)(fp_next++ % IO_FILES);
				fclose(fps[f]);
				fps[f] = NULL;
			}
			strcpy(paths[f], p);
			fp = fps[f] = fopen(paths[f], "rb");
			region_unbuffered(fp);
		}
		// (the requests after it that follow it in the file, taken now: reading)
		int ids[IO_N], k = 1, direct = 1;
		uint32_t len = r->len;
		ids[0] = id;
		if (s_io_merge && !stage)
			stage = (uint8_t *)malloc(IO_MERGE_MAX);
		for (unsigned t = tail + 1; stage && k < IO_N && t != __atomic_load_n(&s_io_head, __ATOMIC_ACQUIRE); t++) {
			const int j = s_io_ring[t % IO_RING];
			struct io_req *q = &s_io[j];
			if (__atomic_load_n(&q->state, __ATOMIC_ACQUIRE) != IO_QUEUED || q->reg != r->reg || q->off != r->off + len ||
			    len + q->len > s_io_merge)
				break;
			int qs = IO_QUEUED;
			if (!__atomic_compare_exchange_n(&q->state, &qs, IO_READING, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
				break;   // (taken back just now)
			if ((uint8_t *)q->dst != (uint8_t *)s_io[ids[k - 1]].dst + s_io[ids[k - 1]].len)
				direct = 0;
			ids[k++] = j;
			len += q->len;
		}
		int ok = fp && !fseek(fp, 16 + (long)r->off, SEEK_SET);
		if (k == 1 || direct)
			ok = ok && fread(r->dst, 1, len, fp) == len;
		else {
			ok = ok && fread(stage, 1, len, fp) == len;
			for (int i = 0, at = 0; ok && i < k; at += (int)s_io[ids[i]].len, i++)
				memcpy(s_io[ids[i]].dst, stage + at, s_io[ids[i]].len);
		}
		io_slow(len);
		s_io_st.worker += (uint64_t)k;
		s_io_st.reads++;
		for (int i = 0; i < k; i++)
			__atomic_store_n(&s_io[ids[i]].state, ok ? IO_DONE : IO_FAILED, __ATOMIC_RELEASE);
		n += k;
	}
	if (__atomic_load_n(&s_io_close, __ATOMIC_ACQUIRE)) {
		io_close_all(fps);
		__atomic_store_n(&s_io_close, 0, __ATOMIC_RELEASE);
	}
	return n;
}

uint64_t rbx_io_nreads(void) { return s_io_st.reads; }

void rbx_io_stat(uint64_t *worker, uint64_t *taken, uint64_t *waits, uint64_t *wait_us)
{
	*worker = s_io_st.worker, *taken = s_io_st.taken, *waits = s_io_st.waits, *wait_us = s_io_st.wait_us;
}

uint8_t *rbx_region(const char *name, uint32_t *size)
{
	if (!s_game)
		return NULL;
	for (int i = 0; i < s_nreg; i++)
		if (!strcmp(s_game->regions[i].name, name)) {
			if (s_reg_missing[i]) {
				rbx_fail("%s: missing %s (crc %08x)", s_game->set, s_reg_missing[i]->file, (unsigned)s_reg_missing[i]->crc);
				s_fail_sticky = 1;
				if (size)
					*size = 0;
				return NULL;
			}
			if (size)
				*size = s_reg_size[i];
			return s_reg_data[i];
		}
	if (size)
		*size = 0;
	return NULL;
}

// (ADR-521) the largest block malloc gives now, to 256 KB (at most 512 MB: a host with more says 512 MB), for the
// loading's log after another game
// (ADR-539: through volatile pointers: a malloc whose block is only freed again is removed by the compiler, which then
// takes it as given; the device logged 524032 KB, the search's top, every time)
static void *(*volatile s_probe_malloc)(size_t) = malloc;
static void (*volatile s_probe_free)(void *) = free;
static uint32_t heap_largest_free(void)
{
	uint32_t lo = 0, hi = 512u << 20;
	while (hi - lo > (256u << 10)) {
		const uint32_t mid = lo + (hi - lo) / 2;
		void *p = s_probe_malloc(mid);
		if (p) {
			s_probe_free(p);
			lo = mid;
		} else
			hi = mid;
	}
	return lo;
}
// (ADR-539) the C heap's own counts (newlib / glibc mallinfo): its size taken from the system, in use, free in it
static void heap_log(const char *when)
{
#if defined(__NEWLIB__) || defined(__GLIBC__)
#ifdef __GLIBC__
	const struct mallinfo2 mi = mallinfo2();
#else
	const struct mallinfo mi = mallinfo();
#endif
	rbx_log("heap %s: arena %u KB, in use %u KB, free %u KB, largest block %u KB", when, (unsigned)mi.arena >> 10,
	        (unsigned)mi.uordblks >> 10, (unsigned)mi.fordblks >> 10, (unsigned)(heap_largest_free() >> 10));
#else
	rbx_log("heap %s: largest block %u KB", when, (unsigned)(heap_largest_free() >> 10));
#endif
}

static void free_regions(void)
{
	wq_flush();   // (the files still queued for the io worker: written before the game's memory goes)
	for (int i = 0; i < s_nreg; i++) {
		if (s_reg_mb[i] && s_cfg.big_free)
			s_cfg.big_free(s_reg_data[i]);
		else
			free(s_reg_data[i]);
		s_reg_data[i] = NULL;
		s_reg_mb[i] = 0;
		blk_free(s_reg_blk[i]);
		s_reg_blk[i] = NULL;
		if (s_reg_fp[i])
			fclose(s_reg_fp[i]);
		s_reg_fp[i] = NULL;
		s_reg_isfile[i] = 0;
		free(s_reg_path[i]);
		s_reg_path[i] = NULL;
		__atomic_store_n(&s_io_close, 1, __ATOMIC_RELEASE);
	}
	s_nreg = 0;
	memset(&s_io_st, 0, sizeof(s_io_st));
}

static rbx_zip *open_set_zip(const char *set)
{
	char path[512];
	const char *dir;
	for (int d = 0; (dir = rbx_rom_dir(d)); d++) {
		for (int x = 0; x < 2; x++) {   // (a .zip first, then a .7z)
			const int n = snprintf(path, sizeof(path), "%s%s%s", dir, set, x ? ".7z" : ".zip");
			if (n < 0 || (size_t)n >= sizeof(path))
				continue;
			rbx_zip *z = rbx_zip_open(path);
			if (z)
				return z;
		}
	}
	return NULL;
}

// a .7z's extraction shown as the first part of the loading bar
static void unpack_progress(int permille, void *user)
{
	(void)user;
	if (s_cfg.progress)
		s_cfg.progress(permille * 900 / 1000, s_cfg.progress_user);
}

static const rbx_game *find_game(const char *set)
{
	int i = rbx_game_find(set);
	return i >= 0 ? game_at(i, NULL) : NULL;
}

static uint8_t *read_rom_file(const rbx_rom_load *l, uint32_t *size)
{
	for (int z = 0; z < s_nzips; z++) {
		int i = rom_find(z, l);
		if (i < 0)
			continue;
		const rbx_zip_entry *e = rbx_zip_get(s_zips[z], i);
		uint8_t *buf = (uint8_t *)malloc(e->size ? e->size : 1);
		if (!buf || rbx_zip_read(s_zips[z], i, buf)) {
			free(buf);
			return NULL;
		}
		*size = e->size;
		return buf;
	}
	return NULL;
}

// a file region (rbx_driver.file_regions): the ROM file kept in <cache_dir>rbx_<region>.cache (a 16-byte header:
// "RBXC", CRC, size, 0; written last), extracted again when the header is not this file's. Without the cache folder or
// on a write error the file goes to memory as other regions do (streamed: no second copy). 0 = ok, -2 = no memory
typedef struct { FILE *fp; uint8_t *mem; uint32_t pos, size, crc; int done, total; } extract_ctx;

static int extract_cb(void *user, const uint8_t *data, uint32_t len)
{
	extract_ctx *x = (extract_ctx *)user;
	if (x->fp && fwrite(data, 1, len, x->fp) != len)
		return -1;
	if (x->mem)
		memcpy(x->mem + x->pos, data, len);
	x->crc = (uint32_t)crc32(x->crc, data, len);
	x->pos += len;
	if (s_cfg.progress && x->total && x->size)
		s_cfg.progress((int)(((uint64_t)x->done * x->size + x->pos) * 900 / ((uint64_t)x->total * x->size)), s_cfg.progress_user);
	return 0;
}

static uint32_t rd_le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }

// a region's loads done (MAME rom_load_manager::region_post_process): ROMREGION_INVERT
static void region_post(const rbx_game *g, int reg)
{
	if (reg >= s_nreg || !s_reg_data[reg] || s_reg_pre[reg] || !(g->regions[reg].flags & RBX_REGION_INVERT))
		return;
	uint8_t *d = s_reg_data[reg];
	for (uint32_t i = 0; i < s_reg_size[reg]; i++)
		d[i] = (uint8_t)~d[i];
}

// The region's files (ADR-222: one or more, end to end) in one cache file; its key is the file's CRC (one file: the
// caches made before stay good) or the CRC of their CRCs. l: the region's first load (the others are read with it).
// 0 = ok, -1 = a file missing or bad (s_reg_missing set), -2 = no memory
#define FR_MAX 8
static int file_region_load(int reg, const rbx_rom_load *loads, const rbx_rom_load *l, int done, int total)
{
	rbx_zip *zs[FR_MAX];
	int zis[FR_MAX], nf = 0;
	uint32_t key = 0;
	uint8_t crcs[FR_MAX * 4];
	for (const rbx_rom_load *o = l; o->op != RBX_ROM_END; o++) {
		if (o->region != reg)
			continue;
		int zi = -1;
		rbx_zip *z = NULL;
		for (int k = 0; k < s_nzips && zi < 0; k++)
			if ((zi = rom_find(k, o)) >= 0)
				z = s_zips[k];
		if (zi < 0 || nf == FR_MAX || rbx_zip_get(z, zi)->size != o->length) {
			rbx_log("%s: missing %s (crc %08x)", s_game->set, o->file, (unsigned)o->crc);
			if (!s_reg_missing[reg])
				s_reg_missing[reg] = o;
			return -1;
		}
		const uint32_t c = rbx_zip_get(z, zi)->crc;
		crcs[nf * 4] = (uint8_t)c;
		crcs[nf * 4 + 1] = (uint8_t)(c >> 8);
		crcs[nf * 4 + 2] = (uint8_t)(c >> 16);
		crcs[nf * 4 + 3] = (uint8_t)(c >> 24);
		zs[nf] = z;
		zis[nf++] = zi;
	}
	(void)loads;
	const uint32_t size = s_reg_size[reg];
	key = nf == 1 ? rbx_zip_get(zs[0], zis[0])->crc : (uint32_t)crc32(0, crcs, (uInt)nf * 4);
	if (s_cfg.cache_dir) {
		char nm[64], path[512], tmp[540];
		int n = 0;
		for (const char *c = s_game->regions[reg].name; *c && n < 63; c++)
			nm[n++] = (char)((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') ? *c : '_');
		nm[n] = 0;
		snprintf(path, sizeof(path), "%srbx_%s.cache", s_cfg.cache_dir, nm);
		FILE *f = fopen(path, "rb");
		region_unbuffered(f);
		uint8_t h[16];
		if (f && fread(h, 1, 16, f) == 16 && !memcmp(h, "RBXC", 4) && rd_le32(h + 4) == key && rd_le32(h + 8) == size &&
		    !fseek(f, 0, SEEK_END) && ftell(f) == 16 + (long)size) {
			s_reg_fp[reg] = f;
			s_reg_path[reg] = path_dup(path);
			rbx_log("%s: %s from %s", s_game->set, s_game->regions[reg].name, path);
			return 0;
		}
		if (f)
			fclose(f);
		// (a name of this run: another process may be making the same cache)
		int stack_mark;
		snprintf(tmp, sizeof(tmp), "%s.%08x.tmp", path,
		         (unsigned)((uintptr_t)&stack_mark ^ (uintptr_t)time(NULL) ^ (uintptr_t)clock()));
		FILE *fp = fopen(tmp, "wb");
		static const uint8_t blank[16] = { 0 };
		int ok = fp && fwrite(blank, 1, 16, fp) == 16;
		for (int k = 0; ok && k < nf; k++) {
			const rbx_zip_entry *e = rbx_zip_get(zs[k], zis[k]);
			extract_ctx x = { fp, NULL, 0, e->size, 0, done, total };
			ok = !rbx_zip_read_cb(zs[k], zis[k], extract_cb, &x) && x.crc == e->crc;
		}
		if (ok) {
			const uint8_t hd[16] = { 'R', 'B', 'X', 'C', (uint8_t)key, (uint8_t)(key >> 8), (uint8_t)(key >> 16),
			                         (uint8_t)(key >> 24), (uint8_t)size, (uint8_t)(size >> 8), (uint8_t)(size >> 16),
			                         (uint8_t)(size >> 24), 0, 0, 0, 0 };
			ok = !fseek(fp, 0, SEEK_SET) && fwrite(hd, 1, 16, fp) == 16;
		}
		if (fp && fclose(fp))
			ok = 0;
		if (ok) {
			remove(path);
			ok = !rename(tmp, path) && (s_reg_fp[reg] = fopen(path, "rb")) != NULL;
			if (ok) {
				region_unbuffered(s_reg_fp[reg]);
				s_reg_path[reg] = path_dup(path);
			}
		}
		if (ok) {
			rbx_log("%s: %s extracted to %s", s_game->set, s_game->regions[reg].name, path);
			return 0;
		}
		remove(tmp);
		rbx_log("%s: %s could not be written to %s, kept in memory", s_game->set, s_game->regions[reg].name, path);
	}
	if (!(s_reg_data[reg] = (uint8_t *)malloc(size))) {
		rbx_fail("out of memory (%s, %u bytes)", s_game->regions[reg].name, (unsigned)size);
		return -2;
	}
	uint32_t at = 0;
	for (int k = 0; k < nf; k++) {
		const rbx_zip_entry *e = rbx_zip_get(zs[k], zis[k]);
		extract_ctx x = { NULL, s_reg_data[reg] + at, 0, e->size, 0, done, total };
		if (rbx_zip_read_cb(zs[k], zis[k], extract_cb, &x) || x.crc != e->crc) {
			if (!s_reg_missing[reg])
				s_reg_missing[reg] = l;
			return -1;
		}
		at += e->size;
	}
	return 0;
}

// copy file bytes [*pos, *pos+length) into a region following the ROMX_LOAD layout
static void place(uint8_t *reg, uint32_t regsize, uint32_t offset, const uint8_t *src, uint32_t srclen,
                  uint32_t *pos, uint32_t length, int group, int skip, int reverse)
{
	if (group < 1)
		group = 1;
	uint32_t d = offset;
	if (reverse >= 2) {   // ROM_NIBBLE: each file byte's low 4 bits into the low (2) or high (3) nibble
		const int sh = reverse == 3 ? 4 : 0;
		const uint8_t mask = (uint8_t)(0x0f << sh);
		for (uint32_t n = 0; n < length; n++, d += 1 + (uint32_t)skip, (*pos)++)
			if (d < regsize && *pos < srclen)
				reg[d] = (uint8_t)((reg[d] & ~mask) | ((src[*pos] << sh) & mask));
		return;
	}
	for (uint32_t n = 0; n < length; n += group) {
		for (int b = 0; b < group; b++) {
			int sb = reverse ? group - 1 - b : b;
			uint32_t sp = *pos + sb;
			if (d + b < regsize && sp < srclen && n + sb < length)
				reg[d + b] = src[sp];
		}
		*pos += group;
		d += group + skip;
	}
}

// ReBOX: a ROM file placed while it is unpacked (no buffer of the whole file): the bytes place() would put, in groups
typedef struct {
	uint8_t *reg;
	uint32_t regsize, d, n, length;
	int group, skip, reverse, ncarry;
	uint8_t carry[8];
} stream_place;

static void stream_group(stream_place *p, int have)
{
	for (int b = 0; b < p->group; b++) {
		const int sb = p->reverse ? p->group - 1 - b : b;
		if (p->d + b < p->regsize && sb < have && p->n + sb < p->length)
			p->reg[p->d + b] = p->carry[sb];
	}
	p->n += (uint32_t)p->group;
	p->d += (uint32_t)(p->group + p->skip);
}

static int stream_cb(void *user, const uint8_t *data, uint32_t len)
{
	stream_place *p = (stream_place *)user;
	if (p->group == 1 && !p->skip) {   // (plain: a copy)
		if (p->n < p->length && p->d < p->regsize) {
			uint32_t k = len;
			if (k > p->length - p->n) k = p->length - p->n;
			if (k > p->regsize - p->d) k = p->regsize - p->d;
			memcpy(p->reg + p->d, data, k);
		}
		p->n += len;
		p->d += len;
		return 0;
	}
	for (uint32_t i = 0; i < len; i++) {
		p->carry[p->ncarry++] = data[i];
		if (p->ncarry == p->group) {
			stream_group(p, p->group);
			p->ncarry = 0;
		}
	}
	return 0;
}

// 0 = placed, -1 = not found / not readable
static int stream_rom_file(const rbx_rom_load *l, uint8_t *reg, uint32_t rsize)
{
	for (int z = 0; z < s_nzips; z++) {
		const int i = rom_find(z, l);
		if (i < 0)
			continue;
		stream_place p;
		memset(&p, 0, sizeof(p));
		p.reg = reg;
		p.regsize = rsize;
		p.d = l->offset;
		p.length = l->length;
		p.group = l->group ? l->group : 1;
		p.skip = l->skip;
		p.reverse = l->reverse;
		if (p.group > 8)
			return -2;
		if (rbx_zip_read_cb(s_zips[z], i, stream_cb, &p))
			return -1;
		if (p.ncarry)
			stream_group(&p, p.ncarry);
		return 0;
	}
	return -1;
}

// ---- system BIOS choice (MAME's ROM_SYSTEM_BIOS, user 11-25): the Neo Geo's mainbios load replaced by the BIOS chosen in
// the frontend's settings when its file is in the set's zips (neogeo.zip), else MAME's default is kept. The 512KB MV1C
// BIOSes are left out (the driver maps 128KB of the BIOS)
typedef struct { const char *name, *desc, *file; uint32_t crc; } bios_opt;
static const bios_opt k_neogeo_bios[] = {
	{ "euro", "Europe MVS (Ver. 2)", "sp-s2.sp1", 0x9036d879 },
	{ "euro-s1", "Europe MVS (Ver. 1)", "sp-s.sp1", 0xc7f2fa45 },
	{ "asia-mv1b", "Asia MV1B", "sp-s3.sp1", 0x91b64be3 },
	{ "us", "US MVS (Ver. 2?)", "sp-u2.sp1", 0xe72943de },
	{ "us-e", "US MVS (Ver. 1)", "sp-e.sp1", 0x2723a5b5 },
	{ "us-v2", "US MVS (4 slot, Ver 2)", "sp1-u2", 0x62f021f4 },
	{ "us-u4", "US MVS (U4)", "sp1-u4.bin", 0x1179a30f },
	{ "us-u3", "US MVS (U3)", "sp1-u3.bin", 0x2025b7a2 },
	{ "japan", "Japan MVS (Ver. 3)", "vs-bios.rom", 0xf0e8f27d },
	{ "japan-s2", "Japan MVS (Ver. 2)", "sp-j2.sp1", 0xacede59c },
	{ "japan-s1", "Japan MVS (Ver. 1)", "sp1.jipan.1024", 0x9fb0abe4 },
	{ "japan-mv1b", "Japan MV1B", "japan-j3.bin", 0xdff6d41f },
	{ "japan-j3a", "Japan MVS (J3, alt)", "sp1-j3.bin", 0xfbc6d469 },
	{ "japan-hotel", "Custom Japanese Hotel", "sp-1v1_3db8c.bin", 0x162f0ebe },
	{ "unibios40", "Universe BIOS 4.0", "uni-bios_4_0.rom", 0xa7aab458 },
	{ "unibios33", "Universe BIOS 3.3", "uni-bios_3_3.rom", 0x24858466 },
	{ "unibios32", "Universe BIOS 3.2", "uni-bios_3_2.rom", 0xa4e8b9b3 },
	{ "unibios31", "Universe BIOS 3.1", "uni-bios_3_1.rom", 0x0c58093f },
	{ "unibios30", "Universe BIOS 3.0", "uni-bios_3_0.rom", 0xa97c89a9 },
	{ "unibios23", "Universe BIOS 2.3", "uni-bios_2_3.rom", 0x27664eb5 },
	{ "unibios23o", "Universe BIOS 2.3 (older?)", "uni-bios_2_3o.rom", 0x601720ae },
	{ "unibios22", "Universe BIOS 2.2", "uni-bios_2_2.rom", 0x2d50996a },
	{ "unibios21", "Universe BIOS 2.1", "uni-bios_2_1.rom", 0x8dabf76b },
	{ "unibios20", "Universe BIOS 2.0", "uni-bios_2_0.rom", 0x0c12c2ad },
	{ "unibios13", "Universe BIOS 1.3", "uni-bios_1_3.rom", 0xb24b44a0 },
	{ "unibios12", "Universe BIOS 1.2", "uni-bios_1_2.rom", 0x4fa698e9 },
	{ "unibios12o", "Universe BIOS 1.2 (older)", "uni-bios_1_2o.rom", 0xe19d3ce9 },
	{ "unibios11", "Universe BIOS 1.1", "uni-bios_1_1.rom", 0x5dda0d84 },
	{ "unibios10", "Universe BIOS 1.0", "uni-bios_1_0.rom", 0x0ce453a0 },
};
#define NEOGEO_BIOS_N ((int)(sizeof(k_neogeo_bios) / sizeof(k_neogeo_bios[0])))
static int s_neogeo_bios;   // (the choice: 0 = MAME's default)
static rbx_rom_load *s_bios_loads;   // (the running game's loads with the chosen BIOS, load_roms)
static char s_bios_note[96];

int rbx_bios_count(void) { return NEOGEO_BIOS_N; }
const char *rbx_bios_name(int i) { return i >= 0 && i < NEOGEO_BIOS_N ? k_neogeo_bios[i].name : NULL; }
const char *rbx_bios_desc(int i) { return i >= 0 && i < NEOGEO_BIOS_N ? k_neogeo_bios[i].desc : NULL; }
int rbx_bios_get(void) { return s_neogeo_bios; }
void rbx_bios_set(const char *name)
{
	s_neogeo_bios = 0;
	for (int i = 0; name && i < NEOGEO_BIOS_N; i++)
		if (!strcmp(name, k_neogeo_bios[i].name))
			s_neogeo_bios = i;
}
const char *rbx_bios_note(void) { return s_bios_note; }

// the game's loads with the BIOS chosen in place of the default (a copy, freed by the caller), else NULL
static rbx_rom_load *bios_loads(const rbx_game *g)
{
	s_bios_note[0] = 0;
	if (!s_neogeo_bios)
		return NULL;
	const bios_opt *b = &k_neogeo_bios[s_neogeo_bios];
	int n = 0, at = -1;
	for (const rbx_rom_load *l = g->loads; l->op != RBX_ROM_END; l++, n++)
		if (l->op == RBX_ROM_LOAD && !strcmp(g->regions[l->region].name, "mainbios") && l->crc == k_neogeo_bios[0].crc)
			at = n;
	if (at < 0)
		return NULL;   // (not a Neo Geo set with MAME's default BIOS)
	int found = 0;
	for (int z = 0; z < s_nzips && !found; z++)
		found = rbx_zip_find(s_zips[z], b->file, b->crc, 0x20000) >= 0;
	if (!found) {
		snprintf(s_bios_note, sizeof(s_bios_note), "%s not found: %s used", b->file, k_neogeo_bios[0].desc);
		rbx_log("%s: %s", g->set, s_bios_note);
		return NULL;
	}
	rbx_rom_load *c = (rbx_rom_load *)malloc((size_t)(n + 1) * sizeof(*c));
	if (!c)
		return NULL;
	memcpy(c, g->loads, (size_t)(n + 1) * sizeof(*c));
	c[at].file = b->file;
	c[at].crc = b->crc;
	rbx_log("%s: BIOS %s (%s)", g->set, b->desc, b->file);
	return c;
}

static int load_roms(const rbx_game *g, const rbx_driver *drv)
{
	// zips: the set, then its parent chain; a parent that is no game of ours is a BIOS set (neogeo, pgm): its zip too,
	// the chain's end (split sets: the BIOS files only there, issue #9)
	s_nzips = 0;
	if (s_cfg.rom_archive) {
		rbx_zip *z = rbx_zip_open(s_cfg.rom_archive);
		if (!z) {
			rbx_fail("cannot open ROM archive: %s", s_cfg.rom_archive);
			return -1;
		}
		s_zips[s_nzips++] = z;
	} else if (s_user_zip) {   // (a user's set: its own zip first, a must; a file of the table there by name: rom_find)
		rbx_zip *z = open_set_zip(s_user_zip);
		if (!z) {
			rbx_fail("%s.zip not found", s_user_zip);
			return -1;
		}
		s_zips[s_nzips++] = z;
	}
	for (const rbx_game *p = g; p && s_nzips < MAX_ZIPS;) {
		rbx_zip *z = s_cfg.rom_archive && !s_user_zip && p == g ? NULL : open_set_zip(p->set);
		if (z)
			s_zips[s_nzips++] = z;
		const rbx_game *up = p->parent ? find_game(p->parent) : NULL;
		if (p->parent && !up && s_nzips < MAX_ZIPS && (z = open_set_zip(p->parent)) != NULL)
			s_zips[s_nzips++] = z;
		p = up;
	}
	if (!s_nzips) {
		rbx_fail("%s.zip not found", g->set);
		return -1;
	}
	// a MAME device's own ROM (split and merged sets keep it in the device's zip, not the game's: qsound.zip's
	// dl-1425.bin for CPS1.5 / CPS2, issue #19): the device's zip at the chain's end when the game loads that file. The
	// list: every MAME ROM_START that is no set of ours with a CRC in our tables (MAME 0.289 src, all of it)
	static const struct { const char *set; uint32_t crc; } dev_zips[] = {
		{ "qsound", 0xd6cf5ef5 }, { "qsound_hle", 0xd6cf5ef5 }, { "bsmt2000", 0xc2a265af }, { "nmk004", 0x8ae61a09 },
		// (issue #23: the devices whose zip is named by their short name, not their ROM_START, were missed by the first
		// survey: every MAME device_rom_region() checked against our tables, 11-29)
		{ "cchip", 0x43021521 }, { "t5182", 0xd354c8fc }, { "midssio", 0xe1281ee9 }, { "namcoc65", 0xa342a97e },
		{ "namcoc68", 0xca64550a }, { "namcoc69", 0x349134d9 }, { "namcoc70", 0xb4015f23 }, { "namcoc75", 0x42f539a5 },
		{ "k573_dio", 0x2b977f4d }, { "k573kara", 0x2b977f4d }, { "stingnet_cdr", 0x007ae177 },
	};
	for (size_t d = 0; d < sizeof(dev_zips) / sizeof(dev_zips[0]) && s_nzips < MAX_ZIPS; d++) {
		int uses = 0;
		for (const rbx_rom_load *l = g->loads; l->op != RBX_ROM_END && !uses; l++)
			uses = l->op == RBX_ROM_LOAD && l->crc == dev_zips[d].crc;
		rbx_zip *z = uses ? open_set_zip(dev_zips[d].set) : NULL;
		if (z)
			s_zips[s_nzips++] = z;
	}
	// a .7z set extracted now, before the game's memory is taken (once: into the cache folder, read from there after)
	rbx_zip_set_progress(unpack_progress, NULL);
	for (int z = 0; z < s_nzips; z++)
		if (rbx_zip_prepare(s_zips[z])) {
			rbx_zip_set_progress(NULL, NULL);
			rbx_fail("%s.7z: cannot extract (%s)", rbx_zip_7z_name(s_zips[z]), rbx_zip_error(s_zips[z]));
			for (int k = 0; k < s_nzips; k++)
				rbx_zip_close(s_zips[k]);
			s_nzips = 0;
			return -1;
		}
	rbx_zip_set_progress(NULL, NULL);
	uint8_t heap_want[MAX_REGIONS];   // (the plain regions: malloc'd after the loop below)
	memset(heap_want, 0, sizeof(heap_want));
	s_nreg = 0;
	s_io_req = 0;
	s_fail_sticky = 0;
	memset(s_reg_missing, 0, sizeof(s_reg_missing));
	for (const rbx_rom_region *r = g->regions; r->name && s_nreg < MAX_REGIONS; r++) {
		// a file region: whole ROM files end to end from its start (ADR-222: one or more), nothing else loaded into it
		int isfile = 0, loads = 0;
		uint32_t next = 0;
		s_reg_swap16[s_nreg] = 0;
		for (const char *const *f = drv ? drv->file_regions : NULL; f && *f && !isfile; f++)
			isfile = !strcmp(*f, r->name);
		if (isfile && drv->file_region_want && !drv->file_region_want(g, r->name))
			isfile = 0;
		for (const rbx_rom_load *l = g->loads; isfile && l->op != RBX_ROM_END; l++)
			if (l->region == s_nreg && (l->op != RBX_ROM_LOAD || l->offset != next || l->skip ||
			                            ((l->group > 1 || l->reverse) && !(l->group == 2 && l->reverse == 1)) ||
			                            (loads && s_reg_swap16[s_nreg] != (l->group == 2))))
				isfile = 0;
			else if (l->region == s_nreg) {
				s_reg_swap16[s_nreg] = l->group == 2;   // (ROM_LOAD16_WORD_SWAP: the file's bytes, the driver swaps)
				next += l->length;
				loads++;
			}
		if (!isfile || next != r->size)
			s_reg_swap16[s_nreg] = 0;
		s_reg_isfile[s_nreg] = (uint8_t)(isfile && loads >= 1 && next == r->size && !(r->flags & RBX_REGION_INVERT));
		s_reg_fp[s_nreg] = NULL;
		s_reg_blk[s_nreg] = NULL;
		s_reg_pre[s_nreg] = 0;
		int isblk = 0;
		for (const char *const *f = drv ? drv->block_regions : NULL; f && *f && !isblk; f++)
			isblk = !strcmp(*f, r->name);
		if (isblk && !s_reg_isfile[s_nreg] && !(r->flags & RBX_REGION_INVERT) && blk_layout_ok(g, s_nreg, r->size)) {
			if (!(s_reg_blk[s_nreg] = blk_new(r->size, r->fill))) {
				rbx_fail("out of memory (%s blocks)", r->name);
				return -1;
			}
			s_reg_data[s_nreg] = NULL;
			s_reg_size[s_nreg] = r->size;
			s_nreg++;
			continue;
		}
		if (s_reg_isfile[s_nreg]) {
			s_reg_data[s_nreg] = NULL;
			s_reg_size[s_nreg] = r->size;
			s_nreg++;
			continue;
		}
		s_reg_data[s_nreg] = NULL;   // (allocated below, the largest first)
		s_reg_size[s_nreg] = r->size;
		heap_want[s_nreg] = 1;
		s_nreg++;
	}
	// (ADR-521) the plain regions allocated the largest first: after another game the heap may be in pieces (kf2k3pcb
	// after five ZN games: its 96 MB sprites refused once the 26 MB of smaller regions before them in the table had
	// taken the largest hole). The total and the heap's largest free block logged for the device
	{
		uint64_t total = 0;
		uint32_t big = 0;
		for (int i = 0; i < s_nreg; i++)
			if (heap_want[i]) {
				total += s_reg_size[i];
				big = s_reg_size[i] > big ? s_reg_size[i] : big;
			}
		const uint32_t hole = heap_largest_free();
		rbx_log("load: regions %u KB (largest %u KB), heap's largest free block %u KB", (unsigned)(total >> 10),
		        (unsigned)(big >> 10), (unsigned)(hole >> 10));
		heap_log("before the regions");
		// (ADR-539) a region of 32 MB or more in a memory block of its own beyond the heap when the frontend gives
		// one (the Vita's main memory: rbx_config.big_alloc, its reserve kept), else the heap, else the slower memory
		// (CDRAM): a 96 MB hole is the first thing another game's leftovers break up
		uint32_t mb_kb = 0;
		for (;;) {
			int k = -1;
			for (int i = 0; i < s_nreg; i++)
				if (heap_want[i] && !s_reg_data[i] && (k < 0 || s_reg_size[i] > s_reg_size[k]))
					k = i;
			if (k < 0)
				break;
			const int large = s_reg_size[k] >= (32u << 20) && s_cfg.big_alloc && s_cfg.big_free;
			if (large && (s_reg_data[k] = (uint8_t *)s_cfg.big_alloc(s_reg_size[k], 0)) != NULL)
				s_reg_mb[k] = 1;
			else if (!(s_reg_data[k] = (uint8_t *)malloc(s_reg_size[k])) && large &&
			         (s_reg_data[k] = (uint8_t *)s_cfg.big_alloc(s_reg_size[k], 1)) != NULL)
				s_reg_mb[k] = 1;
			if (s_reg_mb[k])
				mb_kb += s_reg_size[k] >> 10;
			if (!s_reg_data[k]) {
				const uint32_t now = heap_largest_free();
				rbx_log("load: out of memory for %s (%u KB): largest free block %u KB (%u KB before the regions)",
				        g->regions[k].name, (unsigned)(s_reg_size[k] >> 10), (unsigned)(now >> 10),
				        (unsigned)(hole >> 10));
				heap_log("at the failure");
				rbx_fail("out of memory (%s, %u bytes)", g->regions[k].name, (unsigned)s_reg_size[k]);
				return -1;
			}
		}
		if (mb_kb)
			rbx_log("load: %u KB of the regions in memory blocks", (unsigned)mb_kb);
	}
	for (int i = 0; i < s_nreg; i++)
		if (heap_want[i]) {
			const rbx_rom_region *r = &g->regions[i];
			if (drv && drv->region_preload && drv->region_preload(g, r->name, s_reg_data[i], r->size) == 1)
				s_reg_pre[i] = 1;
			else
				memset(s_reg_data[i], r->fill, r->size);
		}
	// (the chosen BIOS in place of the default: kept until the game ends, s_reg_missing may point into it; freed by
	// release: a static here was reset by the next game's fresh core before it was freed, a leak each game)
	free(s_bios_loads);
	rbx_rom_load *const bl = s_bios_loads = bios_loads(g);
	const rbx_rom_load *const loads = bl ? bl : g->loads;
	int total = 0, done = 0;
	for (const rbx_rom_load *l = loads; l->op != RBX_ROM_END; l++)
		total++;
	uint8_t *file = NULL;
	uint32_t flen = 0, fpos = 0;
	const rbx_rom_load *last = NULL;
	int rc = 0, fin = 0;   // (the regions before fin are done: their post-processing applied, as MAME region_post_process)
	for (const rbx_rom_load *l = loads; l->op != RBX_ROM_END; l++, done++) {
		for (; fin < l->region; fin++)
			region_post(g, fin);
		uint8_t *reg = s_reg_data[l->region];
		uint32_t rsize = s_reg_size[l->region];
		if (s_reg_pre[l->region]) {   // (the driver gave its bytes)
			free(file);
			file = NULL;
			last = NULL;
			continue;
		}
		if (s_reg_blk[l->region]) {   // (RBX_ROM_LOADs only: blk_layout_ok) a pair's two files read together
			const rbx_rom_load *pair = NULL;
			for (const rbx_rom_load *o = loads; o->op != RBX_ROM_END && !pair; o++)
				if (o != l && o->region == l->region && (o->offset & ~3u) == (l->offset & ~3u) && o->offset != l->offset)
					pair = o;
			if (pair && pair < l) {   // (read with its pair)
				last = NULL;
				continue;
			}
			const int lane = (int)((l->offset >> 1) & 1);
			if (blk_pair_load(l->region, lane ? pair : l, lane ? l : pair, done, total) == -2) {
				rc = -1;
				goto out;
			}
			last = NULL;
			continue;
		}
		if (s_reg_isfile[l->region]) {   // (RBX_ROM_LOADs only, all read with the region's first)
			int first = 1;
			for (const rbx_rom_load *o = loads; o < l && first; o++)
				first = o->region != l->region;
			if (first && file_region_load(l->region, loads, l, done, total) == -2) {
				rc = -1;
				goto out;
			}
			last = NULL;
			continue;
		}
		switch (l->op) {
		case RBX_ROM_LOAD:
			free(file);
			file = NULL;
			// (not used again by a CONTINUE / RELOAD after it: unpacked straight into the region)
			if (l[1].op != RBX_ROM_CONTINUE && l[1].op != RBX_ROM_RELOAD && l->reverse < 2) {
				const int sr = stream_rom_file(l, reg, rsize);
				if (!sr) {
					last = NULL;
					break;
				}
				if (sr == -1) {
					rbx_log("%s: missing %s (crc %08x)", g->set, l->file, (unsigned)l->crc);
					if (!s_reg_missing[l->region])
						s_reg_missing[l->region] = l;
					last = NULL;
					break;
				}
			}
			file = read_rom_file(l, &flen);
			if (!file) {   // (reported if the driver asks for this region: rbx_region)
				rbx_log("%s: missing %s (crc %08x)", g->set, l->file, (unsigned)l->crc);
				if (!s_reg_missing[l->region])
					s_reg_missing[l->region] = l;
				last = NULL;
				break;
			}
			last = l;
			fpos = 0;
			place(reg, rsize, l->offset, file, flen, &fpos, l->length, l->group, l->skip, l->reverse);
			break;
		case RBX_ROM_CONTINUE:
			if (file && last)
				place(reg, rsize, l->offset, file, flen, &fpos, l->length, last->group, last->skip, last->reverse);
			break;
		case RBX_ROM_RELOAD:
			if (file && last) {
				fpos = 0;
				place(reg, rsize, l->offset, file, flen, &fpos, l->length, last->group, last->skip, last->reverse);
			}
			break;
		case RBX_ROM_FILL:
			if (l->offset < rsize)
				memset(reg + l->offset, (int)l->value, l->offset + l->length <= rsize ? l->length : rsize - l->offset);
			break;
		case RBX_ROM_COPY: {
			int sr = (int)(l->value >> 24);
			uint32_t so = (l->value & 0xffffff) | l->crc << 24;
			if (so + l->length <= s_reg_size[sr] && l->offset + l->length <= rsize)
				memmove(reg + l->offset, s_reg_data[sr] + so, l->length);
			break;
		}
		}
		if (s_cfg.progress && total)
			s_cfg.progress(done * 900 / total, s_cfg.progress_user);
	}
	for (; fin < s_nreg; fin++)
		region_post(g, fin);
	for (int r = 0; r < s_nreg; r++)
		if (blk_region_finish(r)) {
			rc = -1;
			goto out;
		}
out:
	free(file);
	for (int z = 0; z < s_nzips; z++)
		rbx_zip_close(s_zips[z]);
	s_nzips = 0;
	return rc;
}

// ---- input ports ----
#define MAX_PORTS 32
#define MAX_FIELDS 256
static int s_nports;
static uint32_t s_port_val[MAX_PORTS];
static uint32_t s_custom_mask[MAX_PORTS], s_custom_val[MAX_PORTS];
static uint32_t s_custom_inv[MAX_PORTS];   // active-low IPT_CUSTOM bits (the driver gives line levels: 1 = asserted)
static uint32_t s_dip_val[MAX_FIELDS];      // current value of each DIP / config field
static uint8_t s_impulse[MAX_FIELDS], s_prev_on[MAX_FIELDS];
static uint32_t s_in_player[4], s_in_sys;
static uint32_t s_in_set[4];   // (the frontend's rbx_set_input; s_in_player adds the general inputs' pedals to player 1)
static uint32_t s_gen_on;      // (the general inputs held, 1 << RBX_GEN_*)
static uint32_t s_gen_pedal;   // (the pedals of the running game worked by its buttons: RBX_IN_B1 << k)
static uint32_t s_start_btn;   // (each player's button START presses, 4 bits a player: 0 none, the game has a START)
static int s_gen_z;            // (the throttle lever, rbx_throttle)
#define THROTTLE_STEP 4        // (a frame while Throttle Up / Down is held: the whole travel in about a second)
static int s_analog[4][2];
static int s_rstick[4][2];   // (the right stick, rbx_set_rstick)
// the analog fields the core moves (update_ports, issue #35): the driver's own analog types (it asked rbx_analog,
// rbx_analog_dpad or rbx_dial for them) are left alone; each field's position in 1/100 of its units
static uint8_t s_an_own[4][RBX_IPT_COUNT];
static int32_t s_an_pos[MAX_FIELDS];
static uint8_t s_an_last[MAX_FIELDS];   // (1: the last move was a key, 2: the stick; a key with no delta: 3 = held)
static uint8_t s_an_idx[MAX_FIELDS];    // (the field's rbx_ipt_analog in the game's list + 1, 0 none)
static uint8_t s_an_init[MAX_FIELDS];   // (its position set: at its default, the middle of a light gun's range)
static uint8_t s_an_second[MAX_FIELDS]; // (a player's second AD_STICK_X / Y: the right stick, analog_init)

int rbx_port_find(const char *tag)
{
	for (int i = 0; s_game && s_game->ports[i].tag; i++)
		if (!strcmp(s_game->ports[i].tag, tag))
			return i;
	return -1;
}

int rbx_port_has(int port, int type)
{
	if (!s_game || port < 0 || port >= s_nports)
		return 0;
	const rbx_ipt_port *pt = &s_game->ports[port];
	for (int i = pt->first; i < pt->first + pt->count; i++)
		if (s_game->fields[i].type == type)
			return 1;
	return 0;
}

uint32_t rbx_port_read(int port)
{
	if (port < 0 || port >= s_nports)
		return 0xffffffff;
	return (s_port_val[port] & ~s_custom_mask[port]) | ((s_custom_val[port] ^ s_custom_inv[port]) & s_custom_mask[port]);
}

void rbx_port_custom(int port, uint32_t mask, uint32_t value)
{
	if (port < 0 || port >= s_nports)
		return;
	s_custom_mask[port] |= mask;
	s_custom_val[port] = (s_custom_val[port] & ~mask) | (value & mask);
}

int rbx_analog(int player, int type)
{
	if (player < 1 || player > 4)
		return 0;
	if (type >= 0 && type < RBX_IPT_COUNT)
		s_an_own[player - 1][type] = 1;
	int y = type == RBX_IPT_TRACKBALL_Y || type == RBX_IPT_AD_STICK_Y || type == RBX_IPT_LIGHTGUN_Y;
	int v = s_analog[player - 1][y];
	if (type == RBX_IPT_PEDAL)   // pedals: stick up = pressed further
		v = -s_analog[player - 1][1];
	if (!v && (type == RBX_IPT_LIGHTGUN_X || type == RBX_IPT_LIGHTGUN_Y)) {
		// no pointing device: the d-pad moves the light gun crosshair (4 counts per frame; boards with paddles or
		// trackballs do their own d-pad fallback)
		uint32_t in = s_in_player[player - 1];
		if (y)
			v = ((in & RBX_IN_DOWN) ? 4 : 0) - ((in & RBX_IN_UP) ? 4 : 0);
		else
			v = ((in & RBX_IN_RIGHT) ? 4 : 0) - ((in & RBX_IN_LEFT) ? 4 : 0);
	}
	return v;
}

int rbx_analog_dpad(int player, int type, int step)
{
	const int v = rbx_analog(player, type);
	if (v || player < 1 || player > 4)
		return v;
	const uint32_t in = s_in_player[player - 1];
	if (type == RBX_IPT_TRACKBALL_Y || type == RBX_IPT_AD_STICK_Y || type == RBX_IPT_LIGHTGUN_Y)
		return ((in & RBX_IN_DOWN) ? step : 0) - ((in & RBX_IN_UP) ? step : 0);
	return ((in & RBX_IN_RIGHT) ? step : 0) - ((in & RBX_IN_LEFT) ? step : 0);
}

uint32_t rbx_player_input(int player) { return player >= 1 && player <= 4 ? s_in_player[player - 1] : 0; }

// the player's sticks as MAME's digital_joystick::frame_update gives them: opposite directions held together (the D-pad
// and the analog stick of the Vita, a macro) cancel out. A real stick cannot do that: fatfursp hangs on it (issue #54)
static int s_stick_free;   // (the games MAME leaves out, PORT_16WAY: their directions are separate buttons)
static uint32_t stick_bits(uint32_t in)
{
	if (s_stick_free)
		return in;
	static const uint32_t pair[4] = { RBX_IN_UP | RBX_IN_DOWN, RBX_IN_LEFT | RBX_IN_RIGHT,
	                                  RBX_IN_RUP | RBX_IN_RDOWN, RBX_IN_RLEFT | RBX_IN_RRIGHT };
	for (int k = 0; k < 4; k++)
		if ((in & pair[k]) == pair[k])
			in &= ~pair[k];
	return in;
}
uint32_t rbx_stick_input(int player) { return stick_bits(rbx_player_input(player)); }

uint32_t rbx_input(int player) { return player >= 1 && player <= 4 ? s_in_player[player - 1] : 0; }
static uint32_t gen_pedal_bits(void)
{
	uint32_t b = 0;
	for (int k = 0; k < 3; k++)
		if ((s_gen_on >> (RBX_GEN_PEDAL1 + k) & 1) && (s_gen_pedal & (RBX_IN_B1 << k)))
			b |= RBX_IN_B1 << k;
	return b;
}
void rbx_set_input(int player, uint32_t bits)
{
	if (player >= 0 && player < 4) {
		// (a game without a START for the player (MAME: its cabinet starts with a button: Guardians, Gauntlet, TMNT):
		// START presses that button, issue #36)
		if ((bits & RBX_IN_START) && (s_start_btn >> (player * 4) & 15)) {
			const int sb = (int)(s_start_btn >> (player * 4) & 15);
			bits |= sb == 7 ? RBX_IN_PEDAL1 : RBX_IN_B1 << (sb - 1);   // (7: START_PEDAL, below)
		}
		for (int k = 0; k < 3; k++)
			if ((bits & (RBX_IN_PEDAL1 << k)) && (s_gen_pedal & (RBX_IN_B1 << k)))
				bits |= RBX_IN_B1 << k;
		s_in_set[player] = bits;
		s_in_player[player] = bits | (player == 0 ? gen_pedal_bits() : 0);
	}
}
void rbx_set_general(int g, int on)
{
	if (g < 0 || g >= RBX_GEN_COUNT || (g >= RBX_GEN_PEDAL1 && g <= RBX_GEN_PEDAL3))   // (the pedals: the players' keys)
		return;
	s_gen_on = on ? s_gen_on | 1u << g : s_gen_on & ~(1u << g);
	s_in_player[0] = s_in_set[0] | gen_pedal_bits();
}
static int gen_on(int g) { return (s_gen_on >> g) & 1; }
int rbx_throttle(void)
{
	s_throttle_read = 1;
	return s_gen_z;
}
// the button that starts a game without a MAME START (found by tools/input_check.py, user 12-03 issue #36): button 1
// but for these (the set or its parent)
// (force: also in a game whose MAME START is not how its cabinet starts: Devil World's START is its map button,
// the racing games start on their accelerator pedal (7: pedal 1), Battle Shark on its trigger; START works both then)
#define START_PEDAL 7
static const struct { const char *set; uint8_t button, force; } s_start_by[] = {
	{ "gauntlet", 2, 0 }, { "gaunt2", 2, 0 }, { "eprom", 2, 0 }, { "guts", 2, 0 }, { "dangerex", 2, 0 }, { "joust2", 2, 0 },
	{ "mainevt", 2, 0 }, { "bwcasino", 2, 0 }, { "sltpcycl", 2, 0 }, { "pitfight", 3, 0 }, { "suhosong", 3, 0 },
	{ "guardian", 3, 0 }, { "sbagman", 2, 0 }, { "badlands", 2, 0 }, { "ccastles", 1, 1 }, { "devilw", 1, 1 }, { "bshark", 1, 1 }, { "contcirc", 1, 1 },
	{ "hotrod", START_PEDAL, 1 }, { "finalap2", START_PEDAL, 1 }, { "finalap3", START_PEDAL, 1 },
	{ "fourtrax", START_PEDAL, 1 }, { "suzuka8h", START_PEDAL, 1 }, { "suzuk8h2", START_PEDAL, 1 },
};
static void start_init(int gi, const rbx_game *g)
{
	s_start_btn = 0;
	s_stick_free = !strcmp(g->set, "bam2") || !strcmp(g->set, "subroc3d");
	int b = 1, force = 0;
	for (unsigned k = 0; k < sizeof(s_start_by) / sizeof(s_start_by[0]); k++)
		if (!strcmp(g->set, s_start_by[k].set) || (g->parent && !strcmp(g->parent, s_start_by[k].set))) {
			b = s_start_by[k].button;
			force = s_start_by[k].force;
		}
	for (int p = 0; p < 4; p++) {   // (a player without its START who has that button, or the games above)
		const int has = b == START_PEDAL ? rbx_game_has_input(gi, RBX_IPT_PEDAL, p + 1) :
			rbx_game_has_input(gi, RBX_IPT_BUTTON1 + b - 1, p + 1) || (b <= 3 && rbx_game_has_input(gi, RBX_IPT_PEDAL + b - 1, p + 1));
		if ((force || !rbx_game_has_input(gi, RBX_IPT_START1 + p, 0)) && has)   // (its pedal too: Hydra)
			s_start_btn |= (uint32_t)b << (p * 4);
	}
}
// the general inputs' setup for the game starting (rbx_init)
static void gen_init(const rbx_game *g)
{
	s_gen_on = 0;
	s_gen_pedal = 0;
	s_throttle_read = 0;
	s_gen_z = 0x80;
	for (int k = 0; k < 3; k++)
		if (game_pedal_button(g, k))
			s_gen_pedal |= RBX_IN_B1 << k;
	for (int p = 0; g->ports[p].tag; p++)
		for (int i = g->ports[p].first; i < g->ports[p].first + g->ports[p].count; i++)
			if (g->fields[i].type == RBX_IPT_AD_STICK_Z) {
				s_gen_z = (int)(g->fields[i].def & 0xff);
				return;
			}
}
// once a frame: the throttle moved by its keys (held where they leave it, as a lever is)
static void gen_frame(void)
{
	const int d = (gen_on(RBX_GEN_THROTTLE_UP) ? THROTTLE_STEP : 0) - (gen_on(RBX_GEN_THROTTLE_DOWN) ? THROTTLE_STEP : 0);
	s_gen_z = s_gen_z + d < 0 ? 0 : s_gen_z + d > 255 ? 255 : s_gen_z + d;
}
uint32_t rbx_input_bits(int player) { return player >= 1 && player <= 4 ? s_in_player[player - 1] : 0; }
void rbx_set_system(uint32_t bits) { s_in_sys = bits; }
void rbx_set_analog(int player, int axis, int delta) { if (player >= 0 && player < 4 && axis >= 0 && axis < 2) s_analog[player][axis] = delta; }
void rbx_set_rstick(int player, int x, int y)
{
	if (player >= 0 && player < 4) {
		s_rstick[player][0] = x;
		s_rstick[player][1] = y;
	}
}

// ---- light guns, wheels, levers held by the frontend (ADR-425) ----
// (zero = off: the frontend sets them each frame; a game without them never gets them)
static uint8_t s_gun_on[4], s_gun_out[4];
static int s_gun_xy[4][2];
static int s_gun_plain;   // set by rbx_gun_plain()
void rbx_gun_plain(int on) { s_gun_plain = on; }
static uint8_t s_wheel_on[4], s_lever_on[4], s_dual_stick;
void rbx_set_dual_stick(int on) { s_dual_stick = on != 0; }
static int s_wheel_v[4], s_lever_v[4];
void rbx_set_gun(int player, int x, int y)
{
	if (player < 0 || player > 3)
		return;
	s_gun_on[player] = x != RBX_GUN_OFF;
	s_gun_out[player] = x == RBX_GUN_OUT;
	s_gun_xy[player][0] = x < 0 ? 0 : x > 65535 ? 65535 : x;
	s_gun_xy[player][1] = y < 0 ? 0 : y > 65535 ? 65535 : y;
}
static int clamp_axis(int v) { return v < -32767 ? -32767 : v > 32767 ? 32767 : v; }
void rbx_set_wheel(int player, int v)
{
	if (player < 0 || player > 3)
		return;
	s_wheel_on[player] = v != RBX_WHEEL_OFF;
	s_wheel_v[player] = clamp_axis(v);
}
void rbx_set_lever(int player, int v)
{
	if (player < 0 || player > 3)
		return;
	s_lever_on[player] = v != RBX_WHEEL_OFF;
	s_lever_v[player] = clamp_axis(v);
}
int rbx_gun_frac(int player, int axis)
{
	if (player < 1 || player > 4 || !s_gun_on[player - 1])
		return -1;
	return s_gun_out[player - 1] ? RBX_GUN_FRAC_OUT : s_gun_xy[player - 1][axis ? 1 : 0];
}
int rbx_wheel_abs(int player, int *v)
{
	if (player < 1 || player > 4 || !s_wheel_on[player - 1])
		return 0;
	*v = s_wheel_v[player - 1];
	return 1;
}
int rbx_lever_abs(int player, int *v)
{
	if (player < 1 || player > 4 || !s_lever_on[player - 1])
		return 0;
	*v = s_lever_v[player - 1];
	return 1;
}
void rbx_gun_log(const char *what, int player, int axis, int v)
{
#ifndef VITA
	static int on = -1, last[8][4][2];
	static const char *lw[8];
	if (on < 0)
		on = getenv("RBX_GUN_LOG") != NULL;
	if (!on || player < 1 || player > 4)
		return;
	int k = 0;
	while (k < 7 && lw[k] && strcmp(lw[k], what))
		k++;
	if (!lw[k]) {
		lw[k] = what;
		for (int p = 0; p < 4; p++)
			last[k][p][0] = last[k][p][1] = -999999;
	}
	if (last[k][player - 1][axis & 1] != v) {
		last[k][player - 1][axis & 1] = v;
		fprintf(stderr, "gun %s p%d %c %d (0x%x)\n", what, player, axis ? 'y' : 'x', v, (unsigned)v);
	}
#else
	(void)what; (void)player; (void)axis; (void)v;
#endif
}
// the value of field k (its range PORT_MINMAX, else the mask's) that puts MAME's crosshair (PORT_CROSSHAIR: the axis,
// scale and offset, ioport_field::crosshair_read; the value read with PORT_REVERSE applied) where the player aims:
// the game sees the shot where the frontend draws its crosshair. Off the screen: the pointer beyond the top left
static int gun_value(int player, int k)
{
	const rbx_ipt_field *f = &s_game->fields[k];
	int32_t mn = 0, mx = (int32_t)(f->mask >> __builtin_ctz(f->mask));
	int axis = f->type == RBX_IPT_LIGHTGUN_Y || f->type == RBX_IPT_AD_STICK_Y;
	float sc = 1.0f, off = 0.0f;
	if (k < MAX_FIELDS && s_an_idx[k]) {
		const rbx_ipt_analog *a = &s_game->analog[s_an_idx[k] - 1];
		mn = (int32_t)a->min;
		mx = (int32_t)a->max;
		if (a->ch_axis) {
			axis = a->ch_axis == 2;
			sc = a->ch_scale ? a->ch_scale : 1.0f;
			off = a->ch_off;
		}
	}
	const float fp = s_gun_out[player - 1] ? -1.0f : (float)s_gun_xy[player - 1][axis] / 65535.0f;
	float n = sc > 0.0f ? (fp - off) / sc : 1.0f - (fp - off) / -sc;
	if (s_gun_plain && fp >= 0.0f) {   // rbx_gun_plain: use the raw aim, mirrored for PORT_REVERSE
		n = fp;
		if (k < MAX_FIELDS && s_an_idx[k] && (s_game->analog[s_an_idx[k] - 1].flags & RBX_AN_REVERSE))
			n = 1.0f - n;
	}
	n = n < 0.0f ? 0.0f : n > 1.0f ? 1.0f : n;
	return (int)(mn + (int32_t)((float)(mx - mn) * n + 0.5f));
}
// the player's light gun field of a type: that type's, else (a light gun type asked) an AD_STICK of the same axis
// with a crosshair (Space Gun, Operation Thunderbolt: their guns are MAME analog sticks); -1 none
static int gun_field(int type, int player)
{
	for (int pass = 0; pass < 2; pass++) {
		const int t = pass ? (type == RBX_IPT_LIGHTGUN_X ? RBX_IPT_AD_STICK_X : type == RBX_IPT_LIGHTGUN_Y ?
		                      RBX_IPT_AD_STICK_Y : -1) : type;
		if (t < 0)
			break;
		for (int i = 0; s_game && s_game->ports[i].tag; i++) {
			const rbx_ipt_port *pt = &s_game->ports[i];
			for (int k = pt->first; k < pt->first + pt->count; k++) {
				const rbx_ipt_field *f = &s_game->fields[k];
				if (f->type != t || (f->player ? f->player : 1) != player || !f->mask || k >= MAX_FIELDS)
					continue;
				if (pass && !(s_an_idx[k] && s_game->analog[s_an_idx[k] - 1].ch_axis))
					continue;
				return k;
			}
		}
	}
	return -1;
}
int rbx_gun_abs(int player, int type, int *v)
{
	if (player < 1 || player > 4 || !s_gun_on[player - 1] || !s_game)
		return 0;
	const int k = gun_field(type, player);
	if (k < 0)
		return 0;
	if (type >= 0 && type < RBX_IPT_COUNT)
		s_an_own[player - 1][type] = 1;
	*v = gun_value(player, k);
	rbx_gun_log("port", player, type == RBX_IPT_LIGHTGUN_Y, *v);
	return 1;
}
// a field the frontend can aim: a light gun's, or an analog stick's MAME draws a crosshair for
static int field_aimed(const rbx_game *g, int k)
{
	const int t = g->fields[k].type;
	if (t == RBX_IPT_LIGHTGUN_X || t == RBX_IPT_LIGHTGUN_Y)
		return 1;
	if (t != RBX_IPT_AD_STICK_X && t != RBX_IPT_AD_STICK_Y)
		return 0;
	for (int a = 0; g->analog && g->analog[a].field != 0xffff; a++)
		if (g->analog[a].field == k)
			return g->analog[a].ch_axis != 0;
	return 0;
}

// ---- rotary joysticks and dials on the right stick ----
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define RSTICK_AIM 40    // (radius from the centre that aims; below the frontend's stick-as-keys 48 an axis)
#define RSTICK_DEAD 24    // (a dial's dead zone on x)
#define ROT_REPEAT 4      // (frames a step while a rotate key is held: 15 positions a second)
#define ROT_SETTLE 8      // (frames at most waiting for the game to turn after a step it was given)
int rbx_rotary_turn(rbx_rotary *r, int player, int n, int value, int cw, int dirs, int facing)
{
	if (player < 1 || player > 4 || n < 2)
		return value;
	const int sg = cw < 0 ? -1 : 1;
	const int x = s_rstick[player - 1][0], y = s_rstick[player - 1][1];
	int d = 0;
	if (r->wait && (facing != r->last || !--r->wait))   // (the last step taken, or given up waiting)
		r->wait = 0;
	if (facing >= 0 && dirs >= 2 && x * x + y * y >= RSTICK_AIM * RSTICK_AIM) {
		// the stick's angle clockwise from up (y grows down) as the nearest of the game's directions; a step towards it
		// the short way, the next once the game has turned
		const double a = atan2((double)x, (double)-y);   // -pi .. pi
		int t = (int)floor(a * dirs / (2.0 * M_PI) + 0.5) % dirs;
		if (t < 0)
			t += dirs;
		const int diff = (t - facing % dirs + dirs) % dirs;
		if (diff && !r->wait) {
			d = diff <= dirs / 2 ? 1 : -1;
			r->wait = ROT_SETTLE;
			r->last = (uint8_t)facing;
		}
		r->hold = 0;
	} else {
		const uint32_t in = s_in_player[player - 1];
		const int k = ((in & RBX_IN_RRIGHT) ? 1 : 0) - ((in & RBX_IN_RLEFT) ? 1 : 0);
		if (!k)
			r->hold = 0;
		else {
			if (!r->hold)
				d = k;
			r->hold = (uint8_t)((r->hold + 1) % ROT_REPEAT);
		}
	}
	return d ? ((value + d * sg) % n + n) % n : value;
}

int rbx_dial(int player, int step, int dpad)
{
	if (player < 1 || player > 4)
		return 0;
	s_an_own[player - 1][RBX_IPT_DIAL] = 1;
	const int x = s_rstick[player - 1][0];
	if (x > RSTICK_DEAD || x < -RSTICK_DEAD) {   // (by how far: 1 .. step)
		const int m = (x < 0 ? -x : x) - RSTICK_DEAD, span = 127 - RSTICK_DEAD;
		int v = (m * step + span / 2) / span;
		v = v < 1 ? 1 : v > step ? step : v;
		return x < 0 ? -v : v;
	}
	const uint32_t in = s_in_player[player - 1];
	const int k = ((in & RBX_IN_RRIGHT) ? 1 : 0) - ((in & RBX_IN_RLEFT) ? 1 : 0);
	if (k)
		return k * step;
	return dpad ? rbx_analog_dpad(player, RBX_IPT_DIAL, step) : 0;
}

static int field_pressed(const rbx_ipt_field *f)
{
	int p = f->player >= 1 && f->player <= 4 ? f->player - 1 : 0;
	uint32_t in = s_in_player[p];
	if ((f->type >= RBX_IPT_JOYSTICK_UP && f->type <= RBX_IPT_JOYSTICK_RIGHT) ||
	    (f->type >= RBX_IPT_JOYSTICKRIGHT_UP && f->type <= RBX_IPT_JOYSTICKRIGHT_RIGHT))
		in = stick_bits(in);
	switch (f->type) {
	case RBX_IPT_JOYSTICK_UP: return !!(in & RBX_IN_UP);
	case RBX_IPT_JOYSTICK_DOWN: return !!(in & RBX_IN_DOWN);
	case RBX_IPT_JOYSTICK_LEFT: return !!(in & RBX_IN_LEFT);
	case RBX_IPT_JOYSTICK_RIGHT: return !!(in & RBX_IN_RIGHT);
	// twin sticks: the left one is the joystick (tools/gen_games.py), the right one its own bits
	case RBX_IPT_JOYSTICKRIGHT_UP: return !!(in & RBX_IN_RUP);
	case RBX_IPT_JOYSTICKRIGHT_DOWN: return !!(in & RBX_IN_RDOWN);
	case RBX_IPT_JOYSTICKRIGHT_LEFT: return !!(in & RBX_IN_RLEFT);
	case RBX_IPT_JOYSTICKRIGHT_RIGHT: return !!(in & RBX_IN_RRIGHT);
	case RBX_IPT_BUTTON1: case RBX_IPT_BUTTON2: case RBX_IPT_BUTTON3:
	case RBX_IPT_BUTTON4: case RBX_IPT_BUTTON5: case RBX_IPT_BUTTON6:
		return !!(in & (RBX_IN_B1 << (f->type - RBX_IPT_BUTTON1)));
	case RBX_IPT_PEDAL: return !!(in & RBX_IN_B1);   // no analog pedal: button 1 = full throttle
	case RBX_IPT_START1: case RBX_IPT_START2: case RBX_IPT_START3: case RBX_IPT_START4:
		return !!(s_in_player[f->type - RBX_IPT_START1] & RBX_IN_START);
	case RBX_IPT_COIN1: case RBX_IPT_COIN2: case RBX_IPT_COIN3: case RBX_IPT_COIN4:
		return !!(s_in_player[f->type - RBX_IPT_COIN1] & RBX_IN_COIN) ||
		       (f->type == RBX_IPT_COIN3 && gen_on(RBX_GEN_COIN3)) || (f->type == RBX_IPT_COIN4 && gen_on(RBX_GEN_COIN4));
	case RBX_IPT_SERVICE1: case RBX_IPT_SERVICE2: case RBX_IPT_SERVICE3: case RBX_IPT_SERVICE4:
		return !!(s_in_player[f->type - RBX_IPT_SERVICE1] & RBX_IN_SERVICE) ||
		       (f->type == RBX_IPT_SERVICE1 && (s_in_sys & RBX_SYS_SERVICE)) ||
		       gen_on(RBX_GEN_SERVICE1 + (f->type - RBX_IPT_SERVICE1));
	case RBX_IPT_SERVICE: return !!(s_in_sys & RBX_SYS_TEST) || gen_on(RBX_GEN_TEST);
	case RBX_IPT_TILT: return !!(s_in_sys & RBX_SYS_TILT) || gen_on(RBX_GEN_TILT);
	case RBX_IPT_DOOR: return gen_on(RBX_GEN_DOOR);
	case RBX_IPT_GAMBLE_HIGH: return gen_on(RBX_GEN_GAMBLE_HIGH);
	case RBX_IPT_GAMBLE_LOW: return gen_on(RBX_GEN_GAMBLE_LOW);
	case RBX_IPT_GAMBLE_HALF: return gen_on(RBX_GEN_GAMBLE_HALF);
	case RBX_IPT_GAMBLE_KEYIN: return gen_on(RBX_GEN_GAMBLE_KEYIN);
	case RBX_IPT_GAMBLE_KEYOUT: return gen_on(RBX_GEN_GAMBLE_KEYOUT);
	default: return 0;
	}
}

// an analog field read from its port (issue #35: Hydra's wheel, the trackballs of Crystal Castles, Missile Command,
// Centipede, Rampart, Bad Lands' wheels ...): drivers that do not work its type themselves read the field's default.
// Moved here as MAME's analog_field does: the d-pad as its decrement / increment keys (PORT_KEYDELTA x PORT_SENSITIVITY
// / 100 a frame; sticks and paddles go back by PORT_CENTERDELTA once released), the left stick as its analog device
// (absolute types: the position, relative types: a speed). The field's value at bit 0, or -1: not one of these
static int analog_type(int t)
{
	switch (t) {
	case RBX_IPT_TRACKBALL_X: case RBX_IPT_TRACKBALL_Y: case RBX_IPT_DIAL: case RBX_IPT_MOUSE_X: case RBX_IPT_MOUSE_Y:
		return 2;   // relative
	case RBX_IPT_AD_STICK_X: case RBX_IPT_AD_STICK_Y: case RBX_IPT_PADDLE: case RBX_IPT_PADDLE_V:
		return 1;   // absolute, centring
	case RBX_IPT_LIGHTGUN_X: case RBX_IPT_LIGHTGUN_Y:
		return 3;   // absolute, staying
	default:
		return 0;
	}
}
static void analog_init(const rbx_game *g)
{
	memset(s_an_own, 0, sizeof(s_an_own));
	memset(s_an_last, 0, sizeof(s_an_last));
	memset(s_an_idx, 0, sizeof(s_an_idx));
	memset(s_an_init, 0, sizeof(s_an_init));
	for (int k = 0; g->analog && g->analog[k].field != 0xffff && k < 255; k++)
		if (g->analog[k].field < MAX_FIELDS)
			s_an_idx[g->analog[k].field] = (uint8_t)(k + 1);
	for (int i = 0; i < MAX_FIELDS; i++)
		s_an_pos[i] = 0;
	// (a player's second AD_STICK_X / Y field: its right stick, gahaha's "Right X / Y" after "Left X / Y")
	memset(s_an_second, 0, sizeof(s_an_second));
	int seen[4][2] = { { 0 } };
	for (const rbx_ipt_port *p = g->ports; p && p->tag; p++)
		for (int k = p->first; k < p->first + p->count && k < MAX_FIELDS; k++) {
			const rbx_ipt_field *f = &g->fields[k];
			const int pl = f->player >= 1 && f->player <= 4 ? f->player : 1;
			if (f->type == RBX_IPT_AD_STICK_X || f->type == RBX_IPT_AD_STICK_Y)
				s_an_second[k] = seen[pl - 1][f->type == RBX_IPT_AD_STICK_Y]++ == 1;
		}
}
static int analog_field(int i, const rbx_ipt_field *f)
{
	const int kind = analog_type(f->type);
	const int pl = f->player >= 1 && f->player <= 4 ? f->player : 1;
	if (!kind || !f->mask || i >= MAX_FIELDS || s_an_own[pl - 1][f->type])
		return -1;
	const unsigned sh = (unsigned)__builtin_ctz(f->mask);
	const int32_t range = (int32_t)(f->mask >> sh), def = (int32_t)((f->def & f->mask) >> sh);
	// MAME's settings (tables without them: sensitivity 100, a key moving a sixteenth of the range a frame)
	int32_t sens = 100, delta = range / 16 > 1 ? range / 16 : 1, cdelta = delta, mn = 0, mx = range;
	int rev = 0, reset = 0;
	if (s_an_idx[i]) {
		const rbx_ipt_analog *a = &s_game->analog[s_an_idx[i] - 1];
		sens = a->sens ? a->sens : 100;
		delta = a->delta;
		cdelta = a->cdelta;
		mn = (int32_t)a->min;
		mx = (int32_t)a->max;
		rev = a->flags & RBX_AN_REVERSE;
		reset = (a->flags & RBX_AN_RESET) != 0;
	}
	const int y = f->type == RBX_IPT_TRACKBALL_Y || f->type == RBX_IPT_AD_STICK_Y || f->type == RBX_IPT_LIGHTGUN_Y ||
	              f->type == RBX_IPT_PADDLE_V || f->type == RBX_IPT_MOUSE_Y;
	const uint32_t in = s_in_player[pl - 1];
	const int dec = !!(in & (y ? RBX_IN_UP : RBX_IN_LEFT)), inc = !!(in & (y ? RBX_IN_DOWN : RBX_IN_RIGHT));
	int a = s_analog[pl - 1][y];
	a = a > 8 ? 8 : a < -8 ? -8 : a;
	// a key's move this frame (1/100 units): its delta, or one unit a press when it has none
	int32_t key = 0;
	if (dec != inc) {
		if (delta)
			key = (inc ? 1 : -1) * delta * sens;
		else if (s_an_last[i] != 3)
			key = (inc ? 1 : -1) * sens;
	}
	if (!s_an_init[i]) {
		s_an_init[i] = 1;
		s_an_pos[i] = kind == 2 ? 0 : ((def == mn || def == mx) ? (mn + mx + 1) / 2 : def) * 100;
	}
	int32_t p = s_an_pos[i];
	if (s_gun_on[pl - 1] && (kind == 3 || kind == 1) && field_aimed(s_game, i)) {   // (the frontend's aim, ADR-425)
		const int gv = gun_value(pl, i);
		s_an_pos[i] = (rev ? mn + mx - gv : gv) * 100;
		s_an_last[i] = 0;
		rbx_gun_log("field", pl, y, gv);
		return gv;
	}
	// a wheel / lever held by the frontend (rbx_set_wheel / rbx_set_lever), or a second analog stick's right stick:
	// a position -32767..32767 (+ = the field's increasing side), as the stick's below but finer
	int have_ab = 0;
	int32_t ab = 0;
	if (kind == 1 && f->type == RBX_IPT_PADDLE && s_wheel_on[pl - 1]) {
		have_ab = 1;
		ab = s_wheel_v[pl - 1];
	} else if (kind == 1 && f->type == RBX_IPT_AD_STICK_Y && s_lever_on[pl - 1]) {
		have_ab = 1;
		ab = -s_lever_v[pl - 1];   // (+ = up: the y axis grows downwards)
	} else if (kind == 1 && s_an_second[i] && s_dual_stick) {
		const int r = s_rstick[pl - 1][y];
		if (r > 24 || r < -24) {
			have_ab = 1;
			ab = r * 32767 / 127;
			ab = ab > 32767 ? 32767 : ab < -32767 ? -32767 : ab;
		}
		a = 0;   // (not the left stick)
	}
	if (kind == 2) {   // relative: wraps around its range
		const int32_t d = a ? a * 2 * sens : key;   // (the stick full over: 16 units a frame, as MAME's 1/8 a frame)
		p = reset ? d : p + d;
		s_an_last[i] = dec != inc ? 3 : 0;
		s_an_pos[i] = p;
		const int32_t span = mx - mn + 1, u = p >= 0 ? p / 100 : -((-p + 99) / 100);
		int32_t v = rev ? mx + mn - def - u : def + u;
		v = (v - mn) % span;
		return (int)((v < 0 ? v + span : v) + mn);
	}
	// absolute: the position in [mn, mx] (1/100 units) from its centre, MAME's middle when the default is an end
	const int single = def == mn || def == mx;
	const int32_t c = (single ? (mn + mx + 1) / 2 : def) * 100;
	if (have_ab) {   // (held at a position: back at the centre once let go, as the stick)
		if (single)
			p = mn * 100 + (int32_t)((int64_t)(mx - mn) * 100 * (ab + 32767) / 65534);
		else
			p = c + (int32_t)((int64_t)(ab > 0 ? (mx - def) : (def - mn)) * 100 * ab / 32767);
		s_an_last[i] = 2;
	} else if (a && kind == 1) {   // the stick's position
		if (single)
			p = mn * 100 + (mx - mn) * 100 * (a + 8) / 16;
		else
			p = c + (a > 0 ? (mx - def) : (def - mn)) * 100 * a / 8;
		s_an_last[i] = 2;
	} else if (a) {   // (a light gun: the stick moves its crosshair)
		p += a * 2 * sens;
		s_an_last[i] = 2;
	} else if (dec != inc) {
		p += key;
		s_an_last[i] = 3;
	} else if (kind == 1 && s_an_last[i] == 2) {   // (the stick let go: back at the centre)
		p = c;
		s_an_last[i] = 0;
	} else if (kind == 1 && s_an_last[i]) {   // (a key let go: back by the centring delta a frame)
		const int32_t cd = cdelta * sens;
		if (p > c)
			p = p - cd > c ? p - cd : c;
		else if (p < c)
			p = p + cd < c ? p + cd : c;
		s_an_last[i] = p != c;
	}
	if (!s_an_last[i] && kind == 1)
		p = c;
	p = p < mn * 100 ? mn * 100 : p > mx * 100 ? mx * 100 : p;
	s_an_pos[i] = p;
	int32_t v = (p + 50) / 100;
	if (rev) {   // (mirrored about the centre, each side by its share of the range)
		const int32_t cc = c / 100;
		if (single)
			v = mn + mx - v;
		else if (v > cc)
			v = cc - (cc - mn) * (v - cc) / (mx - cc > 0 ? mx - cc : 1);
		else if (v < cc)
			v = cc + (mx - cc) * (cc - v) / (cc - mn > 0 ? cc - mn : 1);
	}
	return (int)(v < mn ? mn : v > mx ? mx : v);
}

// PORT_CONDITION: a field counts while its port's DIP settings say so (the condition's port as the DIP switches set it;
// the fields sharing a bit with one of the other layout otherwise undid a press: qcrayon2's start)
static int field_active(const rbx_ipt_field *f)
{
	if (f->cond_port == 255 || f->cond_port >= s_nports)
		return 1;
	const rbx_ipt_port *cp = &s_game->ports[f->cond_port];
	uint32_t v = 0;
	for (int i = cp->first; i < cp->first + cp->count; i++) {
		const rbx_ipt_field *c = &s_game->fields[i];
		if (c->type == RBX_IPT_DIPSWITCH || c->type == RBX_IPT_CONFIG)
			v |= s_dip_val[i] & c->mask;
		else
			v |= c->def & c->mask;
	}
	const int eq = (v & f->cond_mask) == f->cond_value;
	return f->cond_type == 1 ? eq : f->cond_type == 2 ? !eq : 1;
}

static void update_ports(void)
{
	for (int p = 0; p < s_nports; p++) {
		const rbx_ipt_port *pt = &s_game->ports[p];
		uint32_t v = 0;
		uint32_t covered = 0;
		for (int i = pt->first; i < pt->first + pt->count; i++) {
			const rbx_ipt_field *f = &s_game->fields[i];
			if (!field_active(f))   // (PORT_CONDITION: a field of the other layout, as MAME leaves it out)
				continue;
			covered |= f->mask;
			uint32_t fv = f->def;
			if (f->type == RBX_IPT_DIPSWITCH || f->type == RBX_IPT_CONFIG) {
				fv = s_dip_val[i];
			} else if ((f->type >= RBX_IPT_SERVICE && f->type <= RBX_IPT_BUTTON6) ||
			           (f->type >= RBX_IPT_JOYSTICKRIGHT_UP && f->type <= RBX_IPT_JOYSTICKRIGHT_RIGHT) ||
			           f->type == RBX_IPT_DOOR || (f->type >= RBX_IPT_GAMBLE_HALF && f->type <= RBX_IPT_GAMBLE_KEYOUT)) {
				// (the door and gamble keys: general inputs, not pressed = the field's default as before)
				// (the second joystick's fields too: they are past BUTTON6 in the list, and read nothing before)
				int on = field_pressed(f);
				if (f->impulse) {
					if (on && !s_prev_on[i])
						s_impulse[i] = f->impulse + 1;   // (one frame more: MAME's frames start at the vblank, ours
						// at the top of the screen; a game that saw the pulse in its vblank interrupt and read it
						// again after (Mat Mania's coins: a debounce) found it gone, no credit, user 12-04)
					s_prev_on[i] = (uint8_t)on;
					on = s_impulse[i] > 0;
					if (s_impulse[i])
						s_impulse[i]--;
				}
				if (on)
					fv = f->def ^ f->mask;
			} else if (f->type >= RBX_IPT_PEDAL && f->type <= RBX_IPT_PEDAL3 && f->mask) {
				// an analog pedal read from its port (issue #35, Hydra; #34 Hot Rod): the drivers that do not work it
				// themselves read the field's default, released. Its button (rbx_game_button_label's "Pedal") or the
				// Pedal general input floors it, the left stick pushed up presses it that far (pedal 1)
				const int k = f->type - RBX_IPT_PEDAL, pl = f->player >= 1 && f->player <= 4 ? f->player : 1;
				const unsigned sh = (unsigned)__builtin_ctz(f->mask);
				const rbx_ipt_analog *an = i < MAX_FIELDS && s_an_idx[i] ? &s_game->analog[s_an_idx[i] - 1] : NULL;
				// (PORT_MINMAX's top as floored, PORT_REVERSE: released at the top, Moto Frenzy's throttle)
				const uint32_t mx = an ? an->max : f->mask >> sh, d = (f->def & f->mask) >> sh;
				if (d < mx) {
					uint32_t v = d;
					if (((s_gen_pedal & (RBX_IN_B1 << k)) && (s_in_player[pl - 1] & (RBX_IN_B1 << k))) ||
					    (s_in_player[pl - 1] & (RBX_IN_PEDAL1 << k)) || (pl == 1 && gen_on(RBX_GEN_PEDAL1 + k)))
						v = mx;
					else if (k == 0) {
						const int a = rbx_analog(pl, RBX_IPT_PEDAL);
						if (a > 0)
							v = d + (mx - d) * (uint32_t)(a > 8 ? 8 : a) / 8;
					}
					if (an && (an->flags & RBX_AN_REVERSE))
						v = an->min + an->max - v;
					fv = v << sh;
				}
			} else if (f->type >= RBX_IPT_TRACKBALL_X) {
				const int av = analog_field(i, f);
				if (av >= 0)
					fv = (uint32_t)av << __builtin_ctz(f->mask);
			}
			v |= fv & f->mask;
		}
		// bits no field covers read as 1 (MAME default for unmapped bits is the port default; Taito ports are active low)
		// (12-08: MAME reads them as 0, but the generated tables miss some MAME fields, e.g. CPS1 bootlegs' coinage
		// DIPs: as 0 their coins were not taken. A driver using a port wider than its fields masks it itself)
		s_port_val[p] = v | (~covered & 0xffff);
	}
}

// ---- DIP switches (fields with settings, excluding Unused / Unknown) ----
static int s_dips[MAX_FIELDS], s_ndips;

static void dips_init(void)
{
	s_ndips = 0;
	for (int p = 0; s_game->ports[p].tag; p++)
		for (int i = s_game->ports[p].first; i < s_game->ports[p].first + s_game->ports[p].count && i < MAX_FIELDS; i++) {
			const rbx_ipt_field *f = &s_game->fields[i];
			s_dip_val[i] = f->def;
			if ((f->type == RBX_IPT_DIPSWITCH || f->type == RBX_IPT_CONFIG) && f->set_count > 1 &&
			    strcmp(f->name, "Unused") && strcmp(f->name, "Unknown"))
				s_dips[s_ndips++] = i;
		}
}

int rbx_dip_count(void) { return s_game ? s_ndips : 0; }
const char *rbx_dip_name(int d) { return d >= 0 && d < s_ndips ? s_game->fields[s_dips[d]].name : NULL; }
int rbx_dip_options(int d) { return d >= 0 && d < s_ndips ? s_game->fields[s_dips[d]].set_count : 0; }
const char *rbx_dip_option_name(int d, int o)
{
	if (d < 0 || d >= s_ndips || o < 0 || o >= rbx_dip_options(d))
		return NULL;
	return s_game->settings[s_game->fields[s_dips[d]].set_first + o].name;
}
int rbx_dip_get(int d)
{
	if (d < 0 || d >= s_ndips)
		return -1;
	const rbx_ipt_field *f = &s_game->fields[s_dips[d]];
	for (int o = 0; o < f->set_count; o++)
		if (s_game->settings[f->set_first + o].value == s_dip_val[s_dips[d]])
			return o;
	return -1;
}
void rbx_dip_set(int d, int o)
{
	if (d < 0 || d >= s_ndips || o < 0 || o >= rbx_dip_options(d))
		return;
	const rbx_ipt_field *f = &s_game->fields[s_dips[d]];
	s_dip_val[s_dips[d]] = s_game->settings[f->set_first + o].value;
}
void rbx_dip_defaults(void)
{
	for (int d = 0; d < s_ndips; d++)
		s_dip_val[s_dips[d]] = s_game->fields[s_dips[d]].def;
}
int rbx_dip_raw(uint8_t *out, int max)
{
	int n = 0;
	for (int d = 0; d < s_ndips && n < max; d++)
		out[n++] = (uint8_t)(rbx_dip_get(d) < 0 ? 0xff : rbx_dip_get(d));
	return n;
}
void rbx_dip_set_raw(const uint8_t *in, int n)
{
	for (int d = 0; d < s_ndips && d < n; d++)
		if (in[d] != 0xff)
			rbx_dip_set(d, in[d]);
}

// ---- video ----
rbx_video_t rbx_video;
static uint32_t *s_lut;       // palette in frame buffer format; second half: the RGB888 entries it was made from
static rbx_color_fn s_lut_conv;   // conversion the table was made with (NULL = table invalid)
static int s_lut_bpp;

int rbx_video_setup(int width, int height, int palette_size)
{
	free(rbx_video.bitmap);
	free(rbx_video.palette);
	free(s_lut);
	// the conversion masks pens with palette_size - 1: a size that is not a power of two (Taito O 528, 40, 96 ...) is
	// made the next one up (the entries above the board's stay black). Before, pens past the mask folded onto low ones
	// (Taito O: every colour bank shown in bank 0's greys)
	int p2 = 1;
	while (p2 < palette_size)
		p2 <<= 1;
	palette_size = p2;
	rbx_video.bitmap = (uint16_t *)calloc((size_t)width * height, 2);
	rbx_video.palette = (uint32_t *)calloc(palette_size, 4);
	s_lut = (uint32_t *)calloc((size_t)palette_size * 2, 4);
	s_lut_conv = NULL;
	rbx_video.pitch = width;
	rbx_video.width = width;
	rbx_video.height = height;
	rbx_video.palette_size = palette_size;
	rbx_video.blank = 0;
	rbx_video.palette_used = 0;
	return rbx_video.bitmap && rbx_video.palette && s_lut ? 0 : -1;
}

static uint32_t default_color(int r, int g, int b)
{
	if (s_cfg.bytes_per_pixel == 2)
		return (uint32_t)((r >> 3) << 11 | (g >> 2) << 5 | (b >> 3));
	return (uint32_t)(r << 16 | g << 8 | b);
}

static void video_out(void *fb, int pitch)
{
	rbx_color_fn conv = s_cfg.color ? s_cfg.color : default_color;
	int w = rbx_video.width, h = rbx_video.height;
	if (rbx_video.blank) {
		uint32_t c = conv(0, 0, 0);
		for (int y = 0; y < h; y++) {
			if (s_cfg.bytes_per_pixel == 2) {
				uint16_t *d = (uint16_t *)((uint8_t *)fb + y * pitch);
				for (int x = 0; x < w; x++) d[x] = (uint16_t)c;
			} else {
				uint32_t *d = (uint32_t *)((uint8_t *)fb + y * pitch);
				for (int x = 0; x < w; x++) d[x] = c;
			}
		}
		return;
	}
	// convert the palette entries that changed (large palettes of the multi-screen boards: 16384 entries), only
	// the ones the frame uses when the board says so (F3)
	int npal = rbx_video.palette_used > 0 && rbx_video.palette_used < rbx_video.palette_size ? rbx_video.palette_used : rbx_video.palette_size;
	uint32_t *src = s_lut + rbx_video.palette_size;
	int all = s_lut_conv != conv || s_lut_bpp != s_cfg.bytes_per_pixel;
	for (int i = 0; i < npal; i++) {
		uint32_t c = rbx_video.palette[i];
		if (!all && src[i] == c)
			continue;
		src[i] = c;
		s_lut[i] = conv((c >> 16) & 0xff, (c >> 8) & 0xff, c & 0xff);
	}
	s_lut_conv = conv;
	s_lut_bpp = s_cfg.bytes_per_pixel;
	int mask = rbx_video.palette_size - 1;
	for (int y = 0; y < h; y++) {
		const uint16_t *s = rbx_video.bitmap + y * rbx_video.pitch;
		if (s_cfg.bytes_per_pixel == 2) {
			uint16_t *d = (uint16_t *)((uint8_t *)fb + y * pitch);
			for (int x = 0; x < w; x++) d[x] = (uint16_t)s_lut[s[x] & mask];
		} else {
			uint32_t *d = (uint32_t *)((uint8_t *)fb + y * pitch);
			for (int x = 0; x < w; x++) d[x] = s_lut[s[x] & mask];
		}
	}
}

#ifdef RBX_OUT_PROF   // -DRBX_OUT_PROF: the driver's render and video_out, ms a frame drawn, printed at exit
static double s_vo_ms, s_dr_ms;
static int s_dr_n;
static double prof_ms(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec * 1e3 + t.tv_nsec / 1e6; }
static void vo_print(void)
{
	const int n = s_dr_n ? s_dr_n : 1;
	fprintf(stderr, "OUTPROF %d frames render %.3f video_out %.3f total %.3f ms\n", s_dr_n, s_dr_ms / n, s_vo_ms / n, (s_dr_ms + s_vo_ms) / n);
}
static void video_out_timed(void *fb, int pitch)
{
	const double a = prof_ms();
	video_out(fb, pitch);
	s_vo_ms += prof_ms() - a;
	if (s_dr_n && s_dr_n % 300 == 0)   // (the device: a log line every 300 frames)
		rbx_log("outprof: render %.3f video_out %.3f ms (%dx%d)", s_dr_ms / s_dr_n, s_vo_ms / s_dr_n,
		        rbx_video.width, rbx_video.height);
}
#define video_out video_out_timed
static void drv_render(void)
{
	const double a = prof_ms();
	s_drv->render();
	s_dr_ms += prof_ms() - a;
	if (!s_dr_n++)
		atexit(vo_print);
}
#else
#define drv_render() s_drv->render()
#endif

void rbx_screen(int *w, int *h)
{
	if (w) *w = rbx_video.width;
	if (h) *h = rbx_video.height;
}
static int s_screens = 1;   // (rbx_screens: set by the driver's init, 1 again at every rbx_init)
void rbx_video_set_screens(int n) { s_screens = n < 1 ? 1 : n > 8 ? 8 : n; }
int rbx_screens(void) { return s_screens; }
double rbx_fps(void) { return 60.0; }

// the driver's render with the frontend's frame on offer (rbx_video.out), then the conversion if it did not write it
static void out_offer(void *fb, int pitch)
{
	rbx_video.out = fb;
	rbx_video.out_pitch = pitch;
	rbx_video.out_bpp = s_cfg.bytes_per_pixel;
	rbx_video.out_color = s_cfg.color ? s_cfg.color : default_color;
	rbx_video.out_done = 0;
}

static void render_with_out(void *fb, int pitch)
{
	out_offer(fb, pitch);
	if (s_drv && s_drv->render)
		drv_render();
	rbx_video.out = NULL;
	if (fb && !rbx_video.out_done)
		video_out(fb, pitch);
}

// ---- render thread ----
static volatile int s_rt_on, s_rt_stop;
static volatile unsigned s_rt_posted, s_rt_done;   // frames captured / drawn

static volatile int s_wait_site;   // (the emulation thread's mostly: profiling only)
int rbx_wait_site(void) { return s_wait_site; }

static void wait_site(int site)   // (the emulation thread only)
{
	s_wait_site = site;
	const unsigned pa = rbx_prof_enter(RBX_PA_WAIT);
	if (s_cfg.wait_hook)
		s_cfg.wait_hook();
	rbx_prof_leave(pa);
	s_wait_site = 0;
}

static void wait_some(void)   // (the workers' waits: the site left as it is)
{
	if (s_cfg.wait_hook)
		s_cfg.wait_hook();
}

// (profiling: the emulation thread's time drawing for the render thread instead of waiting for it, rbx_emu_help_us;
// it counts as busy time in the frontend's perf slots, not as a wait)
volatile uint32_t rbx_emu_help_us;
static int emu_help(void)
{
	if (!s_drv || !s_drv->render_help)
		return 0;
	const uint64_t t0 = rbx_clock_us();
	const int r = s_drv->render_help(1);
	if (r)
		rbx_emu_help_us += (uint32_t)(rbx_clock_us() - t0);
	return r;
}

void rbx_video_wait_idle(void)
{
	if (!s_rt_on)
		return;
	while (__atomic_load_n(&s_rt_done, __ATOMIC_ACQUIRE) != __atomic_load_n(&s_rt_posted, __ATOMIC_ACQUIRE) &&
	       !__atomic_load_n(&s_rt_stop, __ATOMIC_ACQUIRE))
		if (!emu_help())   // (help the render thread instead of waiting)
			wait_site(1);
}

// A driver with two frame snapshots (rbx_video_set_depth(2)) lets the emulation run one frame ahead of the render
// thread: the snapshot of frame N + 1 is taken while frame N is still being drawn. Its vblank waits for a free
// snapshot (rbx_video_wait_slot), takes it into slot rbx_video_post_seq() & 1 and posts it; render draws slot
// rbx_video_render_seq() & 1. Both counts start at 0 together (rbx_set_render_thread), and without the render thread
// both stay 0 (the frame is drawn in rbx_video_frame_done): the frames drawn are the same.
static int s_rt_depth = 1;
void rbx_video_set_depth(int depth) { s_rt_depth = depth >= 2 ? 2 : 1; }
int rbx_video_depth(void) { return s_rt_depth; }
int rbx_video_threaded(void) { return s_rt_on; }   // (the frames drawn by the render thread: set only while idle)
unsigned rbx_video_post_seq(void) { return s_rt_on ? __atomic_load_n(&s_rt_posted, __ATOMIC_ACQUIRE) : 0; }
unsigned rbx_video_render_seq(void) { return s_rt_on ? __atomic_load_n(&s_rt_done, __ATOMIC_ACQUIRE) : 0; }

void rbx_video_wait_slot(void)
{
	if (!s_rt_on)
		return;
	while (__atomic_load_n(&s_rt_posted, __ATOMIC_ACQUIRE) - __atomic_load_n(&s_rt_done, __ATOMIC_ACQUIRE) >= (unsigned)s_rt_depth &&
	       !__atomic_load_n(&s_rt_stop, __ATOMIC_ACQUIRE))
		if (!emu_help())   // (help the render thread instead of waiting)
			wait_site(1);
}

// frame skip: asked by the frontend for the next frame, in force while a frame of a driver that allows it runs
static int s_skip_req, s_skipping, s_drawn = 1;
void rbx_set_skip_draw(int skip) { s_skip_req = skip; }
int rbx_frame_drawn(void) { return s_drawn; }
int rbx_video_skipping(void) { return s_skipping; }

void rbx_video_frame_done(void)
{
	if (s_skipping)
		return;
	if (s_rt_on)
		__atomic_add_fetch(&s_rt_posted, 1, __ATOMIC_RELEASE);
	else if (s_drv && s_drv->render) {   // (here on the emulation thread)
		const unsigned pa = rbx_prof_enter(RBX_PA_VIDEO_OUT);
		drv_render();
		rbx_prof_leave(pa);
	}
}

void rbx_set_render_thread(int on)
{
	if (on == s_rt_on)
		return;
	rbx_video_wait_idle();
	s_rt_posted = s_rt_done = 0;
	s_rt_stop = 0;
	s_rt_on = on;
}

// a frontend thread on a spare core draws part of the frame being drawn (0 = nothing to do now)
static volatile int s_aux_idle_help;   // (rbx_aux_set_idle_help: then no frontend helper thread)
int rbx_render_can_help(void) { return s_drv && s_drv->render_help && !s_aux_idle_help; }

int rbx_render_help_one(int helper)
{
	return s_rt_on && s_drv && s_drv->render_help ? s_drv->render_help(helper | 0x100) : 0;
}

int rbx_render_help(void)
{
	return s_rt_on && s_drv && s_drv->render_help ? s_drv->render_help(2) : 0;
}

int rbx_render_frame(void *fb, int pitch)
{
	for (;;) {
		if (__atomic_load_n(&s_rt_stop, __ATOMIC_ACQUIRE))
			return 0;
		if (__atomic_load_n(&s_rt_posted, __ATOMIC_ACQUIRE) != __atomic_load_n(&s_rt_done, __ATOMIC_ACQUIRE))
			break;
		wait_some();
	}
	render_with_out(fb, pitch);
	__atomic_add_fetch(&s_rt_done, 1, __ATOMIC_RELEASE);
	return 1;
}

void rbx_render_stop(void)
{
	__atomic_store_n(&s_rt_stop, 1, __ATOMIC_RELEASE);
}

// ---- worker threads (a driver's deferred jobs: rbx_aux_* on the first, rbx_aux2_* on the second, rbx_aux3_*) ----
typedef struct {
	void (*volatile job)(void);
	volatile int on, stop;
	volatile unsigned posted, done;   // requests / requests served
	volatile int busy;                // the job running (on the worker, or on a waiting thread that took it: aux_sync)
	volatile int spin_us;             // after a job, look for the next one this long before sleeping (rbx_aux_set_spin)
} aux_worker;
static aux_worker s_aux[3];
uint64_t rbx_aux_sync_us[3];   // (profiling: the time waited in each worker's sync, spins and sleeps)
uint32_t rbx_aux_sync_ran[3];  // (profiling: jobs the waiting thread ran itself, the worker not on them yet)

// the job once, by whoever holds busy: the requests seen before it ran are then served (0: someone else is running it)
static int aux_claim_run(aux_worker *w)
{
	int free = 0;
	if (!__atomic_compare_exchange_n(&w->busy, &free, 1, 0, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
		return 0;
	const unsigned posted = __atomic_load_n(&w->posted, __ATOMIC_ACQUIRE);
	// nothing asked since the last run (a waiting thread ran it first): no run, the driver may be moving the job's
	// state now (pgm: the Z80 time rebased at the frame end)
	if (posted == __atomic_load_n(&w->done, __ATOMIC_ACQUIRE)) {
		__atomic_store_n(&w->busy, 0, __ATOMIC_RELEASE);
		return 1;
	}
	void (*job)(void) = w->job;
	if (job)
		job();
	__atomic_store_n(&w->done, posted, __ATOMIC_RELEASE);
	__atomic_store_n(&w->busy, 0, __ATOMIC_RELEASE);
	return 1;
}

static void aux_kick(aux_worker *w)
{
	if (w->on)
		__atomic_add_fetch(&w->posted, 1, __ATOMIC_RELEASE);
	else if (w->job)
		w->job();   // (no worker: the work is done here)
}

static void aux_sync(aux_worker *w)
{
	void (*job)(void) = w->job;
	if (!job)
		return;
	if (!w->on) {
		job();
		return;
	}
	const unsigned want = __atomic_add_fetch(&w->posted, 1, __ATOMIC_RELEASE);
	if ((int)(__atomic_load_n(&w->done, __ATOMIC_ACQUIRE) - want) >= 0)
		return;
	const uint64_t t0 = rbx_clock_us();
	for (int spin = 0; (int)(__atomic_load_n(&w->done, __ATOMIC_ACQUIRE) - want) < 0; spin++) {
		if (__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) {   // (the worker is gone: do the work here)
			job();
			return;
		}
		// the worker not on it (asleep, or not woken yet): the job here at once. A thread waiting on the ESP for each
		// of its register reads lost ~0.8 ms a read to the worker's waking (kirameki: 25 reads a frame, 30 ms frames)
		if (aux_claim_run(w)) {
			rbx_aux_sync_ran[w - s_aux]++;
			continue;
		}
		if (spin >= 4000)   // (a short wait spins: a sleep is ~100 us on the Vita)
			wait_site(2 + (int)(w - s_aux));
	}
	rbx_aux_sync_us[w - s_aux] += rbx_clock_us() - t0;
}

static void aux_set_thread(aux_worker *w, int on)
{
	if (on == w->on)
		return;
	aux_sync(w);
	w->posted = w->done = 0;
	w->stop = 0;
	w->on = on;
}

// the first worker, idle, draws bands of the frame (render_help(helper | 0x100)): konamigx, whose emulation thread is
// busy and whose CPU3 runs the DASP
void rbx_aux_set_idle_help(int helper) { __atomic_store_n(&s_aux_idle_help, helper, __ATOMIC_RELEASE); }

static int aux_run(aux_worker *w)
{
	for (;;) {
		if (__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE))
			return 0;
		if (__atomic_load_n(&w->posted, __ATOMIC_ACQUIRE) != __atomic_load_n(&w->done, __ATOMIC_ACQUIRE))
			break;
		const int help = __atomic_load_n(&s_aux_idle_help, __ATOMIC_ACQUIRE);
		if (help && w == &s_aux[0] && s_rt_on && s_drv && s_drv->render_help && s_drv->render_help(help | 0x100))
			continue;
		if (w->spin_us) {   // (jobs a scanline apart: a sleep would make the next one wait ~100 us)
			const uint64_t t0 = rbx_clock_us();
			int got = 0;
			for (int k = 0; !got; k++) {
				got = __atomic_load_n(&w->posted, __ATOMIC_ACQUIRE) != __atomic_load_n(&w->done, __ATOMIC_ACQUIRE) ||
				      __atomic_load_n(&w->stop, __ATOMIC_ACQUIRE);
				if ((k & 63) == 63 && rbx_clock_us() - t0 > (uint64_t)w->spin_us)
					break;
			}
			if (got)
				continue;
		}
		wait_some();
	}
	if (!aux_claim_run(w) && !w->spin_us)   // (a waiting thread has it: look again; spinning, at once)
		wait_some();
	return 1;
}

void rbx_aux_kick(void) { aux_kick(&s_aux[0]); }
void rbx_aux_sync(void) { aux_sync(&s_aux[0]); }
int rbx_aux_has_job(void) { return s_aux[0].job != NULL; }
static int s_aux_by_render;
void rbx_aux_set_job(void (*job)(void)) { aux_sync(&s_aux[0]); s_aux[0].job = job; if (!job) { s_aux_by_render = 0; s_aux[0].spin_us = 0; } }
void rbx_aux_set_by_render(int on) { s_aux_by_render = on; }
static int s_help_cpu1;
void rbx_render_set_help_cpu1(int on) { s_help_cpu1 = on; }
int rbx_render_help_cpu1(void) { return s_help_cpu1; }
static int s_render_by_emu;
void rbx_render_set_by_emu(int on) { s_render_by_emu = on; }
int rbx_render_by_emu(void) { return s_render_by_emu; }
int rbx_aux_by_render(void) { return s_aux_by_render; }
void rbx_aux_set_spin(int us) { s_aux[0].spin_us = us; }
void rbx_set_aux_thread(int on) { aux_set_thread(&s_aux[0], on); }
int rbx_aux_run(void) { return aux_run(&s_aux[0]); }
void rbx_aux_stop(void) { __atomic_store_n(&s_aux[0].stop, 1, __ATOMIC_RELEASE); }

void rbx_aux2_kick(void) { aux_kick(&s_aux[1]); }
void rbx_aux2_sync(void) { aux_sync(&s_aux[1]); }
int rbx_aux2_has_job(void) { return s_aux[1].job != NULL; }
static int s_aux2_alone;
void rbx_aux2_set_job(void (*job)(void)) { aux_sync(&s_aux[1]); s_aux[1].job = job; if (!job) { s_aux2_alone = 0; s_aux[1].spin_us = 0; } }
void rbx_aux2_set_spin(int us) { s_aux[1].spin_us = us; }
int rbx_aux2_threaded(void) { return s_aux[1].on && !__atomic_load_n(&s_aux[1].stop, __ATOMIC_ACQUIRE); }
void rbx_aux2_wait_until(int (*ready)(void))
{
	aux_worker *w = &s_aux[1];
	if (!w->job || ready())
		return;
	if (!w->on) {
		aux_sync(w);
		return;
	}
	const uint64_t t0 = rbx_clock_us();
	for (int spin = 0; !ready(); spin++) {
		if (__atomic_load_n(&w->stop, __ATOMIC_ACQUIRE)) {   // (the worker is gone: the rest here)
			aux_sync(w);
			break;
		}
		// (the worker not on the queue for a long while (asleep, starved): the job here, all of it, as aux_sync)
		if (spin >= 4000 && (spin & 15) == 0 && rbx_clock_us() - t0 > 4000 && aux_claim_run(w)) {
			rbx_aux_sync_ran[1]++;
			continue;
		}
		if (spin >= 4000)
			wait_site(3);
	}
	rbx_aux_sync_us[1] += rbx_clock_us() - t0;
}
void rbx_aux2_set_alone(int on) { s_aux2_alone = on; }
int rbx_aux2_alone(void) { return s_aux2_alone; }
void rbx_set_aux2_thread(int on) { aux_set_thread(&s_aux[1], on); }
int rbx_aux2_run(void) { return aux_run(&s_aux[1]); }
void rbx_aux2_stop(void) { __atomic_store_n(&s_aux[1].stop, 1, __ATOMIC_RELEASE); }

static void (*volatile s_aux3_wake)(void);
void rbx_aux3_kick(void)
{
	aux_kick(&s_aux[2]);
	void (*wake)(void) = s_aux3_wake;
	if (s_aux[2].on && wake)
		wake();
}
void rbx_set_aux3_wake(void (*wake)(void)) { s_aux3_wake = wake; }
void rbx_aux3_nudge(void)
{
	if (s_aux[2].on)
		rbx_aux3_kick();
}
int rbx_aux3_try(void)
{
	aux_worker *w = &s_aux[2];
	if (__atomic_load_n(&w->posted, __ATOMIC_ACQUIRE) == __atomic_load_n(&w->done, __ATOMIC_ACQUIRE))
		return 0;
	return aux_claim_run(w);
}
void rbx_aux3_sync(void) { aux_sync(&s_aux[2]); }
int rbx_aux3_has_job(void) { return s_aux[2].job != NULL; }
static int s_aux3_alone;
void rbx_aux3_set_job(void (*job)(void)) { aux_sync(&s_aux[2]); s_aux[2].job = job; if (!job) s_aux3_alone = 0; }
void rbx_aux3_set_alone(int on) { s_aux3_alone = on; }
int rbx_aux3_alone(void) { return s_aux3_alone; }
void rbx_aux_wait_for(int w) { wait_site(2 + (w & 3)); }
void rbx_worker_wait(void) { wait_some(); }
void rbx_set_aux3_thread(int on) { aux_set_thread(&s_aux[2], on); }
int rbx_aux3_run(void) { return aux_run(&s_aux[2]); }
void rbx_aux3_stop(void) { __atomic_store_n(&s_aux[2].stop, 1, __ATOMIC_RELEASE); }
void rbx_wait(void) { wait_site(5); }

// ---- audio ----
rbx_audio_t rbx_audio;
static uint32_t s_rs_pos;      // 16.16 position into the current frame's input
static uint32_t s_auto_frames;          // (frames and samples the driver gave since rbx_audio_setup: its frame rate when it
static uint64_t s_auto_samples;         // sets none, see audio_out)
static int16_t s_rs_prev, s_rs_prev_r;  // last input samples of the previous frame
// Resampler for boards whose sample rate differs from the output rate: a 16-tap windowed sinc (Lanczos) with its
// cutoff at 0.92 of the lower rate's Nyquist frequency. The taps are Q15 integers so the PC and the Vita produce the
// same samples. Plain linear interpolation left images above the board's Nyquist frequency, which made ddp3's 33 kHz
// voice sound dull (issue #42).
#define RS_TAPS 16
#define RS_HALF (RS_TAPS / 2)
#define RS_PHASES 512
static int16_t *s_rs_coef;               // [RS_PHASES + 1][RS_TAPS]
static int16_t *s_rs_work, *s_rs_work_r; // the last RS_TAPS - 1 samples, then this frame's
static int s_rs_cap;
static uint32_t s_rs_coef_rate, s_rs_coef_out;
static void rs_free(void)
{
	free(s_rs_coef);
	free(s_rs_work);
	free(s_rs_work_r);
	s_rs_coef = s_rs_work = s_rs_work_r = NULL;
	s_rs_cap = 0;
	s_rs_coef_rate = s_rs_coef_out = 0;
}
static double rs_sinc(double x) { return fabs(x) < 1e-9 ? 1.0 : sin(M_PI * x) / (M_PI * x); }
// Builds the taps for this input and output rate and allocates empty history buffers. Returns 0 when out of memory;
// the caller then falls back to linear interpolation.
static int rs_make(uint32_t rate, uint32_t out)
{
	if (s_rs_coef && s_rs_coef_rate == rate && s_rs_coef_out == out && s_rs_cap >= rbx_audio.cap)
		return 1;
	rs_free();
	s_rs_coef = (int16_t *)malloc(sizeof(int16_t) * (RS_PHASES + 1) * RS_TAPS);
	s_rs_cap = rbx_audio.cap;
	s_rs_work = (int16_t *)calloc((size_t)s_rs_cap + RS_TAPS, 2);
	s_rs_work_r = (int16_t *)calloc((size_t)s_rs_cap + RS_TAPS, 2);
	if (!s_rs_coef || !s_rs_work || !s_rs_work_r) {
		rs_free();
		return 0;
	}
	const double fc = 0.92 * (out < rate ? (double)out / rate : 1.0);
	for (int p = 0; p <= RS_PHASES; p++) {
		// output at fraction f between taps HALF - 1 and HALF
		const double f = (double)p / RS_PHASES;
		double w[RS_TAPS], sum = 0;
		for (int j = 0; j < RS_TAPS; j++) {
			const double u = (double)(j - (RS_HALF - 1)) - f;
			w[j] = fabs(u) < RS_HALF ? fc * rs_sinc(fc * u) * rs_sinc(u / RS_HALF) : 0.0;
			sum += w[j];
		}
		int tot = 0, big = RS_HALF - 1;
		for (int j = 0; j < RS_TAPS; j++) {
			const int c = (int)floor(w[j] / sum * 32768.0 + 0.5);
			s_rs_coef[p * RS_TAPS + j] = (int16_t)(c > 32767 ? 32767 : c < -32768 ? -32768 : c);
			tot += s_rs_coef[p * RS_TAPS + j];
			if (w[j] > w[big])
				big = j;
		}
		s_rs_coef[p * RS_TAPS + big] = (int16_t)(s_rs_coef[p * RS_TAPS + big] + (32768 - tot));   // DC gain of 1
	}
	s_rs_coef_rate = rate;
	s_rs_coef_out = out;
	return 1;
}
static inline int16_t rs_tap(const int16_t *x, const int16_t *c)
{
	int32_t sum = 16384;
	for (int j = 0; j < RS_TAPS; j++)
		sum += (int32_t)x[j] * c[j];
	sum >>= 15;
	return (int16_t)(sum > 32767 ? 32767 : sum < -32768 ? -32768 : sum);
}
static uint32_t s_frame_mhz = 60000;    // the board's frame rate as audio_out last used it (rbx_frame_mhz)
static int s_native_pace;               // (ADR-211) the frontend runs the board's frames at their own rate

uint32_t rbx_frame_mhz(void) { return s_frame_mhz; }
void rbx_set_native_pace(int on) { s_native_pace = on; }
static FILE *s_adump;
void rbx_audio_dump(void *f) { s_adump = (FILE *)f; }

int rbx_audio_setup(uint32_t rate)
{
	free(rbx_audio.buf);
	free(rbx_audio.buf_r);
	rbx_audio.buf_r = NULL;
	rbx_audio.stereo = 0;
	rbx_audio.rate = rate;
	// (room for several frames: a board whose sound comes from a worker a frame or two late, F3's ESP, puts out up to
	// three frames' samples in one; a cap of 1.3 frames dropped the rest, the sound short by up to 0.4%: underruns)
	rbx_audio.cap = (int)(rate / 10) + 64;
	rbx_audio.buf = (int16_t *)calloc(rbx_audio.cap, 2);
	rbx_audio.count = 0;
	s_rs_pos = 0;
	s_rs_prev = 0;
	rs_free();   // rebuilt for the new rate on the next frame
	s_auto_frames = 0;
	s_auto_samples = 0;
	return rbx_audio.buf ? 0 : -1;
}

int rbx_audio_setup_stereo(uint32_t rate)
{
	if (rbx_audio_setup(rate))
		return -1;
	rbx_audio.buf_r = (int16_t *)calloc(rbx_audio.cap, 2);
	rbx_audio.stereo = 1;
	s_rs_prev_r = 0;
	return rbx_audio.buf_r ? 0 : -1;
}

// (the output volume is the frontend's: the Vita frontend doubles it twice with a soft limit, ADR-009)
static inline int16_t out_gain(int v)
{
	return (int16_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v);
}

static int audio_out(int16_t *out, int max)
{
	if (!rbx_audio.rate || !s_cfg.sample_rate) {
		rbx_audio.count = 0;
		return 0;
	}
	// linear interpolation; position 0 is the previous frame's last sample
	// a frame of the board (1 / its frame rate) is played in a 60 Hz frame, as its picture: otherwise a board slower
	// than 60 Hz (F3 58.94 Hz) makes more sound than the output takes and the frontend's buffer fills up
	// A board that does not say its frame rate (rbx_audio.frame_mhz): the rate its own samples show, so a board of
	// 59.18 Hz makes no more sound than the output takes (338 sets, Konami's and Taito's: the buffer overflowed, samples
	// dropped) and one of 60.61 Hz no less (underruns). Within 0.3 % of 60 Hz it is 60 Hz.
	uint32_t fmhz = rbx_audio.frame_mhz;
	s_auto_frames++;
	s_auto_samples += (uint32_t)(rbx_audio.count > 0 ? rbx_audio.count : 0);
	if (!fmhz) {
		fmhz = 60000;
		if (s_auto_frames >= 60 && s_auto_samples) {
			const uint64_t est = (uint64_t)rbx_audio.rate * 1000u * s_auto_frames / s_auto_samples;
			if (est >= 40000 && est <= 80000 && (est < 59820 || est > 60180))
				fmhz = (uint32_t)est;
		}
	}
	s_frame_mhz = fmhz;
	// (ADR-211) frames run at the board's own rate: its sound at its own speed
	const uint32_t play_mhz = s_native_pace ? fmhz : 60000;
	uint32_t step = (uint32_t)(((uint64_t)rbx_audio.rate << 16) * play_mhz / ((uint64_t)s_cfg.sample_rate * fmhz));
	int n = 0;
	int cnt = rbx_audio.count;
	if (s_adump && cnt > 0)
		fwrite(rbx_audio.buf, 2, (size_t)cnt, s_adump);
	if (rbx_audio.rate != s_cfg.sample_rate && !getenv("RBX_RS_LINEAR") && rs_make(rbx_audio.rate, s_cfg.sample_rate)) {
		// The work buffer holds the last RS_TAPS - 1 samples of earlier frames, then this frame's samples. Output
		// position i + f reads work[i .. i + 15], so it lags the linear path below by 7 samples.
		if (cnt > s_rs_cap)
			cnt = s_rs_cap;
		memcpy(s_rs_work + RS_TAPS - 1, rbx_audio.buf, sizeof(int16_t) * (size_t)(cnt > 0 ? cnt : 0));
		if (rbx_audio.stereo)
			memcpy(s_rs_work_r + RS_TAPS - 1, rbx_audio.buf_r, sizeof(int16_t) * (size_t)(cnt > 0 ? cnt : 0));
		while (n < max) {
			const uint32_t i = s_rs_pos >> 16;
			if ((int)i >= cnt)
				break;
			const int16_t *c = s_rs_coef + (((s_rs_pos & 0xffff) * RS_PHASES + 0x8000) >> 16) * RS_TAPS;
			out[2 * n] = out[2 * n + 1] = out_gain(rs_tap(s_rs_work + i, c));
			if (rbx_audio.stereo)
				out[2 * n + 1] = out_gain(rs_tap(s_rs_work_r + i, c));
			n++;
			s_rs_pos += step;
		}
		if (cnt > 0) {
			memmove(s_rs_work, s_rs_work + cnt, sizeof(int16_t) * (RS_TAPS - 1));
			if (rbx_audio.stereo)
				memmove(s_rs_work_r, s_rs_work_r + cnt, sizeof(int16_t) * (RS_TAPS - 1));
			s_rs_prev = rbx_audio.buf[cnt - 1];
			if (rbx_audio.stereo)
				s_rs_prev_r = rbx_audio.buf_r[cnt - 1];
			s_rs_pos -= (uint32_t)cnt << 16;
			if ((int32_t)s_rs_pos < 0)
				s_rs_pos = 0;
		}
		rbx_audio.count = 0;
		return n;
	}
	while (n < max) {
		uint32_t i = s_rs_pos >> 16;
		if ((int)i >= cnt)
			break;
		int a = i ? rbx_audio.buf[i - 1] : s_rs_prev;
		int b = rbx_audio.buf[i];
		int f = (int)(s_rs_pos & 0xffff);
		int v = a + (((b - a) * f) >> 16);
		out[2 * n] = out[2 * n + 1] = out_gain(v);
		if (rbx_audio.stereo) {
			int ar = i ? rbx_audio.buf_r[i - 1] : s_rs_prev_r;
			int br = rbx_audio.buf_r[i];
			out[2 * n + 1] = out_gain(ar + (((br - ar) * f) >> 16));
		}
		n++;
		s_rs_pos += step;
	}
	if (cnt) {
		s_rs_prev = rbx_audio.buf[cnt - 1];
		if (rbx_audio.stereo)
			s_rs_prev_r = rbx_audio.buf_r[cnt - 1];
		s_rs_pos -= (uint32_t)cnt << 16;
		if ((int32_t)s_rs_pos < 0)
			s_rs_pos = 0;
	}
	rbx_audio.count = 0;
	return n;
}

// ---- init / exit / frame ----
// (ADR-200) the driver's largest buffers, made before the ROM regions (rbx_driver.early)
static void *s_early[RBX_EARLY_MAX];
static size_t s_early_n[RBX_EARLY_MAX];
static uint8_t s_early_big[RBX_EARLY_MAX];   // (1: a memory block beyond the heap, rbx_config.big_alloc)
void *rbx_early(int i, size_t *size)
{
	if (i < 0 || i >= RBX_EARLY_MAX)
		return NULL;
	if (size)
		*size = s_early_n[i];
	return s_early[i];
}
static void early_free(void)
{
	for (int i = 0; i < RBX_EARLY_MAX; i++) {
		if (s_early_big[i] && s_cfg.big_free)
			s_cfg.big_free(s_early[i]);
		else
			free(s_early[i]);
		s_early_big[i] = 0;
		s_early[i] = NULL;
		s_early_n[i] = 0;
	}
}
static int early_make(const rbx_game *g, const rbx_driver *drv)
{
	if (!drv->early || getenv("RBX_EARLY_OFF"))   // (RBX_EARLY_OFF=1: the driver makes them itself, measurements)
		return 0;
	size_t sz[RBX_EARLY_MAX] = { 0 };
	int n = drv->early(g, sz);
	if (n > RBX_EARLY_MAX)
		n = RBX_EARLY_MAX;
	for (int i = 0; i < n; i++) {
		if (!sz[i])
			continue;
		s_early[i] = calloc(1, sz[i]);
		if (!s_early[i] && s_cfg.big_alloc && (s_early[i] = s_cfg.big_alloc(sz[i], 0)) != NULL) {
			// (12-05: the heap without a hole that large after other games' buffers, dfkbl's 64 MB VRAM after
			// espgal2: a memory block beyond the heap, the main memory's, zeroed as calloc's)
			memset(s_early[i], 0, sz[i]);
			s_early_big[i] = 1;
			rbx_log("core: block %d of %u KB beyond the heap", i, (unsigned)(sz[i] >> 10));
		}
		if (!s_early[i]) {
			rbx_fail("%s: out of memory (a block of %u KB)", g->set, (unsigned)(sz[i] >> 10));
			early_free();
			return -1;
		}
		s_early_n[i] = sz[i];
	}
	return 0;
}

static void release(void)
{
	free(s_bios_loads);
	s_bios_loads = NULL;
	free_regions();
	early_free();
	free(rbx_video.bitmap);
	free(rbx_video.palette);
	free(s_lut);
	s_lut = NULL;
	s_lut_conv = NULL;
	memset(&rbx_video, 0, sizeof(rbx_video));
	free(rbx_audio.buf);
	free(rbx_audio.buf_r);
	memset(&rbx_audio, 0, sizeof(rbx_audio));
}

// ---- every game from a fresh core (user 11-23: "always as if just started") ----
// The link (tools/rbx_state.ld) gathers the core library's writable static data (.data, .bss) into two ranges. The
// first rbx_init copies them; every later rbx_init puts that copy back first, so no static state of the last game (a
// driver's, a chip's, a CPU core's) is left for the next: what a driver's init or exit forgets cannot leak into the
// next game. (Heap memory a driver did not free stays lost; the frontend logs the heap after each game.)
// Without the link script the symbols are missing (weak: NULL) and nothing is copied.
extern char __rbx_data_start[] __attribute__((weak)), __rbx_data_end[] __attribute__((weak));
extern char __rbx_bss_start[] __attribute__((weak)), __rbx_bss_end[] __attribute__((weak));
// The copy: .data whole, then of .bss (mostly zero) only its chunks that are not zero, each as {offset, bytes}
#define FRESH_CHUNK 1024
static unsigned char *s_fresh;   // (itself in the copied range: the copy holds this same pointer)
static size_t s_fresh_size;

static int chunk_zero(const unsigned char *p, size_t n)
{
	for (size_t i = 0; i < n; i++)
		if (p[i])
			return 0;
	return 1;
}

static void fresh_core(void)
{
	if (!__rbx_data_start || !__rbx_bss_start)
		return;
	const size_t nd = (size_t)(__rbx_data_end - __rbx_data_start), nb = (size_t)(__rbx_bss_end - __rbx_bss_start);
	if (!s_fresh) {   // (the first game: the state the app started with)
		size_t nz = 0;
		for (size_t o = 0; o < nb; o += FRESH_CHUNK)
			nz += !chunk_zero((const unsigned char *)__rbx_bss_start + o, nb - o < FRESH_CHUNK ? nb - o : FRESH_CHUNK);
		const size_t size = nd + nz * (sizeof(uint32_t) + FRESH_CHUNK) + sizeof(uint32_t);
		unsigned char *b = (unsigned char *)malloc(size);
		if (!b)
			return;
		memcpy(b, __rbx_data_start, nd);
		unsigned char *w = b + nd;
		for (size_t o = 0; o < nb; o += FRESH_CHUNK) {
			const size_t n = nb - o < FRESH_CHUNK ? nb - o : FRESH_CHUNK;
			if (chunk_zero((const unsigned char *)__rbx_bss_start + o, n))
				continue;
			const uint32_t off = (uint32_t)o;
			memcpy(w, &off, sizeof(off));
			memcpy(w + sizeof(off), __rbx_bss_start + o, n);
			w += sizeof(off) + FRESH_CHUNK;
		}
		const uint32_t end = 0xffffffffu;
		memcpy(w, &end, sizeof(end));
		s_fresh = b;   // (after the copy: set before, their chunk was counted zero and then copied)
		s_fresh_size = size;
		return;
	}
	unsigned char *const b = s_fresh;
	const size_t size = s_fresh_size;
	memcpy(__rbx_data_start, b, nd);
	memset(__rbx_bss_start, 0, nb);
	for (const unsigned char *r = b + nd;; r += sizeof(uint32_t) + FRESH_CHUNK) {
		uint32_t off;
		memcpy(&off, r, sizeof(off));
		if (off == 0xffffffffu)
			break;
		memcpy(__rbx_bss_start + off, r + sizeof(off), nb - off < FRESH_CHUNK ? nb - off : FRESH_CHUNK);
	}
	// (the compiler takes the copies for writes to other objects than s_fresh: without this it kept s_fresh in a
	// register and dropped the stores below, s_fresh was 0 after the second game)
	__asm__ __volatile__("" ::: "memory");
	s_fresh = b;   // (themselves in the ranges: their values at the copy were not yet set)
	s_fresh_size = size;
}

// the copy's bytes, the ranges' bytes
size_t rbx_fresh_size(void) { return s_fresh_size; }
size_t rbx_fresh_range(void)
{
	return __rbx_data_start && __rbx_bss_start ? (size_t)(__rbx_data_end - __rbx_data_start) + (size_t)(__rbx_bss_end - __rbx_bss_start) : 0;
}

int rbx_init(const rbx_config *cfg)
{
	s_rstick_dial = 0;
	fresh_core();
	rbx_bios_set(cfg->neogeo_bios);   // (after fresh_core: the choice is the frontend's, not the first game's)
	rbx_cheat_cpu_reset();   // (the CPUs the driver sets up offer their spaces again: the first is the main one)
	s_cfg = *cfg;
	s_archive_dir[0] = 0;
	if (cfg->rom_archive) {
		const char *sep = strrchr(cfg->rom_archive, '/');
		if (!sep)
			sep = strchr(cfg->rom_archive, ':');
		if (sep && (size_t)(sep - cfg->rom_archive) + 1 < sizeof(s_archive_dir)) {
			const size_t n = (size_t)(sep - cfg->rom_archive) + 1;
			memcpy(s_archive_dir, cfg->rom_archive, n);
			s_archive_dir[n] = 0;
		}
	}
	rbx_zip_set_cache_dir(s_cfg.cache_dir);   // (.7z sets extracted there)
	for (unsigned i = RBX_PA_CPU; i < RBX_PROF_IDS; i++)   // (the last game's CPU and driver names gone)
		s_prof_names[i] = NULL;
	if (s_cfg.bytes_per_pixel != 2)
		s_cfg.bytes_per_pixel = 4;
	s_error[0] = 0;
	int idx = rbx_game_find(cfg->set);
	if (idx < 0) {
		rbx_fail("unknown set %s", cfg->set);
		return -1;
	}
	const rbx_driver *drv;
	const rbx_game *g = game_at(idx, &drv);
	s_game = g;
	s_user_zip = user_of(idx) >= 0 ? s_user[user_of(idx)].set : NULL;
	const uint64_t tl0 = rbx_clock_us();
	if (early_make(g, drv) || load_roms(g, drv)) {
		release();
		s_game = NULL;
		return -1;
	}
	s_nports = 0;
	while (g->ports[s_nports].tag && s_nports < MAX_PORTS)
		s_nports++;
	memset(s_custom_mask, 0, sizeof(s_custom_mask));
	memset(s_custom_inv, 0, sizeof(s_custom_inv));
	for (int p = 0; p < s_nports; p++)
		for (int i = g->ports[p].first; i < g->ports[p].first + g->ports[p].count; i++)
			if (g->fields[i].type == RBX_IPT_CUSTOM)
				s_custom_inv[p] |= g->fields[i].def & g->fields[i].mask;
	memset(s_impulse, 0, sizeof(s_impulse));
	memset(s_prev_on, 0, sizeof(s_prev_on));
	memset(s_in_player, 0, sizeof(s_in_player));
	memset(s_in_set, 0, sizeof(s_in_set));
	s_in_sys = 0;
	gen_init(g);
	analog_init(g);
	start_init(idx, g);
	dips_init();
	update_ports();
	const uint64_t tl1 = rbx_clock_us();
	s_rt_depth = 1;
	s_screens = 1;   // (a multi-screen board's init sets its own)
	if (!drv->init) {   // (a board without its init (scumimon, bkungfu): an error, not a crash)
		rbx_fail("%s: board not emulated", g->set);
		release();
		s_game = NULL;
		return -1;
	}
	const int drv_rc = drv->init(g);
	rbx_log("load: roms %u ms, driver init %u ms", (unsigned)((tl1 - tl0) / 1000), (unsigned)((rbx_clock_us() - tl1) / 1000));
	if (drv_rc) {
		if (!s_error[0])
			rbx_fail("%s: board init failed", g->set);
		release();
		s_game = NULL;
		return -1;
	}
	s_drv = drv;
	s_game_index = idx;
	if (s_cfg.progress)
		s_cfg.progress(1000, s_cfg.progress_user);
	return 0;
}

void rbx_exit(void)
{
	rbx_render_stop();
	s_rt_on = 0;
	rbx_cheat_clear();
	if (s_drv)
		s_drv->exit();
	s_drv = NULL;
	s_help_cpu1 = 0;
	s_render_by_emu = 0;
	release();
	s_game = NULL;
	s_game_index = -1;
}

int rbx_running_game(void) { return s_game_index; }

static void (*s_pause_hook)(void);
void rbx_set_pause_hook(void (*fn)(void)) { s_pause_hook = fn; }
void rbx_paused(void)
{
	void (*fn)(void) = s_pause_hook;
	if (s_drv && fn)
		fn();
}

void rbx_reset(void)
{
	rbx_video_wait_idle();
	if (s_drv)
		s_drv->reset();
}

int rbx_run_frame(void *fb, int pitch, int16_t *audio, int max_samples)
{
	if (!s_drv)
		return 0;
	const unsigned pa = rbx_prof_enter(RBX_PA_INPUT);   // (the frontend's mark put back at the end)
	tms57002_jit_install();   // (a DSP program compiled by the sound thread into place, see tms57002_jit.inc)
	gen_frame();
	update_ports();
	s_skipping = s_skip_req == 2 || (s_skip_req && s_drv->skip_ok);   // (2: any driver, testing)
	s_drawn = !s_skipping;
	const int direct = !s_rt_on && !s_skipping;   // (without the render thread the frame is drawn within run_frame: the fb on offer)
	if (direct)
		out_offer(fb, pitch);
	rbx_prof_set(RBX_PA_DRIVER);
	s_drv->run_frame();
	rbx_cheat_frame();
	s_skipping = 0;
	if (direct) {
		rbx_prof_set(RBX_PA_VIDEO_OUT);
		rbx_video.out = NULL;
		if (fb && !rbx_video.out_done)
			video_out(fb, pitch);
	}
	int n = 0;
	rbx_prof_set(RBX_PA_AUDIO_OUT);
	if (audio)
		n = audio_out(audio, max_samples);
	else
		rbx_audio.count = 0;
	rbx_prof_leave(pa);
	return n;
}

// ---- save states ----
typedef struct {
	uint8_t *buf; uint32_t size, pos; int load, err, check;   // check: headers compared only
	int (*sink)(void *user, const void *p, uint32_t n);      // save straight to a writer, no buffer (rbx_state_stream)
	void *user;
	int (*src)(void *user, void *p, uint32_t n);             // load (or check) from a reader (rbx_state_unstream)
	int (*skip)(void *user, uint32_t n);                     // check: the block's data passed over
	uint8_t *tmp;   // (streaming: a rbx_state_var block's bytes, freed at the walk's end)
} state_ctx;

int rbx_state_io(void *vctx, const char *tag, void *data, uint32_t size)
{
	state_ctx *c = (state_ctx *)vctx;
	uint8_t hdr[12] = { 0 };
	strncpy((char *)hdr, tag, 8);
	hdr[8] = (uint8_t)size; hdr[9] = (uint8_t)(size >> 8); hdr[10] = (uint8_t)(size >> 16); hdr[11] = (uint8_t)(size >> 24);
	if (c->src) {
		uint8_t got[12];
		if (c->src(c->user, got, 12)) {
			c->err = 1;
			return -1;
		}
		if (memcmp(got, hdr, 12)) {
			rbx_log("state: block %.8s size %u does not match the file's %.8s", tag, size, (const char *)got);
			c->err = 1;
			return -1;
		}
		if (c->load ? c->src(c->user, data, size) : c->skip(c->user, size)) {
			c->err = 1;
			return -1;
		}
		c->pos += 12 + size;
		return 0;
	}
	if (c->sink) {
		if (c->sink(c->user, hdr, 12) || c->sink(c->user, data, size)) {
			c->err = 1;
			return -1;
		}
		c->pos += 12 + size;
		return 0;
	}
	if (!c->buf) {           // size pass
		c->pos += 12 + size;
		return 0;
	}
	if (c->pos + 12 + size > c->size) {
		c->err = 1;
		return -1;
	}
	if (c->load || c->check) {
		if (memcmp(c->buf + c->pos, hdr, 12)) {
			rbx_log("state: block %.8s size %u does not match the file's %.8s %u", tag, size, (const char *)c->buf + c->pos,
			        (uint32_t)c->buf[c->pos + 8] | (uint32_t)c->buf[c->pos + 9] << 8 | (uint32_t)c->buf[c->pos + 10] << 16 |
			            (uint32_t)c->buf[c->pos + 11] << 24);
			c->err = 1;
			return -1;
		}
		if (c->load)
			memcpy(data, c->buf + c->pos + 12, size);
	} else {
		memcpy(c->buf + c->pos, hdr, 12);
		memcpy(c->buf + c->pos + 12, data, size);
	}
	c->pos += 12 + size;
	return 0;
}

int rbx_state_checking(void *vctx) { return ((state_ctx *)vctx)->check; }
int rbx_state_sizing(void *vctx)
{
	const state_ctx *c = (const state_ctx *)vctx;
	return !c->load && !c->check && !c->buf && !c->sink;
}
int rbx_state_streaming(void *vctx) { return ((state_ctx *)vctx)->sink != NULL; }

void *rbx_state_var(void *vctx, const char *tag, uint32_t *size, int load)
{
	state_ctx *c = (state_ctx *)vctx;
	uint8_t hdr[12] = { 0 };
	strncpy((char *)hdr, tag, 8);
	if (c->sink || c->src) {  // (streaming: the block through a buffer of its own size)
		free(c->tmp);
		c->tmp = NULL;
		if (c->src) {
			uint8_t got[12];
			if (c->src(c->user, got, 12) || memcmp(got, hdr, 8)) {
				rbx_log("state: block %.8s does not match the file's", tag);
				c->err = 1;
				return NULL;
			}
			const uint32_t n = (uint32_t)got[8] | (uint32_t)got[9] << 8 | (uint32_t)got[10] << 16 | (uint32_t)got[11] << 24;
			if (n > c->size - c->pos - 12) {
				c->err = 1;
				return NULL;
			}
			c->pos += 12 + n;
			if (!load)
				return c->skip(c->user, n) ? (c->err = 1, NULL) : NULL;
			if (!(c->tmp = (uint8_t *)malloc(n ? n : 1)) || c->src(c->user, c->tmp, n)) {
				c->err = 1;
				return NULL;
			}
			*size = n;
			return c->tmp;
		}
		c->err = 1;   // (saving: a block filled in place needs the buffer; the drivers write theirs with rbx_state_io)
		return NULL;
	}
	if (!load && !c->buf) {   // size pass
		c->pos += 12 + *size;
		return NULL;
	}
	if (c->pos + 12 > c->size) {
		c->err = 1;
		return NULL;
	}
	uint8_t *p = c->buf + c->pos;
	if (load || c->check) {
		const uint32_t n = (uint32_t)p[8] | (uint32_t)p[9] << 8 | (uint32_t)p[10] << 16 | (uint32_t)p[11] << 24;
		if (memcmp(p, hdr, 8) || n > c->size - c->pos - 12) {
			rbx_log("state: block %.8s does not match the file's %.8s", tag, (const char *)p);
			c->err = 1;
			return NULL;
		}
		c->pos += 12 + n;
		if (!load)
			return NULL;
		*size = n;
		return p + 12;
	}
	if (*size > c->size - c->pos - 12) {
		c->err = 1;
		return NULL;
	}
	memcpy(p, hdr, 8);
	p[8] = (uint8_t)*size; p[9] = (uint8_t)(*size >> 8); p[10] = (uint8_t)(*size >> 16); p[11] = (uint8_t)(*size >> 24);
	c->pos += 12 + *size;
	return p + 12;
}

static int state_run(state_ctx *c)
{
	uint32_t magic[2] = { 0x58425252, 1 };  // "RRBX", version
	char set[16] = { 0 };
	strncpy(set, s_game->set, 15);
	rbx_state_io(c, "rbxstate", magic, sizeof(magic));
	rbx_state_io(c, "set", set, sizeof(set));
	if ((c->load || c->check) && (magic[0] != 0x58425252 || magic[1] != 1 || strcmp(set, s_game->set)))
		return -1;
	const int rc = c->load ? s_drv->state_load(c) : s_drv->state_save(c);   // (check: the save walk, nothing written)
	free(c->tmp);
	c->tmp = NULL;
	return rc || c->err ? -1 : 0;
}

uint32_t rbx_state_size(void)
{
	rbx_video_wait_idle();
	if (!s_drv || !s_drv->state_save)
		return 0;
	state_ctx c = { NULL, 0, 0, 0, 0, 0 };
	state_run(&c);
	return c.pos;
}

int rbx_state_write(void *buf, uint32_t size)
{
	rbx_video_wait_idle();
	if (!s_drv || !s_drv->state_save)
		return -1;
	state_ctx c = { (uint8_t *)buf, size, 0, 0, 0, 0 };
	return state_run(&c);
}

int rbx_state_stream(int (*write)(void *user, const void *p, uint32_t n), void *user)
{
	rbx_video_wait_idle();
	if (!s_drv || !s_drv->state_save)
		return -1;
	state_ctx c = { NULL, 0, 0, 0, 0, 0, write, user };
	return state_run(&c);
}

int rbx_state_unstream(int (*read)(void *user, void *p, uint32_t n), int (*skip)(void *user, uint32_t n),
                       int (*rewind)(void *user), void *user, uint32_t size)
{
	rbx_video_wait_idle();
	if (!s_drv || !s_drv->state_load)
		return -1;
	// (as rbx_state_read: every block's name and size checked first, then loaded)
	state_ctx k = { NULL, size, 0, 0, 0, 1, NULL, user, read, skip };
	if (state_run(&k) || k.pos != size) {
		rbx_log("state: size %u, this build's layout %u", size, k.pos);
		return -1;
	}
	if (rewind(user))
		return -1;
	state_ctx c = { NULL, size, 0, 1, 0, 0, NULL, user, read, skip };
	return state_run(&c);
}

int rbx_state_read(const void *buf, uint32_t size)
{
	rbx_video_wait_idle();
	if (!s_drv || !s_drv->state_load)
		return -1;
	// (a state of another size is from an older build: refused whole. Loaded part way, it left the machine broken and
	// the game hung, e.g. an F3 state from before the sound board format change)
	const uint64_t t0 = rbx_clock_us();
	// every part's name and size checked first, nothing loaded (it logs the first block that differs): a state of an
	// older layout (a part changed but the same total size) loaded part way and then refused left the machine broken.
	// The parts must fill the state exactly (rbx_state_var blocks: their sizes as stored)
	{
		state_ctx k = { (uint8_t *)buf, size, 0, 0, 0, 1 };
		if (state_run(&k) || k.pos != size) {
			rbx_log("state: size %u, this build's layout %u", size, k.pos);
			return -1;
		}
	}
	const uint64_t t1 = rbx_clock_us();
	rbx_state_load_us[2] = (uint32_t)(t1 - t0);
	state_ctx c = { (uint8_t *)buf, size, 0, 1, 0, 0 };
	const int rc = state_run(&c);
	rbx_state_load_us[3] = (uint32_t)(rbx_clock_us() - t1);
	return rc;
}

int rbx_state_save(const char *path)
{
	uint32_t n = rbx_state_size();
	if (!n)
		return -1;
	uint8_t *buf = (uint8_t *)malloc(n);
	int rc = -1;
	if (buf && !rbx_state_write(buf, n)) {
		FILE *fp = fopen(path, "wb");
		if (fp) {
			rc = fwrite(buf, 1, n, fp) == n ? 0 : -1;
			fclose(fp);
		}
	}
	free(buf);
	return rc;
}

uint32_t rbx_state_load_us[4];   // the last load's parts: open, read, size + check walks, the load walk

int rbx_state_load(const char *path)
{
	const uint64_t t0 = rbx_clock_us();
	FILE *fp = fopen(path, "rb");
	rbx_state_load_us[0] = (uint32_t)(rbx_clock_us() - t0);
	if (!fp)
		return -1;
	fseek(fp, 0, SEEK_END);
	long n = ftell(fp);
	fseek(fp, 0, SEEK_SET);
	uint8_t *buf = (uint8_t *)malloc(n > 0 ? n : 1);
	int rc = -1;
	const uint64_t t1 = rbx_clock_us();
	if (buf && fread(buf, 1, n, fp) == (size_t)n) {
		rbx_state_load_us[1] = (uint32_t)(rbx_clock_us() - t1);
		rc = rbx_state_read(buf, (uint32_t)n);
	}
	fclose(fp);
	free(buf);
	return rc;
}

// ---- cheats: provided by the driver through the main CPU space ----
uint8_t rbx_board_peek(uint32_t addr);
void rbx_board_poke(uint32_t addr, uint8_t v);
uint8_t rbx_peek(uint32_t addr) { return s_drv ? rbx_board_peek(addr) : 0; }
void rbx_poke(uint32_t addr, uint8_t v) { if (s_drv) rbx_board_poke(addr, v); }
