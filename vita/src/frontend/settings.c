#include "frontend/settings.h"
#include "frontend/neon.h"
#include "common/re_pad.h"
#include "rbx_core.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <psp2/ctrl.h>
#include <psp2/io/dirent.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>

#include "frontend/touch.h"
#include "platform/log.h"

#define SETTINGS_PATH RBX_DATA_DIR "settings.cfg"
#define FAV_PATH RBX_DATA_DIR "favorites.cfg"
#define GAME_CFG_DIR RBX_DATA_DIR "cfg/"   // (the games' files: <set>.cfg, <set>_game.cfg, <set>_keys.cfg, <set>_touch.cfg)

// Defaults (set 2026-10-28): FPS off, 4:3, Smooth, scanlines off (Medium when on), confirm X, art border, Graphite,
// attack □ jump △ coin SELECT start START, turbo off (button 1 when set), DIP 2 bytes (157, 247)
rbx_settings g_settings = {
	.show_fps = 0,
	.aspect = RBX_ASPECT_4_3,
	.filter = RBX_FILTER_LINEAR,
	.scan_type = RBX_SCAN_PX2,
	.scan_strength = RBX_SCAN_MEDIUM,
	.border = RBX_BORDER_ARTWORK,
	.border_color = RBX_BCOL_GRAY,
	.menu_confirm = RBX_CONFIRM_CROSS,
	.hotkey = { SCE_CTRL_SELECT | SCE_CTRL_START, SCE_CTRL_SELECT | SCE_CTRL_LTRIGGER, SCE_CTRL_SELECT | SCE_CTRL_RTRIGGER },
	.start_stage = 0,
	.list_group_own = -1,
	.clone_pick = 1,
	.port = {
		{ .keymap = { RBX_KEY_SQUARE, RBX_KEY_CROSS, RBX_KEY_SELECT, RBX_KEY_START, RBX_KEY_CIRCLE, RBX_KEY_TRIANGLE, RBX_KEY_L,
			RBX_KEY_R, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT }, .turbo_key = RBX_KEY_NONE, .turbo_btn = 1, .turbo_speed = RBX_TURBO_FAST },
		{ .keymap = { RBX_KEY_SQUARE, RBX_KEY_CROSS, RBX_KEY_SELECT, RBX_KEY_START, RBX_KEY_CIRCLE, RBX_KEY_TRIANGLE, RBX_KEY_L,
			RBX_KEY_R, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT }, .turbo_key = RBX_KEY_NONE, .turbo_btn = 1, .turbo_speed = RBX_TURBO_FAST },
	},
	.cheat_health = 0,
	.dip_count = 2,
	.dip = { 157, 247 },
	.rotate = RBX_ROT_AUTO,
	.touch_keys = 1,
	.touch_show = 1,
	.rear = { 0 },
	.aim = { { RBX_AIM_LEFT, RBX_AIM_POSITION, 5, 1, 0, RBX_KEY_R, RBX_KEY_L, RBX_AIM_LEFT, RBX_AIM_RIGHT },   // (ReSys12's)
		{ RBX_AIM_LEFT, RBX_AIM_POSITION, 5, 1, 0, RBX_KEY_R, RBX_KEY_L, RBX_AIM_LEFT, RBX_AIM_RIGHT } },
	.theme = RBX_THEME_GRAPHITE,   // (the owner's choice, 2026-11-23)
	.snd_normalize = 0,   // (user 11-26: off by default)
	.snd_volume = 100,
	.neon = { 10, 2, -10, 10, 5, 60, 200 },   // (fixed: the owner's choice, 2026-11-07; not in the settings file nor the menu)
	// (the game list's corridor: the owner's values, 2026-11-23; fixed: its rows and settings-file keys only in builds
	// with the logger)
	.neon_list = { 6, 4, -10, 10, 2, 60, 260 },
	.neon_list_gap = 180,
	.language = "eng",
	.input_engine = RE_PAD_ENGINE_NATIVE,
	.theme_color = -1,
	.theme_music = 1,
	.theme_music_vol = -1,   // (the theme's own volume)
	.theme_sfx = 1,
	.list_marquee = RBX_MARQUEE_THEME,
	.snap_fit = RBX_SNAPFIT_THEME,
};

static const char *const s_keymap_keys[RBX_ACT_COUNT] = { "key_attack", "key_jump", "key_coin", "key_start",
	"key_b3", "key_b4", "key_b5", "key_b6", "key_rup", "key_rdown", "key_rleft", "key_rright", "key_pedal1", "key_pedal2",
	"key_pedal3" };
static const char *const s_keymap2_keys[RBX_ACT_COUNT] = { "key2_attack", "key2_jump", "key2_coin", "key2_start",
	"key2_b3", "key2_b4", "key2_b5", "key2_b6", "key2_rup", "key2_rdown", "key2_rleft", "key2_rright", "key2_pedal1",
	"key2_pedal2", "key2_pedal3" };

// a stick as the d-pad, or pressing nothing
void rbx_stick_preset(rbx_port *p, int st, int dpad)
{
	for (int d = 0; d < RBX_SDIR_COUNT; d++)
		p->smap[st][d] = dpad ? RBX_STGT_UP + d : RBX_STGT_NONE;
}

void rbx_settings_default_port(int port)
{
	if (port < 0 || port >= RBX_PROFILES) // (a profile: re_pad_profile)
		return;
	rbx_port *p = &g_settings.port[port];
	p->keymap[RBX_ACT_ATTACK] = RBX_KEY_SQUARE;
	p->keymap[RBX_ACT_JUMP] = RBX_KEY_CROSS;
	p->keymap[RBX_ACT_COIN] = RBX_KEY_SELECT;
	p->keymap[RBX_ACT_START] = RBX_KEY_START;
	p->keymap[RBX_ACT_B3] = RBX_KEY_CIRCLE;
	p->keymap[RBX_ACT_B4] = RBX_KEY_TRIANGLE;
	p->keymap[RBX_ACT_B5] = RBX_KEY_L;
	p->keymap[RBX_ACT_B6] = RBX_KEY_R;
	for (int d = 0; d < 4; d++)   // (the second joystick: the right stick)
		p->keymap[RBX_ACT_R_UP + d] = RBX_KEY_RUP + d;
	for (int k = 0; k < 3; k++)   // (the pedals: no key; button 1 or the stick work them as before)
		p->keymap[RBX_ACT_PEDAL1 + k] = RBX_KEY_NONE;
	p->turbo_key = RBX_KEY_NONE;
	p->turbo_btn = 1;
	p->turbo_speed = RBX_TURBO_FAST;
	rbx_stick_preset(p, 0, 1);
	rbx_stick_preset(p, 1, 0);
	for (int a = 0; a < RBX_ACT_COUNT; a++)
		for (int x = 0; x < RBX_KEY_EXTRA; x++)
			p->keyx[a][x] = RBX_KEY_NONE;
	memset(p->combo, 0, sizeof(p->combo));
	memset(p->cmdk, 0, sizeof(p->cmdk));
}

void rbx_settings_default_aim(rbx_aim_cfg *a)
{
	a->aim_stick = RBX_AIM_LEFT;
	a->aim_mode = RBX_AIM_POSITION;
	a->gun_sens = 5;
	a->crosshair = 1;
	a->touch_gun = 0;
	a->gun_fire = RBX_KEY_R;
	a->gun_reload = RBX_KEY_L;
	a->wheel_stick = RBX_AIM_LEFT;
	a->lever_stick = RBX_AIM_RIGHT;
}

void rbx_settings_default_keys(void)
{
	for (int i = 0; i < RBX_PROFILES; i++) {   // (the macro keys stay: the game family's, not the controls')
		int keep[RBX_KEY_COUNT];
		memcpy(keep, g_settings.port[i].cmdk, sizeof(keep));
		rbx_settings_default_port(i);
		memcpy(g_settings.port[i].cmdk, keep, sizeof(keep));
	}
	g_settings.touch_keys = 1;
	g_settings.touch_show = 1;
	g_settings.rear.on = 0;
	rbx_settings_default_aim(&g_settings.aim[0]);
	rbx_settings_default_aim(&g_settings.aim[1]);
}

// a player's controls: the profile of the device it reads now
static const rbx_port *port_of(int port) { return &g_settings.port[re_pad_player_profile(port)]; }

int rbx_turbo_period(int port)
{
	static const int p[RBX_TURBO_SPEED_COUNT] = { 4, 6, 8 }; // 15/10/7.5 per second at 60fps
	return p[port_of(port)->turbo_speed];
}

int rbx_turbo_act(int port)
{
	static const int a[RBX_TURBO_BUTTONS] = { RBX_ACT_ATTACK, RBX_ACT_JUMP, RBX_ACT_B3, RBX_ACT_B4, RBX_ACT_B5, RBX_ACT_B6 };
	const int b = port_of(port)->turbo_btn;
	return a[(b >= 1 && b <= RBX_TURBO_BUTTONS ? b : 1) - 1];
}

uint32_t rbx_key_mask(int key)
{
	static const uint32_t m[RBX_KEY_COUNT] = {
		SCE_CTRL_CROSS, SCE_CTRL_CIRCLE, SCE_CTRL_SQUARE, SCE_CTRL_TRIANGLE,
		SCE_CTRL_LTRIGGER, SCE_CTRL_RTRIGGER, SCE_CTRL_SELECT, SCE_CTRL_START,
		RE_PAD_L2, RE_PAD_R2, RE_PAD_L3, RE_PAD_R3,
		0x00020000u, 0x00040000u, 0x00400000u, 0x00800000u, 0x10000000u, 0x20000000u, 0x40000000u, 0x80000000u,
		RBX_STICK_BITS_L, RBX_STICK_BITS_R,
	};
	static const uint32_t d[4] = { SCE_CTRL_UP, SCE_CTRL_DOWN, SCE_CTRL_LEFT, SCE_CTRL_RIGHT };
	if (key >= RBX_KEY_DUP && key < RBX_KEY_ALL)
		return d[key - RBX_KEY_DUP];
	return (key >= 0 && key < RBX_KEY_COUNT) ? m[key] : 0;
}

int rbx_key_bits(int key)
{
	static const int dg[4][2] = { { RBX_KEY_DUP, RBX_KEY_DLEFT }, { RBX_KEY_DUP, RBX_KEY_DRIGHT },
		{ RBX_KEY_DDOWN, RBX_KEY_DLEFT }, { RBX_KEY_DDOWN, RBX_KEY_DRIGHT } };
	if (key >= RBX_KEY_DUL && key < RBX_KEY_PICKS)
		return (1 << dg[key - RBX_KEY_DUL][0]) | (1 << dg[key - RBX_KEY_DUL][1]);
	return key >= 0 && key < RBX_KEY_ALL ? 1 << key : 0;
}

uint32_t rbx_act_bits(const rbx_port *p, int act)
{
	uint32_t b = rbx_key_mask(p->keymap[act]);
	for (int x = 0; x < RBX_KEY_EXTRA; x++)
		b |= rbx_key_mask(p->keyx[act][x]);
	return b;
}

uint32_t rbx_stick_bits(int lx, int ly, int rx, int ry)
{
	uint32_t b = 0;
	if (ly < 80) b |= rbx_key_mask(RBX_KEY_LUP);
	if (ly > 176) b |= rbx_key_mask(RBX_KEY_LDOWN);
	if (lx < 80) b |= rbx_key_mask(RBX_KEY_LLEFT);
	if (lx > 176) b |= rbx_key_mask(RBX_KEY_LRIGHT);
	if (ry < 80) b |= rbx_key_mask(RBX_KEY_RUP);
	if (ry > 176) b |= rbx_key_mask(RBX_KEY_RDOWN);
	if (rx < 80) b |= rbx_key_mask(RBX_KEY_RLEFT);
	if (rx > 176) b |= rbx_key_mask(RBX_KEY_RRIGHT);
	return b;
}

const char *rbx_key_name(int key)
{
	static const char *const n[RBX_KEY_COUNT] = {
		"Cross", "Circle", "Square", "Triangle", "L", "R", "Select", "Start", "L2", "R2", "L3", "R3",
		"L-Stick Up", "L-Stick Down", "L-Stick Left", "L-Stick Right", "R-Stick Up", "R-Stick Down", "R-Stick Left",
		"R-Stick Right", "L-Stick", "R-Stick",
	};
	static const char *const d[8] = { "Up", "Down", "Left", "Right", "Up-Left", "Up-Right", "Down-Left", "Down-Right" };
	if (key >= RBX_KEY_DUP && key < RBX_KEY_PICKS)
		return d[key - RBX_KEY_DUP];
	return (key >= 0 && key < RBX_KEY_COUNT) ? n[key] : "None";
}

_Static_assert(RBX_GEN_COUNT <= RBX_GEN_MAX, "RBX_GEN_MAX: the core's general inputs");
uint32_t rbx_keys_of(uint32_t buttons)
{
	uint32_t k = 0;
	for (int i = 0; i < RBX_KEY_LANY; i++)
		if (buttons & rbx_key_mask(i))
			k |= 1u << i;
	return k;
}

const char *rbx_gen_key_text(const rbx_gen_key *k, char *buf, int len)
{
	if (!k->keys) {
		snprintf(buf, len, "None");
		return buf;
	}
	int n = snprintf(buf, len, "%s (", re_pad_profile_name(k->prof));
	int first = 1;
	// (Select / Start first, as the system keys are written: SELECT+L)
	static const int order[RBX_KEY_LANY] = { RBX_KEY_SELECT, RBX_KEY_START, RBX_KEY_L, RBX_KEY_R, RBX_KEY_L2, RBX_KEY_R2,
		RBX_KEY_L3, RBX_KEY_R3, RBX_KEY_CROSS, RBX_KEY_CIRCLE, RBX_KEY_SQUARE, RBX_KEY_TRIANGLE, RBX_KEY_LUP, RBX_KEY_LDOWN,
		RBX_KEY_LLEFT, RBX_KEY_LRIGHT, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT };
	for (int j = 0; j < RBX_KEY_LANY && n < len; j++)
		if (k->keys & (1u << order[j])) {
			char kn[24];
			snprintf(kn, sizeof(kn), "%s", rbx_key_name(order[j]));
			for (char *c = kn; *c; c++)
				if (*c >= 'a' && *c <= 'z')
					*c = (char)(*c - 'a' + 'A');
			n += snprintf(buf + n, len - n, "%s%s", first ? "" : "+", kn);
			first = 0;
		}
	if (n < len)
		snprintf(buf + n, len - n, ")");
	return buf;
}

// a General Key Mapping line: "<id>[.<n>]" (n: its more keys, 1..), its value "<profile key>:<key>[+<key>]" (bad: no key)
static void read_gen(const char *key, const char *val)
{
	char id[32];
	snprintf(id, sizeof(id), "%s", key);
	char *dot = strchr(id, '.');
	const int slot = dot ? atoi(dot + 1) : 0;
	if (dot)
		*dot = 0;
	int g = 0;
	while (g < RBX_GEN_COUNT && strcmp(id, rbx_general_id(g)))
		g++;
	const char *colon = strchr(val, ':');
	if (g == RBX_GEN_COUNT || !colon || slot < 0 || slot >= RBX_GEN_KEYS)
		return;
	int prof = 0;
	while (prof < RBX_PROFILES && (strlen(re_pad_profile_key(prof)) != (size_t)(colon - val) ||
		strncmp(val, re_pad_profile_key(prof), colon - val)))
		prof++;
	if (prof == RBX_PROFILES)
		return;
	uint32_t keys = 0;
	int n = 0;
	for (const char *p = colon + 1; *p && n < 2; n++) {
		const int k = atoi(p);
		if (k < 0 || k >= RBX_KEY_LANY)
			return;
		keys |= 1u << k;
		p = strchr(p, '+');
		if (!p)
			break;
		p++;
	}
	g_settings.gen[g][slot].prof = prof;
	g_settings.gen[g][slot].keys = keys;
}
static void write_gen(FILE *f)
{
	for (int g = 0; g < RBX_GEN_COUNT; g++)
	for (int s = 0, n = 0; s < RBX_GEN_KEYS; s++) {   // (the more keys numbered from 1 again, packed)
		const rbx_gen_key *k = &g_settings.gen[g][s];
		if (!k->keys)
			continue;
		if (s == 0)
			fprintf(f, "gen_%s=%s:", rbx_general_id(g), re_pad_profile_key(k->prof));
		else
			fprintf(f, "gen_%s.%d=%s:", rbx_general_id(g), ++n, re_pad_profile_key(k->prof));
		int first = 1;
		for (int i = 0; i < RBX_KEY_LANY; i++)
			if (k->keys & (1u << i)) {
				fprintf(f, "%s%d", first ? "" : "+", i);
				first = 0;
			}
		fprintf(f, "\n");
	}
}

static int clampi(int v, int lo, int hi)
{
	return v < lo ? lo : (v > hi ? hi : v);
}
// a key from a settings file: files before L2 / R2 / L3 / R3 (no keyver=2 line first) had None as 8
static int s_keyver;
static int key_val(int v, int hi) { return clampi((s_keyver < 2 && v == 8) || (s_keyver < 4 && v == 12) || (s_keyver < 5 && v == 20) ? RBX_KEY_NONE : v, 0, hi); }

static const char *const s_combo_keys[RBX_KEY_COUNT] = { "cross", "circle", "square", "triangle", "l", "r", "select",
	"start", "l2", "r2", "l3", "r3", "lup", "ldown", "lleft", "lright", "rup", "rdown", "rleft", "rright" };
// a combo value is two or more different keys: any key but a whole stick, the d-pad's directions too
static int combo_ok(int v)
{
	int n = 0;
	for (int k = 0; k < 31; k++)
		if (v & (1 << k)) {
			if (k == RBX_KEY_LANY || k == RBX_KEY_RANY || k == RBX_KEY_NONE || k >= RBX_KEY_ALL)
				return 0;
			n++;
		}
	return n >= 2;
}

// Parse one "key=value" line (integer values, only last_game is text). Returns 1 on success
static int read_kv(FILE *f, char *key, int klen, char *val, int vlen)
{
	char line[RBX_CMD_SEQ + 64];   // (a command's steps are the longest value)
	if (!fgets(line, sizeof(line), f))
		return 0;
	char *eq = strchr(line, '=');
	if (!eq) {
		key[0] = 0;
		val[0] = 0;
		return 1;
	}
	*eq = 0;
	snprintf(key, klen, "%s", line);
	char *v = eq + 1;
	v[strcspn(v, "\r\n")] = 0;
	snprintf(val, vlen, "%s", v);
	return 1;
}

static void read_dips(const char *key, int val)
{
	if (!strcmp(key, "dip_count"))
		g_settings.dip_count = clampi(val, 0, RBX_DIP_BYTES_MAX);
	else if (!strncmp(key, "dip", 3) && key[3] >= '0' && key[3] <= '9') {
		int i = key[3] - '0';
		if (i < RBX_DIP_BYTES_MAX)
			g_settings.dip[i] = (uint8_t)val;
	}
}

// Per-game overridable items (global values kept in s_global)
typedef struct {
	int show_fps, aspect, filter, scan_type, scan_strength, border, border_color, rotate, art_opacity;
	rbx_port port[RBX_PROFILES];
	int touch_keys, touch_show;
	rbx_rear_cfg rear;
	rbx_aim_cfg aim[2];
	int frame_buffer;
	int frame_skip;
} game_part;
static game_part s_global;   // values from the global settings file (written back to it while per-game settings are on)
static int s_game_on;        // per-game settings are on for the current game
static char s_game[16];      // current game's set name (per-game files <set>.cfg / <set>_game.cfg / <set>_keys.cfg)
static void part_get(game_part *g)
{
	g->show_fps = g_settings.show_fps; g->aspect = g_settings.aspect; g->filter = g_settings.filter;
	g->scan_type = g_settings.scan_type; g->scan_strength = g_settings.scan_strength;
	g->border = g_settings.border; g->border_color = g_settings.border_color; g->art_opacity = g_settings.art_opacity;
	memcpy(g->port, g_settings.port, sizeof(g->port));
	g->rotate = g_settings.rotate;
	g->touch_keys = g_settings.touch_keys; g->touch_show = g_settings.touch_show; memcpy(g->aim, g_settings.aim, sizeof(g->aim));
	g->rear = g_settings.rear;
	g->frame_buffer = g_settings.frame_buffer;
	g->frame_skip = g_settings.frame_skip;
}
static void part_set(const game_part *g)
{
	g_settings.show_fps = g->show_fps; g_settings.aspect = g->aspect; g_settings.filter = g->filter;
	g_settings.scan_type = g->scan_type; g_settings.scan_strength = g->scan_strength;
	g_settings.border = g->border; g_settings.border_color = g->border_color; g_settings.art_opacity = g->art_opacity;
	memcpy(g_settings.port, g->port, sizeof(g->port));
	g_settings.rotate = g->rotate;
	g_settings.touch_keys = g->touch_keys; g_settings.touch_show = g->touch_show; memcpy(g_settings.aim, g->aim, sizeof(g->aim));
	g_settings.rear = g->rear;
	g_settings.frame_buffer = g->frame_buffer;
	g_settings.frame_skip = g->frame_skip;
}
// A game's own controls (issue #25: controls changed in a game's menu are that game's): <set>_keys.cfg, the ports and the
// touch buttons on / shown, read after <set>_game.cfg. While a game is loaded the global file keeps the global controls
static int s_keys_on;        // the current game has its own controls file
// A board's settings (cfg/board_<board>.cfg: a game's settings and its controls, for every game of that board), read
// after the global ones and before the game's own files
static int s_board_on;       // the current game's board has its settings file
static char s_board[48];     // the board's name in its file name (rbx_game_board, lowercase, '_' for the rest)
static const char *s_board_name = "";   // (rbx_game_board as it is: found once per game, the menu asks every row)
static game_part s_base;     // the values before the game's own files: the global ones, then the board's (while s_board_on)
// Macro keys (rbx_port.cmdk) belong to a game family, the parent set (a clone's parent when it is one of our games, else
// the set itself): cfg/<family>_macro.cfg, its "<profile>.cmd_<key>=<id>" lines only. Not in any other file; 0 with no game
static char s_family[16];
static void keys_path(char *buf, int len)
{
	snprintf(buf, len, GAME_CFG_DIR "%s_keys.cfg", s_game);
}
static void board_path(char *buf, int len)
{
	snprintf(buf, len, GAME_CFG_DIR "board_%s.cfg", s_board);
}
static void macro_path(char *buf, int len)
{
	snprintf(buf, len, GAME_CFG_DIR "%s_macro.cfg", s_family);
}
// the values the game's own files go over: the global ones, then the board's
static const game_part *base_part(void)
{
	return s_board_on ? &s_base : &s_global;
}
// every port's macro keys off
static void cmd_clear(void)
{
	for (int i = 0; i < RBX_PROFILES; i++)
		memset(g_settings.port[i].cmdk, 0, sizeof(g_settings.port[i].cmdk));
}
// ports (all but their macro keys, the last member) differ / copied
static int ports_differ(const rbx_port *a, const rbx_port *b)
{
	for (int i = 0; i < RBX_PROFILES; i++)
		if (memcmp(&a[i], &b[i], offsetof(rbx_port, cmdk)) != 0)
			return 1;
	return 0;
}
static void ports_copy(rbx_port *dst, const rbx_port *src)
{
	for (int i = 0; i < RBX_PROFILES; i++)
		memcpy(&dst[i], &src[i], offsetof(rbx_port, cmdk));
}
// part_set keeping the macro keys in use
static void part_set_cmd(const game_part *g)
{
	static game_part t;
	t = *g;
	for (int i = 0; i < RBX_PROFILES; i++)
		memcpy(t.port[i].cmdk, g_settings.port[i].cmdk, sizeof(t.port[i].cmdk));
	part_set(&t);
}
// the controls in use differ from the ones before the game's own (global, then the board's; macro keys aside)
static int keys_differ(void)
{
	const game_part *b = base_part();
	return ports_differ(g_settings.port, b->port) ||
		g_settings.touch_keys != b->touch_keys || g_settings.touch_show != b->touch_show ||
		memcmp(&g_settings.rear, &b->rear, sizeof(b->rear)) != 0 ||
		memcmp(g_settings.aim, b->aim, sizeof(b->aim)) != 0;
}
// the controls before the game's own back in use (the macro keys kept)
static void keys_restore(void)
{
	const game_part *b = base_part();
	ports_copy(g_settings.port, b->port);
	g_settings.touch_keys = b->touch_keys;
	g_settings.touch_show = b->touch_show;
	g_settings.rear = b->rear;
	memcpy(g_settings.aim, b->aim, sizeof(b->aim));
}
// the values in use become the global ones (not while the game or its board has its own settings; in a game not the
// controls: those are the game's)
static void global_take(void)
{
	if (s_game_on || s_board_on)
		return;
	game_part g;
	part_get(&g);
	if (s_game[0]) {
		memcpy(g.port, s_global.port, sizeof(g.port));
		g.touch_keys = s_global.touch_keys;
		g.touch_show = s_global.touch_show;
		g.rear = s_global.rear;
		memcpy(g.aim, s_global.aim, sizeof(g.aim));
	}
	for (int i = 0; i < RBX_PROFILES; i++)   // (macro keys: the family's file only)
		memset(g.port[i].cmdk, 0, sizeof(g.port[i].cmdk));
	s_global = g;
}
// Old turbo lines (turbo_attack / turbo_jump, one key per button) seen in the file being read. If the file has no turbo_key,
// parse_end maps them to the single turbo key: attack -> button 1, else jump -> button 2
static int s_old_turbo[2], s_new_turbo;
static void parse_begin(void)
{
	s_old_turbo[0] = s_old_turbo[1] = -1;
	s_keyver = 0;
	s_new_turbo = 0;
}
// files before profiles per device (keyver < 3): 1P's controls go to every device
static void ports_spread(void)
{
	if (s_keyver >= 3)
		return;
	for (int i = 1; i < RBX_PROFILES; i++)
		g_settings.port[i] = g_settings.port[0];
}
static void parse_end_turbo(void);
static void parse_end(void)
{
	parse_end_turbo();
	ports_spread();
}
static void parse_end_turbo(void)
{
	if (s_new_turbo)
		return;
	// the old default (attack turbo on ×, jump off) was written to every file, chosen or not: turbo is now off by
	// default, so that pair means off
	if (s_old_turbo[0] == RBX_KEY_CROSS && (s_old_turbo[1] < 0 || s_old_turbo[1] == RBX_KEY_NONE))
		s_old_turbo[0] = RBX_KEY_NONE;
	if (s_old_turbo[0] >= 0 && s_old_turbo[0] != RBX_KEY_NONE) {
		g_settings.port[0].turbo_key = s_old_turbo[0];
		g_settings.port[0].turbo_btn = 1;
	} else if (s_old_turbo[1] >= 0 && s_old_turbo[1] != RBX_KEY_NONE) {
		g_settings.port[0].turbo_key = s_old_turbo[1];
		g_settings.port[0].turbo_btn = 2;
	} else if (s_old_turbo[0] >= 0 || s_old_turbo[1] >= 0)
		g_settings.port[0].turbo_key = RBX_KEY_NONE;
}
// "<action>_<which>" of a keyx_ line (actions past 9 have two digits)
static int keyx_name(const char *k, int *a, int *x)
{
	int v = 0, n = 0;
	while (k[n] >= '0' && k[n] <= '9' && n < 3)
		v = v * 10 + (k[n++] - '0');
	if (!n || v >= RBX_ACT_COUNT || k[n] != '_' || k[n + 1] < '0' || k[n + 1] >= '0' + RBX_KEY_EXTRA || k[n + 2])
		return 0;
	*a = v;
	*x = k[n + 1] - '0';
	return 1;
}
// One port line: Port 1 keeps the names from before ports (stick, turbo_*, combo_*, key_*), Port 2 has "p2_" before
// them (its keys: key2_*). Returns 1 if recognized
static int read_port(const char *key, int val)
{
	rbx_port *p = &g_settings.port[0];
	int xa, xx;
	const char *dot = strchr(key, '.');
	if (dot) { // a device's profile: "<profile>.<item>"
		int i = 0;
		while (i < RBX_PROFILES && (strlen(re_pad_profile_key(i)) != (size_t)(dot - key) || strncmp(key, re_pad_profile_key(i), dot - key)))
			i++;
		if (i == RBX_PROFILES)
			return 0;
		p = &g_settings.port[i];
		key = dot + 1;
	} else if (!strncmp(key, "p2_", 3)) {
		p = &g_settings.port[1];
		key += 3;
	}
	if (!strcmp(key, "turbo_key")) {
		p->turbo_key = key_val(val, RBX_KEY_NONE);
		if (p == &g_settings.port[0])
			s_new_turbo = 1;
	} else if (!strcmp(key, "turbo_btn")) p->turbo_btn = clampi(val, 1, RBX_TURBO_BUTTONS);
	else if (!strcmp(key, "turbo_speed")) p->turbo_speed = clampi(val, 0, RBX_TURBO_SPEED_COUNT - 1);
	else if (!strcmp(key, "stick")) { // (files before each stick had its own map: 0 off, 1 left, 2 right, 3 both as the d-pad)
		rbx_stick_preset(p, 0, val == 1 || val == 3);
		rbx_stick_preset(p, 1, val == 2 || val == 3);
	} else if (!strncmp(key, "smap_", 5) && (key[5] == '0' || key[5] == '1') && key[6] >= '0' &&
		key[6] < '0' + RBX_SDIR_COUNT && !key[7])
		p->smap[key[5] - '0'][key[6] - '0'] = clampi(val, 0, RBX_STGT_COUNT - 1);
	else if (!strncmp(key, "keyx_", 5) && keyx_name(key + 5, &xa, &xx))   // keyx_<action>_<which more key>
		p->keyx[xa][xx] = key_val(val, RBX_KEY_NONE);
	else if (!strncmp(key, "cmd_", 4)) { // cmd_<key>=<command 1..RBX_CMDS> (command keys, issue #51)
		for (int k = 0; k < RBX_KEY_COUNT; k++)
			if (s_combo_keys[k] && !strcmp(key + 4, s_combo_keys[k])) {
				p->cmdk[k] = clampi(val, 0, 1 << 30);
				return 1;
			}
		return 0;
	} else if (!strncmp(key, "combo_", 6)) { // combo_<key>=<mask of two keys>
		for (int k = 0; k < RBX_KEY_COUNT; k++)
			if (s_combo_keys[k] && !strcmp(key + 6, s_combo_keys[k])) {
				p->combo[k] = combo_ok(val) ? val : 0;
				return 1;
			}
		return 0;
	} else {
		for (int a = 0; a < RBX_ACT_COUNT; a++) {
			const int v = key_val(val, a >= RBX_ACT_B3 ? RBX_KEY_NONE : RBX_KEY_COUNT - 1);
			if (!strcmp(key, s_keymap_keys[a])) {
				p->keymap[a] = v;
				return 1;
			}
			if (!strcmp(key, s_keymap2_keys[a])) {
				g_settings.port[1].keymap[a] = v;
				return 1;
			}
		}
		// (v0.16.87's Test switch / Service switch keys on a device's page: now General Key Mapping's, kept there
		// unless it has its own)
		const int tg = !strcmp(key, "key_test") ? RBX_GEN_TEST : !strcmp(key, "key_service") ? RBX_GEN_SERVICE1 : -1;
		if (tg >= 0) {
			if (val >= 0 && val < RBX_KEY_LANY && !g_settings.gen[tg][0].keys) {
				g_settings.gen[tg][0].prof = (int)(p - g_settings.port);
				g_settings.gen[tg][0].keys = 1u << val;
			}
			return 1;
		}
		return 0;
	}
	return 1;
}
// the gun / wheel / lever lines (with the controls; a file from before them keeps the defaults). 1 if recognized
// (each player's own: "p1." / "p2." first; a line without it, from a file of before them, is 1P's, ADR-426)
static int read_aim(const char *key, int val)
{
	rbx_aim_cfg *a = &g_settings.aim[0];
	if (key[0] == 'p' && (key[1] == '1' || key[1] == '2') && key[2] == '.') {
		a = &g_settings.aim[key[1] - '1'];
		key += 3;
	}
	if (!strcmp(key, "aim_stick")) a->aim_stick = clampi(val, 0, RBX_AIM_STICK_COUNT - 1);
	else if (!strcmp(key, "aim_mode")) a->aim_mode = clampi(val, 0, RBX_AIM_MODE_COUNT - 1);
	else if (!strcmp(key, "gun_sens")) a->gun_sens = clampi(val, 1, 10);
	else if (!strcmp(key, "crosshair")) a->crosshair = val != 0;
	else if (!strcmp(key, "touch_gun")) a->touch_gun = val != 0;
	else if (!strcmp(key, "gun_fire")) a->gun_fire = clampi(val, 0, RBX_KEY_NONE);
	else if (!strcmp(key, "gun_reload")) a->gun_reload = clampi(val, 0, RBX_KEY_NONE);
	else if (!strcmp(key, "wheel_stick")) a->wheel_stick = clampi(val, 0, RBX_AIM_STICK_COUNT - 1);
	else if (!strcmp(key, "lever_stick")) a->lever_stick = clampi(val, 0, RBX_AIM_STICK_COUNT - 1);
	else
		return 0;
	return 1;
}
static void write_aim(FILE *f, const rbx_aim_cfg *aim)
{
	for (int p = 0; p < 2; p++) {
		const rbx_aim_cfg *a = &aim[p];
		const int n = p + 1;
		fprintf(f, "p%d.aim_stick=%d\np%d.aim_mode=%d\np%d.gun_sens=%d\np%d.crosshair=%d\np%d.touch_gun=%d\n", n,
			a->aim_stick, n, a->aim_mode, n, a->gun_sens, n, a->crosshair, n, a->touch_gun);
		fprintf(f, "p%d.gun_fire=%d\np%d.gun_reload=%d\np%d.wheel_stick=%d\np%d.lever_stick=%d\n", n, a->gun_fire, n,
			a->gun_reload, n, a->wheel_stick, n, a->lever_stick);
	}
}
// the rear touch pad's line (rear_touch=<on>). 1 if recognized
static int read_rear(const char *key, int val)
{
	if (!strcmp(key, "rear_touch")) {
		g_settings.rear.on = val != 0;
		return 1;
	}
	return 0;
}
// One overridable line (shared by global and per-game files). Returns 1 if recognized
static int read_part(const char *key, int val)
{
	if (read_aim(key, val) || read_rear(key, val)) return 1;
	if (!strcmp(key, "keyver")) s_keyver = val;
	else if (!strcmp(key, "show_fps")) g_settings.show_fps = val != 0;
	else if (!strcmp(key, "aspect")) g_settings.aspect = clampi(val, 0, RBX_ASPECT_COUNT - 1);
	else if (!strcmp(key, "filter")) g_settings.filter = clampi(val, 0, RBX_FILTER_COUNT - 1);
	else if (!strcmp(key, "scan_type")) g_settings.scan_type = clampi(val, 0, RBX_SCAN_COUNT - 1);
	else if (!strcmp(key, "scan_strength")) g_settings.scan_strength = clampi(val, 0, RBX_SCAN_STRENGTH_COUNT - 1);
	else if (!strcmp(key, "art_opacity")) g_settings.art_opacity = clampi(val, 0, 9);
	else if (!strcmp(key, "border")) g_settings.border = clampi(val, 0, RBX_BORDER_COUNT - 1);
	else if (!strcmp(key, "border_color")) g_settings.border_color = clampi(val, 0, RBX_BCOL_COUNT - 1);
	else if (!strcmp(key, "turbo_attack")) s_old_turbo[0] = key_val(val, RBX_KEY_NONE);
	else if (!strcmp(key, "turbo_jump")) s_old_turbo[1] = key_val(val, RBX_KEY_NONE);
	else if (!strcmp(key, "rotate")) g_settings.rotate = clampi(val, 0, RBX_ROT_COUNT - 1);
	else if (!strcmp(key, "touch_keys")) g_settings.touch_keys = val != 0;
	else if (!strcmp(key, "touch_show")) g_settings.touch_show = val != 0;
	else if (!strcmp(key, "frame_buffer")) g_settings.frame_buffer = clampi(val, 0, RBX_FRAMEBUF_COUNT - 1);
	else if (!strcmp(key, "frame_skip")) g_settings.frame_skip = clampi(val, 0, RBX_FSKIP_COUNT - 1);
	else
		return read_port(key, val);
	return 1;
}
// the controls' lines: every device's profile, then the touch buttons on / shown
static void write_ports(FILE *f, const rbx_port *port, int touch_keys, int touch_show, const rbx_rear_cfg *rear,
	const rbx_aim_cfg *aim)
{
	write_aim(f, aim);
	for (int i = 0; i < RBX_PROFILES; i++) {
		const rbx_port *p = &port[i];
		char pre[16];
		snprintf(pre, sizeof(pre), "%s.", re_pad_profile_key(i));
		for (int a = 0; a < RBX_ACT_COUNT; a++)
			fprintf(f, "%s%s=%d\n", pre, s_keymap_keys[a], p->keymap[a]);
		for (int a = 0; a < RBX_ACT_COUNT; a++)
			for (int x = 0; x < RBX_KEY_EXTRA; x++)
				if (p->keyx[a][x] < RBX_KEY_COUNT)
					fprintf(f, "%skeyx_%d_%d=%d\n", pre, a, x, p->keyx[a][x]);
		for (int st = 0; st < 2; st++)
			for (int d = 0; d < RBX_SDIR_COUNT; d++)
				fprintf(f, "%ssmap_%d%d=%d\n", pre, st, d, p->smap[st][d]);
		fprintf(f, "%sturbo_key=%d\n%sturbo_btn=%d\n%sturbo_speed=%d\n", pre, p->turbo_key, pre, p->turbo_btn, pre,
			p->turbo_speed);
		for (int k = 0; k < RBX_KEY_COUNT; k++)
			if (s_combo_keys[k] && (k < RBX_KEY_LUP || p->combo[k]))
				fprintf(f, "%scombo_%s=%d\n", pre, s_combo_keys[k], p->combo[k]);
	}   // (macro keys: the family's file, macro_save)
	fprintf(f, "touch_keys=%d\ntouch_show=%d\n", touch_keys, touch_show);
	fprintf(f, "rear_touch=%d\n", rear->on);
}
// ports = 0: without the controls (a game's <set>_game.cfg: its controls are in <set>_keys.cfg)
static void write_part(FILE *f, const game_part *g, int ports)
{
	fprintf(f, "keyver=5\n"); // (first: the keys below are read with it; 3: a profile per device, 4, 5: the sticks)
	fprintf(f, "show_fps=%d\naspect=%d\nfilter=%d\n", g->show_fps, g->aspect, g->filter);
	fprintf(f, "scan_type=%d\nscan_strength=%d\n", g->scan_type, g->scan_strength);
	fprintf(f, "border=%d\nborder_color=%d\nart_opacity=%d\n", g->border, g->border_color, g->art_opacity);
	if (ports)
		write_ports(f, g->port, g->touch_keys, g->touch_show, &g->rear, g->aim);
	fprintf(f, "rotate=%d\n", g->rotate);
	fprintf(f, "frame_buffer=%d\n", g->frame_buffer);
	fprintf(f, "frame_skip=%d\n", g->frame_skip);
}

// Favorite games: set names in favorites.cfg, one per line
#define FAV_MAX 256
static char s_fav[FAV_MAX][16];
static int s_fav_n;

int rbx_fav_is(const char *set)
{
	for (int i = 0; i < s_fav_n; i++)
		if (!strcmp(s_fav[i], set))
			return 1;
	return 0;
}

static void fav_load(void)
{
	FILE *f = fopen(FAV_PATH, "r");
	if (!f)
		return;
	char line[64];
	s_fav_n = 0;
	while (s_fav_n < FAV_MAX && fgets(line, sizeof(line), f)) {
		const size_t len = strcspn(line, "\r\n");
		line[len] = 0;
		if (len && len < sizeof(s_fav[0]) && !rbx_fav_is(line))
			memcpy(s_fav[s_fav_n++], line, len + 1);
	}
	fclose(f);
}

void rbx_fav_toggle(const char *set)
{
	int i = 0;
	while (i < s_fav_n && strcmp(s_fav[i], set) != 0)
		i++;
	if (i < s_fav_n) {
		memmove(s_fav[i], s_fav[i + 1], (size_t)(s_fav_n - i - 1) * sizeof(s_fav[0]));
		s_fav_n--;
	} else if (s_fav_n < FAV_MAX && strlen(set) < sizeof(s_fav[0]))
		strcpy(s_fav[s_fav_n++], set);
	FILE *f = fopen(FAV_PATH, "w");
	if (!f) {
		RBX_LOG("settings: save failed %s", FAV_PATH);
		return;
	}
	for (i = 0; i < s_fav_n; i++)
		fprintf(f, "%s\n", s_fav[i]);
	fclose(f);
}

// the games' files, once in the data folder itself, to cfg/ (the app's own settings.cfg, favorites.cfg, touch.cfg,
// folders.cfg stay)
void rbx_settings_move_game_files(void)
{
	sceIoMkdir(GAME_CFG_DIR, 0777);
	const SceUID d = sceIoDopen(RBX_DATA_DIR);
	if (d < 0)
		return;
	SceIoDirent de;
	int n = 0;
	for (;;) {
		memset(&de, 0, sizeof(de));
		if (sceIoDread(d, &de) <= 0)
			break;
		const size_t l = strlen(de.d_name);
		if (l < 5 || strcmp(de.d_name + l - 4, ".cfg") || SCE_S_ISDIR(de.d_stat.st_mode) || !strcmp(de.d_name, "settings.cfg") ||
		    !strcmp(de.d_name, "favorites.cfg") || !strcmp(de.d_name, "touch.cfg") || !strcmp(de.d_name, "folders.cfg"))
			continue;
		char from[128], to[128];
		snprintf(from, sizeof(from), RBX_DATA_DIR "%s", de.d_name);
		snprintf(to, sizeof(to), GAME_CFG_DIR "%s", de.d_name);
		if (sceIoRename(from, to) >= 0)
			n++;
	}
	sceIoDclose(d);
	if (n)
		RBX_LOG("settings: %d game files moved to cfg/", n);
}

// Controls > Commands (issue #51): cmdid<i>=, cmdname<i>=, cmdseq<i>=, cmdfr<i>= (global only)
static rbx_cmd *cmd_grow(int n)   // the list at least n long (new ones empty, without an id yet)
{
	if (n > RBX_CMDS_MAX)
		return NULL;
	if (n > g_settings.ncmd) {
		rbx_cmd *c = realloc(g_settings.cmd, (size_t)n * sizeof(*c));
		if (!c)
			return NULL;
		memset(c + g_settings.ncmd, 0, (size_t)(n - g_settings.ncmd) * sizeof(*c));
		for (int i = g_settings.ncmd; i < n; i++)
			c[i].frames = RBX_CMD_FRAMES_DEF;
		g_settings.cmd = c;
		g_settings.ncmd = n;
	}
	return g_settings.cmd;
}
// a macro shown in this game: made in its family, or an older one with no game (no game running: all)
static int cmd_shown(const rbx_cmd *c) { return !s_family[0] || !c->game[0] || !strcmp(c->game, s_family); }
void rbx_cmd_view(void)
{
	int n = 0;
	for (int i = 0; i < g_settings.ncmd; i++)
		if (cmd_shown(&g_settings.cmd[i])) {   // (kept in order: the shown ones first)
			const rbx_cmd c = g_settings.cmd[i];
			memmove(&g_settings.cmd[n + 1], &g_settings.cmd[n], (size_t)(i - n) * sizeof(rbx_cmd));
			g_settings.cmd[n++] = c;
		}
	g_settings.ncmd_shown = n;
}
// a new macro: this game family's, after its other ones (cmd[ncmd_shown - 1])
rbx_cmd *rbx_cmd_add(void)
{
	if (g_settings.cmd_next_id < 1)
		g_settings.cmd_next_id = 1;
	if (!cmd_grow(g_settings.ncmd + 1))
		return NULL;
	const int at = g_settings.ncmd_shown;
	rbx_cmd c = g_settings.cmd[g_settings.ncmd - 1];
	memmove(&g_settings.cmd[at + 1], &g_settings.cmd[at], (size_t)(g_settings.ncmd - 1 - at) * sizeof(rbx_cmd));
	g_settings.cmd[at] = c;
	g_settings.ncmd_shown++;
	rbx_cmd *p = &g_settings.cmd[at];
	p->id = g_settings.cmd_next_id++;
	snprintf(p->game, sizeof(p->game), "%s", s_family);
	return p;
}
void rbx_cmd_remove(int i)
{
	if (i < 0 || i >= g_settings.ncmd)
		return;
	memmove(&g_settings.cmd[i], &g_settings.cmd[i + 1], (size_t)(g_settings.ncmd - i - 1) * sizeof(rbx_cmd));
	g_settings.ncmd--;
	if (i < g_settings.ncmd_shown)
		g_settings.ncmd_shown--;
}
rbx_cmd *rbx_cmd_by_id(int id)
{
	for (int i = 0; id > 0 && i < g_settings.ncmd; i++)
		if (g_settings.cmd[i].id == id)
			return &g_settings.cmd[i];
	return NULL;
}
static int read_cmd(const char *key, const char *val)
{
	const char *num = !strncmp(key, "cmdname", 7) ? key + 7 : !strncmp(key, "cmdseq", 6) ? key + 6 :
		!strncmp(key, "cmdfr", 5) ? key + 5 : !strncmp(key, "cmdid", 5) ? key + 5 : !strncmp(key, "cmdgame", 7) ? key + 7 : NULL;
	if (!num || num[0] < '0' || num[0] > '9')
		return 0;
	const int i = atoi(num);
	if (!cmd_grow(i + 1))
		return 1;
	rbx_cmd *c = &g_settings.cmd[i];
	if (key[3] == 'g')
		snprintf(c->game, sizeof(c->game), "%s", val);
	else if (key[3] == 'n')
		snprintf(c->name, sizeof(c->name), "%s", val);
	else if (key[3] == 's')
		snprintf(c->seq, sizeof(c->seq), "%s", val);
	else if (key[3] == 'i')
		c->id = clampi(atoi(val), 0, 1 << 30);
	else
		c->frames = clampi(atoi(val), 1, RBX_CMD_FRAMES_MAX);
	return 1;
}
static void cmd_loaded(void)   // (ids: the largest + 1 next; one without an id given a new one; each step's ticks)
{
	for (int i = 0; i < g_settings.ncmd; i++)
		rbx_cmd_fill_hold(&g_settings.cmd[i]);
	g_settings.cmd_next_id = 1;
	for (int i = 0; i < g_settings.ncmd; i++)
		if (g_settings.cmd[i].id >= g_settings.cmd_next_id)
			g_settings.cmd_next_id = g_settings.cmd[i].id + 1;
	for (int i = 0; i < g_settings.ncmd; i++)
		if (!g_settings.cmd[i].id)
			g_settings.cmd[i].id = g_settings.cmd_next_id++;
}
static void write_cmds(FILE *f)
{
	for (int i = 0; i < g_settings.ncmd; i++) {
		const rbx_cmd *c = &g_settings.cmd[i];
		fprintf(f, "cmdid%d=%d\ncmdname%d=%s\ncmdseq%d=%s\ncmdfr%d=%d\n", i, c->id, i, c->name, i, c->seq, i, c->frames);
		if (c->game[0])
			fprintf(f, "cmdgame%d=%s\n", i, c->game);
	}
}

void rbx_settings_load(void)
{
	for (int i = 0; i < RBX_PROFILES; i++) // (every device's profile from the defaults first)
		rbx_settings_default_port(i);
	fav_load();
	// If missing in the new folder, read settings from the nbbatman-only era (the next save goes to the new folder)
	FILE *f = fopen(SETTINGS_PATH, "r");
	if (!f)
		f = fopen(RBX_OLD_DATA_DIR "settings.cfg", "r");
	if (!f)
		return;
	char key[32], sval[RBX_CMD_SEQ + 8];
	parse_begin();
	while (read_kv(f, key, sizeof(key), sval, sizeof(sval))) {
		const int val = atoi(sval);
		if (read_part(key, val)) continue;
		else if (read_cmd(key, sval)) continue;
		else if (!strcmp(key, "menu_confirm")) g_settings.menu_confirm = clampi(val, 0, RBX_CONFIRM_COUNT - 1);
		else if (!strncmp(key, "hotkey", 6) && key[6] >= '0' && key[6] < '0' + RBX_HK_COUNT && !key[7]) {
			const uint32_t m = (uint32_t)strtoul(sval, NULL, 0) & RBX_HK_KEYS;
			if (__builtin_popcount(m) <= 2 && (m || key[6] != '0' + RBX_HK_MENU))   // (the menu's: never none)
				g_settings.hotkey[key[6] - '0'] = m;
		}
		else if (!strcmp(key, "last_game")) snprintf(g_settings.last_game, sizeof(g_settings.last_game), "%s", sval);
		else if (!strcmp(key, "language")) snprintf(g_settings.language, sizeof(g_settings.language), "%s", sval);
		else if (!strcmp(key, "layout")) snprintf(g_settings.layout, sizeof(g_settings.layout), "%s", sval);
		else if (!strcmp(key, "bios_neogeo")) snprintf(g_settings.bios_neogeo, sizeof(g_settings.bios_neogeo), "%s", sval);
		else if (!strcmp(key, "show_list")) g_settings.show_list = val != 0;
#ifdef RBX_ENABLE_LOG
		else if (!strcmp(key, "neon_list_gap"))
			g_settings.neon_list_gap = val < 40 ? 40 : val > 520 ? 520 : val;
		else if (!strncmp(key, "neon_list", 9) && key[9] >= '0' && key[9] <= '6' && !key[10])
			g_settings.neon_list[key[9] - '0'] = val;
#endif
		else if (!strcmp(key, "list_filter")) g_settings.list_filter = clampi(val, 0, RBX_LIST_FILTER_COUNT - 1);
		else if (!strcmp(key, "list_group")) {   // (Hardware no longer offered: Machine, user 12-05)
			g_settings.list_group = clampi(val, 0, RBX_GROUP_COUNT - 1);
			if (g_settings.list_group == RBX_GROUP_HARDWARE)
				g_settings.list_group = RBX_GROUP_MACHINE;
			if (g_settings.list_group == RBX_GROUP_GMAKER)   // (Game Maker hidden, user 12-07)
				g_settings.list_group = RBX_GROUP_MAKER;
		} else if (!strcmp(key, "list_group_own")) {
			g_settings.list_group_own = clampi(val, -1, RBX_GROUP_COUNT - 1);
			if (g_settings.list_group_own == RBX_GROUP_HARDWARE)
				g_settings.list_group_own = RBX_GROUP_MACHINE;
			if (g_settings.list_group_own == RBX_GROUP_GMAKER)
				g_settings.list_group_own = RBX_GROUP_MAKER;
		}
		else if (!strcmp(key, "list_sort")) g_settings.list_sort = clampi(val, 0, RBX_SORT_COUNT - 1);
		else if (!strcmp(key, "list_lr")) g_settings.list_lr = clampi(val, 0, RBX_LR_COUNT - 1);
		else if (!strcmp(key, "list_clones")) g_settings.list_clones = clampi(val, 0, 1);
		else if (!strcmp(key, "clone_pick")) g_settings.clone_pick = clampi(val, 0, 1);
		else if (!strcmp(key, "list_all")) g_settings.list_filter = val ? RBX_LIST_ALL : RBX_LIST_PLAYABLE; // (old two-state filter)
		else if (!strcmp(key, "theme")) g_settings.theme = clampi(val, 0, RBX_THEME_COUNT - 1);
		else if (!strcmp(key, "snd_normalize")) g_settings.snd_normalize = val != 0;
		else if (!strcmp(key, "snd_volume"))
			g_settings.snd_volume = clampi(val, 0, RBX_VOLUME_MAX) / RBX_VOLUME_STEP * RBX_VOLUME_STEP;
		else if (!strcmp(key, "theme_color")) g_settings.theme_color = clampi(val, -1, RBX_THEME_COUNT - 1);
		else if (!strcmp(key, "theme_music")) g_settings.theme_music = val != 0;
		else if (!strcmp(key, "theme_music_vol"))
			g_settings.theme_music_vol = val < 0 ? -1 : clampi(val, 0, 100) / 10 * 10;
		else if (!strcmp(key, "theme_sfx")) g_settings.theme_sfx = val != 0;
		else if (!strcmp(key, "list_marquee")) g_settings.list_marquee = clampi(val, 0, RBX_MARQUEE_COUNT - 1);
		else if (!strcmp(key, "snap_fit")) g_settings.snap_fit = clampi(val, 0, RBX_SNAPFIT_COUNT - 1);
		else if (!strcmp(key, "pad_p1")) g_settings.pad_src[0] = clampi(val, 0, RE_PAD_SRC_COUNT - 1);
		else if (!strcmp(key, "pad_p2")) g_settings.pad_src[1] = clampi(val, 0, RE_PAD_SRC_COUNT - 1);
		else if (!strcmp(key, "pad_p2_added")) g_settings.p2_added = val != 0;
		else if (!strcmp(key, "input_engine")) g_settings.input_engine = clampi(val, 0, RE_PAD_ENGINE_COUNT - 1);
		else if (!strncmp(key, "gen_", 4)) read_gen(key + 4, sval);   // (General Key Mapping)
		else if (!strncmp(key, "dip", 3)) read_dips(key, val); // (nbbatman-only era file: nbbatman's DIP)
	}
	fclose(f);
	parse_end();
	cmd_loaded();
	cmd_clear();   // (macro keys of older files: not global any more, a game family's only)
	part_get(&s_global);
	g_settings.input_engine = re_pad_engine_fit(g_settings.input_engine); // (as the Vita is: VitaControl when a list loads it)
	RBX_LOG("settings: fps %d aspect %d filter %d scan %d keys %d/%d/%d/%d last %s",
		g_settings.show_fps, g_settings.aspect, g_settings.filter, g_settings.scan_type,
		g_settings.port[0].keymap[0], g_settings.port[0].keymap[1], g_settings.port[0].keymap[2],
		g_settings.port[0].keymap[3], g_settings.last_game);
}

static void game_path(char *buf, int len)
{
	snprintf(buf, len, GAME_CFG_DIR "%s.cfg", s_game);
}

void rbx_settings_touch_follow(int keep)
{
	char p[96];
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_touch.cfg", s_game);
	rbx_touch_select(s_game[0] && s_game_on ? p : NULL, keep);
}

// a game's own controls: the ports' lines and the touch buttons' on / shown (keyver first, as in the global file)
static int keys_load(void)
{
	char p[96], key[32], sval[32];
	keys_path(p, sizeof(p));
	FILE *f = fopen(p, "r");
	if (!f)
		return 0;
	parse_begin();
	while (read_kv(f, key, sizeof(key), sval, sizeof(sval))) {
		const int val = atoi(sval);
		if (!strcmp(key, "keyver")) s_keyver = val;
		else if (!strcmp(key, "touch_keys")) g_settings.touch_keys = val != 0;
		else if (!strcmp(key, "touch_show")) g_settings.touch_show = val != 0;
		else if (!read_aim(key, val) && !read_rear(key, val)) read_port(key, val);
	}
	fclose(f);
	parse_end();
	RBX_LOG("settings: game controls %s", p);
	return 1;
}
// a game's controls to <set>_keys.cfg: once it has its own, or they differ from the global ones and its board's
// (force: always)
static void keys_save(int force)
{
	if (!s_game[0] || !(force || s_keys_on || keys_differ()))
		return;
	char p[96];
	keys_path(p, sizeof(p));
	FILE *f = fopen(p, "w");
	if (!f) {
		RBX_LOG("settings: game controls save failed %s", p);
		return;
	}
	fprintf(f, "keyver=5\n");
	write_ports(f, g_settings.port, g_settings.touch_keys, g_settings.touch_show, &g_settings.rear, g_settings.aim);
	fclose(f);
	s_keys_on = 1;
}

// the game family's set (macro keys): up the clones' parents while the parent is one of our games (a BIOS is not)
static void family_find(const char *set)
{
	snprintf(s_family, sizeof(s_family), "%s", set);
	for (int d = 0; d < 4; d++) {
		const int i = rbx_game_find(s_family);
		const char *par = i >= 0 ? rbx_game_parent(i) : NULL;
		if (!par || !par[0] || strlen(par) >= sizeof(s_family) || rbx_game_find(par) < 0 || !strcmp(par, s_family))
			break;
		snprintf(s_family, sizeof(s_family), "%s", par);
	}
}
// the board's name for its file: rbx_game_board lowercase, letters and digits kept, '_' for each run of the rest
static void board_find(const char *set)
{
	s_board[0] = 0;
	s_board_name = "";
	const int i = rbx_game_find(set);
	const char *b = i >= 0 ? rbx_game_board(i) : NULL;
	if (!b)
		return;
	s_board_name = b;
	int n = 0;
	for (; *b && n < (int)sizeof(s_board) - 1; b++) {
		char c = *b;
		if (c >= 'A' && c <= 'Z')
			c += 'a' - 'A';
		if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))
			s_board[n++] = c;
		else if (n && s_board[n - 1] != '_')
			s_board[n++] = '_';
	}
	while (n && s_board[n - 1] == '_')
		n--;
	s_board[n] = 0;
}
// a settings file over the values in use (a game's or a board's: read_part lines). 1 if present
static int part_load(const char *path)
{
	FILE *f = fopen(path, "r");
	if (!f)
		return 0;
	char key[32], sval[32];
	parse_begin();
	while (read_kv(f, key, sizeof(key), sval, sizeof(sval)))
		read_part(key, atoi(sval));
	fclose(f);
	parse_end();
	RBX_LOG("settings: %s", path);
	return 1;
}
// older macros (no game) on the keys of any family's macro file: that family's (the folder read once, while there
// are such macros); returns how many were given a family
static int legacy_owners(void)
{
	static int done;
	int any = 0, took = 0;
	for (int i = 0; i < g_settings.ncmd && !any; i++)
		any = !g_settings.cmd[i].game[0];
	if (done || !any)
		return 0;
	done = 1;
	const SceUID d = sceIoDopen(GAME_CFG_DIR);
	if (d < 0)
		return 0;
	SceIoDirent e;
	while (sceIoDread(d, &e) > 0) {
		const size_t n = strlen(e.d_name), sl = sizeof("_macro.cfg") - 1;
		if (n <= sl || n - sl >= 16 || strcmp(e.d_name + n - sl, "_macro.cfg"))
			continue;
		char fam[16], p[128], key[32], sval[32];
		snprintf(fam, sizeof(fam), "%.*s", (int)(n - sl), e.d_name);
		snprintf(p, sizeof(p), GAME_CFG_DIR "%s", e.d_name);
		FILE *f = fopen(p, "r");
		if (!f)
			continue;
		while (read_kv(f, key, sizeof(key), sval, sizeof(sval))) {
			const char *dot = strchr(key, '.');
			rbx_cmd *c = !strncmp(dot ? dot + 1 : key, "cmd_", 4) ? rbx_cmd_by_id(atoi(sval)) : NULL;
			if (c && !c->game[0]) {
				snprintf(c->game, sizeof(c->game), "%s", fam);
				took++;
			}
		}
		fclose(f);
	}
	sceIoDclose(d);
	return took;
}
// the family's macro keys. Without its file the ones in use stay (an older <set>_keys.cfg's: written to the family's
// file at the next save)
static void macro_load(void)
{
	if (!s_family[0])
		return;
	char p[96], key[32], sval[32];
	macro_path(p, sizeof(p));
	FILE *f = fopen(p, "r");
	if (!f)
		return;
	cmd_clear();
	while (read_kv(f, key, sizeof(key), sval, sizeof(sval))) {
		const char *dot = strchr(key, '.');
		if (!strncmp(dot ? dot + 1 : key, "cmd_", 4))
			read_port(key, atoi(sval));
	}
	fclose(f);
	RBX_LOG("settings: macro keys %s", p);
	// an older macro (made before macros had a game) on one of this family's keys: this family's from now on
	int took = 0;
	for (int i = 0; i < RBX_PROFILES; i++)
		for (int k = 0; k < RBX_KEY_COUNT; k++) {
			rbx_cmd *c = g_settings.port[i].cmdk[k] ? rbx_cmd_by_id(g_settings.port[i].cmdk[k]) : NULL;
			if (c && !c->game[0]) {
				snprintf(c->game, sizeof(c->game), "%s", s_family);
				took++;
			}
		}
	if (took) {
		RBX_LOG("settings: %d older macros now %s's", took, s_family);
		rbx_settings_save();
	}
}
// the family's macro keys to its file (removed when there are none)
static void macro_save(void)
{
	if (!s_game[0] || !s_family[0])
		return;
	char p[96];
	macro_path(p, sizeof(p));
	int any = 0;
	for (int i = 0; i < RBX_PROFILES && !any; i++)
		for (int k = 0; k < RBX_KEY_COUNT && !any; k++)
			any = s_combo_keys[k] && g_settings.port[i].cmdk[k];
	if (!any) {
		sceIoRemove(p);
		return;
	}
	sceIoMkdir(GAME_CFG_DIR, 0777);
	FILE *f = fopen(p, "w");
	if (!f) {
		RBX_LOG("settings: macro keys save failed %s", p);
		return;
	}
	for (int i = 0; i < RBX_PROFILES; i++)
		for (int k = 0; k < RBX_KEY_COUNT; k++)
			if (s_combo_keys[k] && g_settings.port[i].cmdk[k])
				fprintf(f, "%s.cmd_%s=%d\n", re_pad_profile_key(i), s_combo_keys[k], g_settings.port[i].cmdk[k]);
	fclose(f);
}
// the values of the current game: global, its board's, its own settings, its own controls, then its family's macro keys
static void game_apply(void)
{
	char p[128];
	part_set(&s_global);   // (no macro keys)
	s_game_on = s_keys_on = 0;
	board_path(p, sizeof(p));
	s_board_on = s_board[0] && part_load(p);
	if (s_board_on) {
		cmd_clear();
		part_get(&s_base);
	}
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_game.cfg", s_game);
	s_game_on = part_load(p);
	cmd_clear();   // (macro keys: from the game's controls file only, the old place)
	// its own controls over them (a <set>_game.cfg from before <set>_keys.cfg keeps its controls: written to
	// <set>_keys.cfg at the next save)
	s_keys_on = keys_load();
	macro_load();
	if (legacy_owners()) {
		RBX_LOG("settings: older macros given the families whose keys play them");
		rbx_settings_save();
	}
	rbx_cmd_view();
}

void rbx_settings_load_game(const char *set)
{
	char p[96];
	// Per-game settings and controls: back to the global values first (the previous game's own ones dropped), then
	// this game's board's and its own if present
	if (!s_game_on && !s_board_on)
		global_take();   // (the display values in use are the global ones; the controls kept from s_global)
	snprintf(s_game, sizeof(s_game), "%s", set);
	family_find(set);
	board_find(set);
	snprintf(g_settings.last_game, sizeof(g_settings.last_game), "%s", set);
	g_settings.screen_sel = g_settings.crop = 0;   // (the game's view: its own file only)
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_view.cfg", s_game);
	FILE *vf = fopen(p, "r");
	if (vf) {
		char key[32], sval[32];
		while (read_kv(vf, key, sizeof(key), sval, sizeof(sval))) {
			if (!strcmp(key, "screen")) g_settings.screen_sel = clampi(atoi(sval), 0, 8);
			else if (!strcmp(key, "crop")) g_settings.crop = clampi(atoi(sval), 0, RBX_CROP_STEPS - 1);
		}
		fclose(vf);
	}
	game_apply();
	RBX_LOG("settings: game %s family %s board %s (%d) own %d keys %d", s_game, s_family, s_board, s_board_on,
		s_game_on, s_keys_on);
	rbx_settings_touch_follow(0); // (the game's touch layout with its settings, else the global one)
	game_path(p, sizeof(p));
	FILE *f = fopen(p, "r");
	if (!f) {
		// No per-game file: nbbatman family keeps current values (default 157/247 or from the old settings file), other games use driver defaults
		if (strncmp(set, "nbbatman", 8) != 0)
			g_settings.dip_count = 0;
		return;
	}
	g_settings.dip_count = 0;
	char key[32], sval[32];
	while (read_kv(f, key, sizeof(key), sval, sizeof(sval)))
		read_dips(key, atoi(sval));
	fclose(f);
}

// the board's settings: the values in use (controls: the board's own, ctrl = 0, or the ones in use)
static int board_write(int ctrl)
{
	char p[128];
	board_path(p, sizeof(p));
	sceIoMkdir(GAME_CFG_DIR, 0777);
	FILE *f = fopen(p, "w");
	if (!f) {
		RBX_LOG("settings: board save failed %s", p);
		return 0;
	}
	game_part *g = &s_base;
	static game_part keep;
	keep = *g;
	part_get(g);
	if (!ctrl) {
		memcpy(g->port, keep.port, sizeof(g->port));
		g->touch_keys = keep.touch_keys;
		g->touch_show = keep.touch_show;
		g->rear = keep.rear;
		memcpy(g->aim, keep.aim, sizeof(g->aim));
	}
	for (int i = 0; i < RBX_PROFILES; i++)
		memset(g->port[i].cmdk, 0, sizeof(g->port[i].cmdk));
	write_part(f, g, 1);
	fclose(f);
	return 1;
}

void rbx_settings_save(void)
{
	FILE *f = fopen(SETTINGS_PATH, "w");
	if (!f) {
		RBX_LOG("settings: save failed %s", SETTINGS_PATH);
		return;
	}
	// While per-game settings are on, those items go to the per-game file (below); the global file keeps the global values.
	// While a game is loaded its controls go to its own file (keys_save below): the global file keeps the global ones
	global_take();
	write_part(f, &s_global, 1);
	fprintf(f, "menu_confirm=%d\n", g_settings.menu_confirm);
	for (int i = 0; i < RBX_HK_COUNT; i++)
		fprintf(f, "hotkey%d=0x%x\n", i, (unsigned)g_settings.hotkey[i]);
	// Cheats (start stage, infinite health) are not saved: every launch starts with them off
	if (g_settings.last_game[0])
		fprintf(f, "last_game=%s\n", g_settings.last_game);
	if (g_settings.show_list)
		fprintf(f, "show_list=1\n");
	fprintf(f, "list_filter=%d\nlist_group=%d\nlist_group_own=%d\ntheme=%d\n", g_settings.list_filter, g_settings.list_group,
	        g_settings.list_group_own, g_settings.theme);
	if (g_settings.list_sort)
		fprintf(f, "list_sort=%d\n", g_settings.list_sort);
	if (g_settings.list_lr)
		fprintf(f, "list_lr=%d\n", g_settings.list_lr);
	if (g_settings.list_clones)
		fprintf(f, "list_clones=1\n");
	if (!g_settings.clone_pick)
		fprintf(f, "clone_pick=0\n");
	fprintf(f, "snd_normalize=%d\nsnd_volume=%d\n", g_settings.snd_normalize, g_settings.snd_volume);
	if (g_settings.theme_color >= 0)
		fprintf(f, "theme_color=%d\n", g_settings.theme_color);
	fprintf(f, "theme_music=%d\ntheme_music_vol=%d\ntheme_sfx=%d\nlist_marquee=%d\nsnap_fit=%d\n", g_settings.theme_music,
		g_settings.theme_music_vol, g_settings.theme_sfx, g_settings.list_marquee, g_settings.snap_fit);
#ifdef RBX_ENABLE_LOG
	for (int k = 0; k < 7; k++)
		fprintf(f, "neon_list%d=%d\n", k, g_settings.neon_list[k]);
	fprintf(f, "neon_list_gap=%d\n", g_settings.neon_list_gap);
#endif
	fprintf(f, "language=%s\n", g_settings.language);
	write_cmds(f);
	if (g_settings.bios_neogeo[0])
		fprintf(f, "bios_neogeo=%s\n", g_settings.bios_neogeo);
	if (g_settings.layout[0])
		fprintf(f, "layout=%s\n", g_settings.layout);
	fprintf(f, "pad_p1=%d\npad_p2=%d\ninput_engine=%d\n", g_settings.pad_src[0], g_settings.pad_src[1], g_settings.input_engine);
	fprintf(f, "pad_p2_added=%d\n", g_settings.p2_added);
	write_gen(f);
	fclose(f);
	if (!s_game[0])
		return;
	if (s_game_on)
		rbx_settings_save_game();   // (its controls too)
	else {
		if (s_board_on)
			board_write(0);   // (the board's settings in use: kept there, as a game's are in its own file)
		keys_save(0);
	}
	macro_save();
	char p[96];
	game_path(p, sizeof(p));
	f = fopen(p, "w");
	if (!f)
		return;
	fprintf(f, "dip_count=%d\n", g_settings.dip_count);
	for (int i = 0; i < g_settings.dip_count; i++)
		fprintf(f, "dip%d=%d\n", i, g_settings.dip[i]);
	fclose(f);
}

int rbx_settings_has_game(void)
{
	return s_game_on;
}

int rbx_settings_has_keys(void)
{
	return s_game[0] && s_keys_on;
}

void rbx_settings_save_view(void)
{
	if (!s_game[0])
		return;
	char p[96];
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_view.cfg", s_game);
	if (!g_settings.screen_sel && !g_settings.crop) {
		sceIoRemove(p);
		return;
	}
	sceIoMkdir(GAME_CFG_DIR, 0777);
	FILE *f = fopen(p, "w");
	if (!f)
		return;
	fprintf(f, "screen=%d\ncrop=%d\n", g_settings.screen_sel, g_settings.crop);
	fclose(f);
}

void rbx_settings_use_global(void)
{
	if (!s_game_on)
		global_take();   // (display values in use kept as the global ones; a game's own controls are not)
	part_set(&s_global); // (the global controls back, the game's own ones or not; no macro keys)
	s_game_on = s_keys_on = s_board_on = 0;
	s_game[0] = s_family[0] = s_board[0] = 0;
	s_board_name = ""; // (no per-game files written until the next rbx_settings_load_game)
	rbx_settings_touch_follow(0);
}

int rbx_settings_keys_global(void)
{
	if (!s_game[0])
		return 0;
	char p[96];
	keys_path(p, sizeof(p));
	remove(p);   // (none yet: the controls changed in this menu only)
	s_keys_on = 0;
	keys_restore();
	if (s_game_on)
		rbx_settings_save_game();   // (a <set>_game.cfg from before <set>_keys.cfg: written again without its controls)
	return 1;
}

int rbx_settings_save_game(void)
{
	if (!s_game[0])
		return 0;
	char p[96];
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_game.cfg", s_game);
	FILE *f = fopen(p, "w");
	if (!f) {
		RBX_LOG("settings: game save failed %s", p);
		return 0;
	}
	game_part g;
	part_get(&g);
	write_part(f, &g, 0);   // (its controls: <set>_keys.cfg)
	fclose(f);
	keys_save(0);
	macro_save();
	if (!s_game_on) {
		s_game_on = 1;
		rbx_settings_touch_follow(1); // (the touch layout now is the game's too)
	}
	return 1;
}

int rbx_settings_delete_game(void)
{
	if (!s_game[0] || !s_game_on)
		return 0;
	char p[96];
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_game.cfg", s_game);
	if (remove(p) != 0) {
		RBX_LOG("settings: game delete failed %s", p);
		return 0;
	}
	s_game_on = s_keys_on = 0;
	snprintf(p, sizeof(p), GAME_CFG_DIR "%s_touch.cfg", s_game);
	remove(p);
	keys_path(p, sizeof(p));
	remove(p);
	part_set_cmd(base_part()); // (straight to the global values and the board's, the controls too; macro keys kept)
	rbx_settings_touch_follow(0);
	return 1;
}

int rbx_settings_has_board(void)
{
	return s_game[0] && s_board_on;
}

int rbx_settings_save_board(void)
{
	if (!s_game[0] || !s_board[0] || !board_write(1))
		return 0;
	s_board_on = 1;
	return 1;
}

int rbx_settings_delete_board(void)
{
	if (!s_game[0] || !s_board_on)
		return 0;
	// the game's own files first (they stay over the global values)
	if (s_game_on)
		rbx_settings_save_game();
	else
		keys_save(0);
	macro_save();
	char p[128];
	board_path(p, sizeof(p));
	if (remove(p) != 0) {
		RBX_LOG("settings: board delete failed %s", p);
		return 0;
	}
	s_board_on = 0;
	game_apply();
	return 1;
}

const char *rbx_settings_board_name(void)
{
	return s_game[0] ? s_board_name : "";
}
