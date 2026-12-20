#ifndef RBX_FRONTEND_SETTINGS_H
#define RBX_FRONTEND_SETTINGS_H

#include <stdint.h>
#include "frontend/command.h"

// the shortcut keys: open the menu, quick save, quick load
enum { RBX_HK_MENU, RBX_HK_SAVE, RBX_HK_LOAD, RBX_HK_COUNT };
// the buttons a shortcut can use (the Vita's: d-pad, face buttons, L, R, SELECT, START)
#define RBX_HK_KEYS 0x0000F3F9u

// User settings (changed in the options screen, saved to ux0:data/rebox/settings.cfg; per-game DIP in <set>.cfg)

enum {
	RBX_ASPECT_4_3,      // 4:3 fitted to 544 height (default)
	RBX_ASPECT_FULL,     // stretched to 960x544
	RBX_ASPECT_INT2X,    // integer: the largest whole-number scale that fits (usually 2x, 640x480)
	RBX_ASPECT_WIDE,     // 14:9 (as ReST-V, user 11-23): half of 4:3's side bars filled; last so saved values keep
	                     // their meaning, shown second (menu.c s_aspect_order)
	RBX_ASPECT_COUNT
};

enum {
	RBX_FILTER_LINEAR,   // smooth (default)
	RBX_FILTER_POINT,    // sharp
	RBX_FILTER_COUNT
};

// Scanline types. CRT types follow game lines (240), PX types draw evenly at screen-pixel spacing
enum {
	RBX_SCAN_OFF,
	RBX_SCAN_CRT_SOFT,   // darken game line borders with a soft curve (linear filter)
	RBX_SCAN_CRT_SHARP,  // darken the lower half of each game line
	RBX_SCAN_PX2,        // 1 line every 2 screen pixels
	RBX_SCAN_PX3,        // 1 line every 3 pixels
	RBX_SCAN_PX4,        // 1 line every 4 pixels
	RBX_SCAN_GRID,       // thin lines between game lines and columns (a CRT mask, issue #33)
	RBX_SCAN_COUNT
};

enum { RBX_SCAN_LIGHT, RBX_SCAN_MEDIUM, RBX_SCAN_HEAVY, RBX_SCAN_STRENGTH_COUNT };

// Margin outside the game screen (4:3 / Integer 2x). Artwork: the user's artwork/<set>.png, else the app's blank artwork
enum { RBX_BORDER_BLACK, RBX_BORDER_ARTWORK, RBX_BORDER_COLOR, RBX_BORDER_MARQUEE, RBX_BORDER_COUNT };   // (ARTWORK: "Graphic")
// Screen rotation: Auto = vertical games upright on the landscape screen; Off = the game's buffer as it is; Vertical L / R =
// upright with the Vita turned left (right edge up) / right (left edge up), directions turned with it
enum { RBX_ROT_AUTO, RBX_ROT_OFF, RBX_ROT_VL, RBX_ROT_VR, RBX_ROT_COUNT };
// Display > Frame buffer (ADR-195): the emulation may run one frame ahead of the display (input about 17 ms later).
// Auto = on for the Cave CV1000 games, off for the others (present.c rbx_present_wanted)
enum { RBX_FRAMEBUF_AUTO, RBX_FRAMEBUF_OFF, RBX_FRAMEBUF_ONE, RBX_FRAMEBUF_COUNT };
// Display > Frame skip: frames run but not drawn. Auto = only when the loop fell behind the display; 1 / 2 = every
// 2nd / 3rd frame drawn (and the catch-up of Auto)
enum { RBX_FSKIP_OFF, RBX_FSKIP_AUTO, RBX_FSKIP_1, RBX_FSKIP_2, RBX_FSKIP_COUNT };
// Menu colour theme (global; Graphite is the ReBOX default, Red ReSys12's, Blue ReST-V's)
enum { RBX_THEME_RED, RBX_THEME_BLUE, RBX_THEME_GREEN, RBX_THEME_PURPLE, RBX_THEME_ORANGE, RBX_THEME_GRAPHITE, RBX_THEME_PINK, RBX_THEME_COUNT };
// A stick direction, and what it presses: nothing, a lever direction (order of RBX_SDIR_*), game buttons 1-6, coin, start
enum { RBX_SDIR_UP, RBX_SDIR_DOWN, RBX_SDIR_LEFT, RBX_SDIR_RIGHT, RBX_SDIR_COUNT };
enum { RBX_STGT_NONE, RBX_STGT_UP, RBX_STGT_DOWN, RBX_STGT_LEFT, RBX_STGT_RIGHT, RBX_STGT_B1, RBX_STGT_B6 = RBX_STGT_B1 + 5,
	RBX_STGT_COIN, RBX_STGT_START, RBX_STGT_COUNT };
enum { RBX_BCOL_NAVY, RBX_BCOL_GRAY, RBX_BCOL_MAROON, RBX_BCOL_GREEN, RBX_BCOL_PURPLE, RBX_BCOL_BRICK,
       RBX_BCOL_BLACK, RBX_BCOL_CHARCOAL, RBX_BCOL_SILVER, RBX_BCOL_WHITE, RBX_BCOL_BLUE, RBX_BCOL_SKY, RBX_BCOL_TEAL,
       RBX_BCOL_OLIVE, RBX_BCOL_FOREST, RBX_BCOL_BROWN, RBX_BCOL_ORANGE, RBX_BCOL_GOLD, RBX_BCOL_RED, RBX_BCOL_WINE,
       RBX_BCOL_PINK, RBX_BCOL_INDIGO, RBX_BCOL_COUNT };   // (new ones at the end: the saved numbers stay)

#define RBX_VOLUME_MAX 200
#define RBX_VOLUME_STEP 10

// Options screen confirm button (the other one is back)
enum { RBX_CONFIRM_CROSS, RBX_CONFIRM_CIRCLE, RBX_CONFIRM_COUNT };

// Mappable game buttons
enum {
	RBX_ACT_ATTACK,      // game button 1 (nbbatman attack)
	RBX_ACT_JUMP,        // game button 2 (nbbatman jump)
	RBX_ACT_COIN,
	RBX_ACT_START,
	RBX_ACT_B3, RBX_ACT_B4, RBX_ACT_B5, RBX_ACT_B6, // game buttons 3-6 (shown in the menu only if the game uses them, RBX_KEY_NONE allowed)
	// a twin-stick game's second joystick (Smash TV's fire; shown in the menu only for such games, the right stick at first)
	RBX_ACT_R_UP, RBX_ACT_R_DOWN, RBX_ACT_R_LEFT, RBX_ACT_R_RIGHT,
	// a player's pedals pressed fully (MAME IPT_PEDAL .. PEDAL3; shown in the menu only for the player's pedals of the
	// running game, no key at first: user 12-03, a player's control, not a general input)
	RBX_ACT_PEDAL1, RBX_ACT_PEDAL2, RBX_ACT_PEDAL3,
	RBX_ACT_COUNT
};

// Selectable Vita buttons (cycled left/right in the options screen)
enum {
	RBX_KEY_CROSS, RBX_KEY_CIRCLE, RBX_KEY_SQUARE, RBX_KEY_TRIANGLE,
	RBX_KEY_L, RBX_KEY_R, RBX_KEY_SELECT, RBX_KEY_START,
	RBX_KEY_L2, RBX_KEY_R2, RBX_KEY_L3, RBX_KEY_R3, // (a controller's; settings before them: keyver < 2, None was 8)
	// the sticks' directions (settings before them: keyver < 4, None was 12)
	RBX_KEY_LUP, RBX_KEY_LDOWN, RBX_KEY_LLEFT, RBX_KEY_LRIGHT, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT,
	// a whole stick, any direction: no single press gives it, so it is only stepped to (settings before: keyver < 5, None was 20)
	RBX_KEY_LANY, RBX_KEY_RANY,
	RBX_KEY_COUNT
};
// their bits among the buttons (bits SCE_CTRL_* and RE_PAD_* leave free; masked out of what a pad reports)
#define RBX_STICK_BITS_L 0x00C60000u
#define RBX_STICK_BITS_R 0xF0000000u
#define RBX_STICK_BITS (RBX_STICK_BITS_L | RBX_STICK_BITS_R)
#define RBX_KEY_EXTRA 3 // keys an action can have besides its first

// Turbo: one Vita button (RBX_KEY_NONE = off) fires one game button (1..RBX_TURBO_BUTTONS)
#define RBX_KEY_NONE RBX_KEY_COUNT
// Combo keys: a Vita button (Cross, Circle, Square, Triangle, L, R = RBX_KEY_CROSS..RBX_KEY_R) can act as two other Vita
// buttons pressed together. combo[key] = bit mask (1 << RBX_KEY_*) of those two, 0 = normal
#define RBX_COMBO_KEYS 6
// keys that can be combo keys and macro keys: those six, a controller's L2 / R2 / L3 / R3, Select, Start and the sticks'
// directions (issue #51)
#define RBX_COMBO_SRC 20
// the d-pad's directions as keys a combo presses (not keys an action is mapped to: no settings value, past RBX_KEY_NONE;
// rbx_key_mask gives their SCE_CTRL_* bits)
enum { RBX_KEY_DUP = RBX_KEY_COUNT + 1, RBX_KEY_DDOWN, RBX_KEY_DLEFT, RBX_KEY_DRIGHT, RBX_KEY_ALL };
// the d-pad's diagonals in the key lists: two of those directions (rbx_key_bits), never a bit of their own
enum { RBX_KEY_DUL = RBX_KEY_ALL, RBX_KEY_DUR, RBX_KEY_DDL, RBX_KEY_DDR, RBX_KEY_PICKS };
// keys a combo can press: the combo keys, then the d-pad
#define RBX_COMBO_TGT (RBX_COMBO_SRC + 4)
#define RBX_TURBO_BUTTONS 6
enum { RBX_TURBO_FAST, RBX_TURBO_MEDIUM, RBX_TURBO_SLOW, RBX_TURBO_SPEED_COUNT };

#define RBX_DIP_BYTES_MAX 8
#define RBX_PROFILES 13 // re_pad's RE_PAD_PROFILES: the keys belong to a device (Vita, each kind of controller)
#define RBX_PORTS 2 // players with their own controls (Port 1 = 1P, Port 2 = 2P)

// one player's controls (Controls > Port N Controls; RetroArch style)
typedef struct {
	int keymap[RBX_ACT_COUNT];          // RBX_KEY_*
	int keyx[RBX_ACT_COUNT][RBX_KEY_EXTRA]; // more keys for the same action, from the first; RBX_KEY_NONE: no more
	int smap[2][RBX_SDIR_COUNT];        // RBX_STGT_*: what each direction of the left (0) and right (1) stick presses
	int turbo_key;                      // RBX_KEY_* or RBX_KEY_NONE (off)
	int turbo_btn;                      // game button fired by turbo, 1..RBX_TURBO_BUTTONS
	int turbo_speed;                    // RBX_TURBO_FAST..SLOW
	int combo[RBX_KEY_COUNT];          // combo keys (see RBX_COMBO_KEYS)
	int cmdk[RBX_KEY_COUNT];           // command keys (issue #51): a key's command by its id (command.h), 0 none
} rbx_port;

// Rear touch pad (Controls > Touch controls): on or off (its areas: touch.h, edited in the touch layout editor)
typedef struct {
	int on;
} rbx_rear_cfg;

// General Key Mapping (MAME's general inputs: the cabinet's test / service switches, tilt, throttle ..., rbx_core.h
// RBX_GEN_*): a key, or two keys pressed together, of one device (re_pad profile: the Vita, a kind of controller).
// Global only (settings.cfg gen_<rbx_general_id>=<profile key>:<key>[+<key>], its more keys gen_<id>.<n>=...)
#define RBX_GEN_MAX 32
#define RBX_GEN_KEYS 4   // a general input's keys: its first, then up to three more (any of them works; more ones packed)
typedef struct {
	int prof;        // re_pad profile (0 = the Vita's own controls)
	uint32_t keys;   // 1 << RBX_KEY_* of its one or two keys (0 = no key)
} rbx_gen_key;

// Light gun / wheel / lever controls, each player's (1P / 2P Controller > Gun, Wheel, Lever: shown only for a game that
// has one; ReSys12's, ADR-425, ADR-426). Part of the controls (settings.cfg, a game's <set>_keys.cfg); a file without them keeps the defaults
enum { RBX_AIM_LEFT, RBX_AIM_RIGHT, RBX_AIM_STICK_COUNT };     // the stick that aims / steers / moves the lever
enum { RBX_AIM_POSITION, RBX_AIM_MOVE, RBX_AIM_MODE_COUNT };   // stick position = screen position, or the stick moves it
typedef struct {
	int aim_stick;     // RBX_AIM_LEFT / RIGHT
	int aim_mode;      // RBX_AIM_POSITION / MOVE
	int gun_sens;      // 1..10 (10: at once)
	int crosshair;     // the crosshair shown
	int touch_gun;     // the front touch aims and fires
	int gun_fire;      // RBX_KEY_* (or RBX_KEY_NONE): the trigger (the game's button 1)
	int gun_reload;    // RBX_KEY_* (or RBX_KEY_NONE): a shot off the screen
	int wheel_stick;   // RBX_AIM_LEFT / RIGHT (the d-pad steers too)
	int lever_stick;   // RBX_AIM_LEFT / RIGHT (the d-pad moves it too)
} rbx_aim_cfg;
void rbx_settings_default_aim(rbx_aim_cfg *a);

// Game list grouping (options): the left column by machine (board, under the maker tabs), year, genre or publisher; All: no
// groups, the games over the whole width
// (HARDWARE: every maker's machines in one column, no maker tabs; after ALL: the saved numbers stay)
// (MAKER, user 12-06: the maker's games of every board together, the list file's tab: SNK's Neo Geo, SNK 68k ... in one
// group; numbered after HARDWARE so the saved numbers stay; shown "Board Maker" since GMAKER)
// (GMAKER, user 12-06: the game's own maker as the tabs (the list entry's publisher, cleaned), its games' boards in the
// left column: Cave's tab with PGM, CV1000, Cave ...; makers with few games in one "Others" tab)
// (RATING, issue #45: the games by their rating, ratings.h; best first, the ones without last)
enum { RBX_GROUP_MACHINE, RBX_GROUP_YEAR, RBX_GROUP_GENRE, RBX_GROUP_PUBLISHER, RBX_GROUP_ALL, RBX_GROUP_HARDWARE,
	RBX_GROUP_MAKER, RBX_GROUP_GMAKER, RBX_GROUP_RATING, RBX_GROUP_COUNT };
// (user 12-05: Hardware was the machines without the maker tabs, the same groups as Machine: no longer offered; a saved
// Hardware, or a theme's, reads as Machine. Its number kept for the settings files)
enum { RBX_SORT_AZ, RBX_SORT_ZA, RBX_SORT_RATING, RBX_SORT_COUNT };   // (list_sort; the saved numbers stay)
enum { RBX_LR_PAGE, RBX_LR_LETTER, RBX_LR_COUNT };   // (list_lr: L/R in the game list)
#define RBX_GROUP_SHOWN 7   // (the groupings offered, in the options' order: menu.c s_group_order)
// Game list filter (SELECT cycles in this order)
enum { RBX_LIST_PLAYABLE, RBX_LIST_ALL, RBX_LIST_FAVORITES, RBX_LIST_FILTER_COUNT };

typedef struct {
	int show_fps;
	int aspect;
	int filter;
	int scan_type;                      // RBX_SCAN_*
	int scan_strength;                  // RBX_SCAN_LIGHT..HEAVY
	int art_opacity;                    // the MAME artwork (bezel): 0 Off (opaque), k: (10 - k) x 10% (issue #33, OLED burn-in)
	int border;                         // RBX_BORDER_*
	int border_color;                   // RBX_BCOL_*
	int menu_confirm;                   // RBX_CONFIRM_*
	uint32_t hotkey[RBX_HK_COUNT];      // the shortcut keys (Settings > Shortcut keys): SCE_CTRL_* bits, one or two keys, 0 none
	int start_stage;                    // 0 = Stage 1 ~ 6 = Final (rbx_core_set_start_stage)
	rbx_port port[RBX_PROFILES]; // controls profiles: one per device (re_pad_profile), not per player
	int pad_src[RBX_PORTS];             // RE_PAD_SRC_* of each player's controller (global only; 0 = Auto)
	int input_engine;                   // RE_PAD_ENGINE_* (global only): Native or the bundled RePad plugin
	int p2_added;                       // the 2P Controller row added by hand (Controls: Add / Delete), global only
	int cheat_health;                   // 1P infinite health
	int dip_count;                      // number of saved DIP bytes (0 = driver defaults). Per-game file <set>.cfg
	uint8_t dip[RBX_DIP_BYTES_MAX];
	char language[8];                   // the menus' language (lang.h: "eng", "kor", ...)
	char bios_neogeo[16];               // the Neo Geo BIOS by MAME's name ("" / "euro" = the default; rbx_bios_set)
	char last_game[16];                 // set name of the last game played (game list cursor)
	int list_filter;                    // game list filter: RBX_LIST_*
	int list_group;                     // game list grouping: RBX_GROUP_*
	int list_group_own;                 // the user's grouping while a UI theme's is in use (-1: none; menu.c lt_apply_group)
	int list_sort;                      // RBX_SORT_*: the games by name A to Z, Z to A, or by rating                     // the groups not shown (Settings > Group tabs: every game in one list)
	int list_lr;                        // RBX_LR_*: L/R in the game list move a page, or to the previous / next letter
	int list_clones;                    // the clone sets (a parent in the list): 0 shown, 1 hidden (the search too)
	int clone_pick;                     // clones hidden: playing a parent with clones opens the clone picker (1, user 12-03)
	int show_list;                      // show the list next start even with one game (options screen Select game)
	int rotate;                         // RBX_ROT_*
	int touch_keys;                     // the touch screen buttons press their keys
	int touch_show;                     // the touch buttons are drawn over the game
	rbx_rear_cfg rear;                  // the rear touch pad's quarters (with the touch buttons: global or the game's)
	rbx_aim_cfg aim[2];                 // each player's gun / wheel / lever controls (with the controls: global or the
	                                    // game's; 1P / 2P Controller > Gun, ADR-426)
	int theme;                          // RBX_THEME_* (global only)
	char layout[32];                    // the game list's layout theme (ltheme.h: its folder's name; "" = default)
	int neon[7];                        // the neon corridor's knobs, RBX_NEON_* (neon.h; global only)
	int neon_list[7];                   // the game list's corridor (user 11-22: set apart from the games' one)
	int neon_list_gap;                  // its walls' distance (px, the middle of the screen between them)
	int frame_buffer;                   // RBX_FRAMEBUF_* (per game or global)
	int frame_skip;                     // RBX_FSKIP_* (per game or global)
	int snd_normalize;                  // Sound > Normalize: the output follows the game's level (global only)
	int snd_volume;                     // Sound > Volume, percent: 0..RBX_VOLUME_MAX step RBX_VOLUME_STEP (global only)
	rbx_gen_key gen[RBX_GEN_MAX][RBX_GEN_KEYS]; // General Key Mapping, by RBX_GEN_* and key (global only)
	rbx_cmd *cmd;                      // Controls > Commands (command.h; global only): the player's commands, ncmd of them,
	int ncmd;                          // played by the ports' command keys (rbx_cmd_add / rbx_cmd_remove / rbx_cmd_by_id)
	int cmd_next_id;
	int ncmd_shown;                    // the macros of this game's family (and older ones with none): cmd[0..ncmd_shown-1]
	// Settings > Theme (user 11-29; global only): the UI theme's music on / off and its volume (percent, step 10; -1 the
	// theme's music_volume), its cursor sound on / off, the focused title's scrolling (RBX_MARQUEE_*)
	int theme_color;   // Settings > Theme > Menu colors: -1 the theme's, else RBX_THEME_* (a theme with a palette of its own keeps it)
	int theme_music;
	int theme_music_vol;
	int theme_sfx;
	int list_marquee;
	int snap_fit;   // RBX_SNAPFIT_*: the game list's snap in its box (Settings > Theme > Snap display)
	// the running game's view (Display, in a game; always that game's alone: cfg/<set>_view.cfg, written when changed,
	// 0 for a game without it): the monitor shown of a cabinet of several (0 all, 1.. one of them), and the picture's
	// sides cut by crop_px each (as MAME's cropped view: Neo Geo's 8 px bars)
	int screen_sel;
	int crop;
} rbx_settings;
#define RBX_CROP_STEPS 5   // (Crop: off, 4, 8, 12, 16 px a side)
#define RBX_CROP_PX(i) ((i) * 4)
enum { RBX_MARQUEE_THEME, RBX_MARQUEE_ON, RBX_MARQUEE_OFF, RBX_MARQUEE_COUNT };   // (Title scrolling: the theme's, on, off)
// (Snap display: as the theme sets it, its own size, filling the box (cut), filling it (out of shape), all of it in the box)
enum { RBX_SNAPFIT_THEME, RBX_SNAPFIT_ORIGINAL, RBX_SNAPFIT_ZOOM, RBX_SNAPFIT_STRETCH, RBX_SNAPFIT_FIT, RBX_SNAPFIT_COUNT };

extern rbx_settings g_settings;

// Settings folder (ux0:data/rebox/). App-wide settings.cfg, per-game DIP <set>.cfg
#define RBX_DATA_DIR "ux0:data/rebox/"
#define RBX_OLD_DATA_DIR "ux0:data/nbbatman/" // folder from the nbbatman-only era (settings/ROMs carried over)
#define RBX_M92_DATA_DIR "ux0:data/m92arcade" // folder from the "M92 Arcade" era: renamed to RBX_DATA_DIR on first start
void rbx_settings_move_game_files(void);   // (at start: older games' .cfg files to cfg/)
void rbx_settings_load(void);
void rbx_settings_save(void);
// After picking a game: its DIP (if none, 157/247 for the nbbatman family, driver defaults for other games)
void rbx_settings_load_game(const char *set);
// Per-game settings (<set>_game.cfg: display, filter, scanlines, margin, FPS; its controls in <set>_keys.cfg). If present, rbx_settings_load_game
// overlays them on the global settings. While active, rbx_settings_save writes those items only to that file and keeps global values in the global file
int rbx_settings_has_game(void);     // current game has its own settings
void rbx_settings_save_view(void);   // the game's view (screen_sel, crop) to cfg/<set>_view.cfg (removed when both 0)
int rbx_settings_save_game(void);    // save current values as this game's settings (global file untouched). 1 on success
int rbx_settings_delete_game(void);  // delete per-game settings and revert to global values. 1 on success
// Game list options: drop the current game's settings and controls (if any; the global controls back in use) so menus edit
// and rbx_settings_save writes only the global values. The next rbx_settings_load_game applies that game's files again
void rbx_settings_use_global(void);
// A game's own controls (cfg/<set>_keys.cfg: every device's ports, the touch buttons on / shown; issue #25). While a game
// is loaded rbx_settings_save writes its controls there (once they differ from the global ones) and keeps the global
// controls in settings.cfg; rbx_settings_load_game reads it after <set>_game.cfg (whose controls, from older versions,
// it overrides). Delete game settings removes it too
int rbx_settings_has_keys(void);     // the current game has its own controls file
int rbx_settings_keys_global(void);  // delete the game's controls file, the global controls back in use. 1 in a game
// A board's settings (cfg/board_<board>.cfg, <board> from rbx_game_board: what a game's settings hold and the controls)
// for every game of that board, read after the global settings and before the game's own files. While they apply and
// the game has none of its own, rbx_settings_save writes the display values to it (the global file keeps the global ones)
int rbx_settings_has_board(void);     // the current game's board has its settings file
int rbx_settings_save_board(void);    // the values in use (with the controls) as the board's settings. 1 on success
int rbx_settings_delete_board(void);  // delete the board's settings: the global values (and the game's own) back. 1 on success
const char *rbx_settings_board_name(void);   // the current game's board ("SNK Neo Geo"), "" without one
// Macro keys (rbx_port.cmdk) are a game family's (the parent set's): cfg/<family>_macro.cfg, read by
// rbx_settings_load_game and written by rbx_settings_save. Not in settings.cfg, a board's or a game's file; 0 without a game

// the touch button layout file that goes with the settings in use: the game's (<set>_touch.cfg, when it has its own settings)
// or the global touch.cfg (keep = 1: the layout now is written to it; else it is read). Called by the settings functions
void rbx_settings_touch_follow(int keep);

// Favorite games (favorites.cfg next to settings.cfg, one set name per line; loaded by rbx_settings_load)
int rbx_fav_is(const char *set);
void rbx_fav_toggle(const char *set); // add or remove, then save

// Default button mapping (attack □, jump △, coin SELECT, start START, turbo off): every port and the touch buttons
void rbx_settings_default_keys(void);
// one port's default buttons, stick, turbo and combo keys
void rbx_settings_default_port(int port);
// Controls > Commands: a new empty command at the end (NULL: no memory), command i taken away, a command by its id (NULL)
rbx_cmd *rbx_cmd_add(void);
void rbx_cmd_remove(int i);
void rbx_cmd_view(void);   // the macros of this game's family (parent set) first: ncmd_shown of them
rbx_cmd *rbx_cmd_by_id(int id);

// Frames per turbo cycle (half pressed, half released)
int rbx_turbo_period(int port);
// RBX_ACT_* of the game button fired by turbo (turbo_btn)
int rbx_turbo_act(int port);

// RBX_KEY_* -> SCE_CTRL_* bit, display name (RBX_KEY_NONE is 0, "None")
uint32_t rbx_key_mask(int key);
uint32_t rbx_act_bits(const rbx_port *p, int act);   // the keys of an action, the more keys too
int rbx_key_bits(int key);   // a key in a combo mask (1 << key; a d-pad diagonal: its two directions)
uint32_t rbx_stick_bits(int lx, int ly, int rx, int ry);   // the sticks' directions as RBX_KEY_* bits
void rbx_stick_preset(rbx_port *p, int st, int dpad);   // a stick as the d-pad, or pressing nothing
const char *rbx_key_name(int key);
// a device's buttons (SCE_CTRL_* bits with the sticks' RBX_STICK_BITS) as 1 << RBX_KEY_* (keys a press can give:
// not a whole stick)
uint32_t rbx_keys_of(uint32_t buttons);
// a General Key Mapping key as text: "Vita (SELECT+L)", "DualShock 4 (L2)", "None"
const char *rbx_gen_key_text(const rbx_gen_key *k, char *buf, int len);

#endif
