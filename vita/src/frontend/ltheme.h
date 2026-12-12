// UI themes (THEMES.md): the game list's whole screen as a file. ReBOX's own format (JSON), made after a look at how
// EmulationStation themes its views (elements with a place, a size and a value bound to the game) but none of its files
// or code. A theme is a folder with theme.json, or a file alone: ux0:data/rebox/themes/<id>/theme.json or <id>.json (the
// user's, and the shipped ones copied there when missing), or app0:themes/<id>/theme.json (shipped). The "default"
// theme's file spells out every key with the built-in look; a key left out of any theme keeps that look.
// GPL-2.0-or-later.
#ifndef RBX_FRONTEND_LTHEME_H
#define RBX_FRONTEND_LTHEME_H

#include <stdint.h>

#define RBX_LT_MAX 32          // themes listed
#define RBX_LT_TEXTS 16
#define RBX_LT_BOXES 16
#define RBX_LT_MEDIA 4
#define RBX_LT_IMAGES 4
#define RBX_LT_LABELS 96
#define RBX_LT_BUTTONS 8

// the media a picture object looks for (rbx_gamelist_media's kinds, and the video)
enum { RBX_MEDIA_MARQUEE, RBX_MEDIA_SNAP, RBX_MEDIA_VIDEO, RBX_MEDIA_BOXART, RBX_MEDIA_COUNT };
// the picture objects: the snap (a video or a picture), the box art, the marquee
enum { RBX_LT_O_SNAP, RBX_LT_O_BOXART, RBX_LT_O_MARQUEE, RBX_LT_O_COUNT };
// the focused row: grows (to two lines, and to three with the snap in it when the row shows it), or stays a bar
enum { RBX_LT_FOCUS_GROW, RBX_LT_FOCUS_TWO, RBX_LT_FOCUS_BAR };
enum { RBX_LT_RSNAP_NONE, RBX_LT_RSNAP_LEFT, RBX_LT_RSNAP_RIGHT };   // the snap in the grown row
enum { RBX_LT_BG_NEON, RBX_LT_BG_GRADIENT };
enum { RBX_LT_LEFT, RBX_LT_CENTER, RBX_LT_RIGHT };
enum { RBX_LT_IND_UNDERLINE, RBX_LT_IND_PILL, RBX_LT_IND_NONE };   // the current maker tab
// a text's value: the game's (title, year ...), "meta" = year and publisher, "rating" = its rating as five stars
// ("style": "number": as a number, "4.5"; RBX_LT_B_STARS / RBX_LT_B_RATING), or the text given
enum { RBX_LT_B_TITLE, RBX_LT_B_YEAR, RBX_LT_B_PUBLISHER, RBX_LT_B_BOARD, RBX_LT_B_GENRE, RBX_LT_B_ROM, RBX_LT_B_SET,
	RBX_LT_B_DESC, RBX_LT_B_META, RBX_LT_B_RATING, RBX_LT_B_STARS, RBX_LT_B_TEXT };
// a colour: one of the palette's (RBX_LT_C_*), rgba itself (0xAABBGGRR, ui.h UI_RGBA), or none
enum { RBX_LT_C_RGBA, RBX_LT_C_TEXT, RBX_LT_C_ITEM, RBX_LT_C_DIM, RBX_LT_C_ACCENT, RBX_LT_C_EDGE, RBX_LT_C_PANEL,
	RBX_LT_C_HILITE, RBX_LT_C_NONE };
typedef struct { int kind; uint32_t rgba; } rbx_lt_color;
// the list's actions a theme gives buttons to ("controls")
enum { RBX_LT_A_PLAY, RBX_LT_A_BACK, RBX_LT_A_FAVORITE, RBX_LT_A_SEARCH, RBX_LT_A_FILTER, RBX_LT_A_OPTIONS, RBX_LT_A_INFO,
	RBX_LT_A_ABOUT, RBX_LT_A_PREV_TAB, RBX_LT_A_NEXT_TAB, RBX_LT_A_PREV_GROUP, RBX_LT_A_NEXT_GROUP, RBX_LT_A_PAGE_UP,
	RBX_LT_A_PAGE_DOWN, RBX_LT_A_COUNT };
// the buttons' bits (psp2/ctrl.h SCE_CTRL_*), and the ones of our own: the right stick's directions, confirm / cancel
// (O or X, as Settings say)
#define RBX_LT_K_RS_UP    0x01000000u
#define RBX_LT_K_RS_DOWN  0x02000000u
#define RBX_LT_K_RS_LEFT  0x04000000u
#define RBX_LT_K_RS_RIGHT 0x08000000u
#define RBX_LT_K_CONFIRM  0x80000000u
#define RBX_LT_K_CANCEL   0x00200000u
// the footer's buttons
enum { RBX_LT_BT_PLAY, RBX_LT_BT_FAVORITE, RBX_LT_BT_SEARCH, RBX_LT_BT_FILTER, RBX_LT_BT_INFO, RBX_LT_BT_ABOUT, RBX_LT_BT_OPTIONS,
	RBX_LT_BT_COUNT };

typedef struct {
	int bind;
	char text[64];               // (RBX_LT_B_TEXT)
	int x, y, w, h;              // y: the first line's top; h 0: as many lines as "lines" says
	float scale;
	rbx_lt_color color;
	int align, lines;
	int wrap;                    // more than one line allowed (false: always one line, cut with "...")
	int upper;                   // upper case
	int follow;                  // placed under the text before it (as many lines as that one took): y is the gap
	float op;
} rbx_lt_text;

typedef struct {
	int x, y, w, h, radius, border_w;
	rbx_lt_color fill, border;
	float op;
} rbx_lt_box;

typedef struct {   // a picture of the theme's own (a PNG in its folder, or in the file as base64), scaled to its box
	char path[96];
	unsigned char *png;          // (the PNG itself when the file carries it: "data", malloc'd, freed with the theme)
	int png_len;
	int x, y, w, h, z;
	float op;                    // opacity 0..1
	int confirm;                 // shown only with this confirm button (Settings): 0 always, 1 cross, 2 circle
} rbx_lt_image;

typedef struct {   // a picture object (snap / box art / marquee)
	int on;
	int x, y, w, h, z;
	int cover;                   // fill the box (cut), else the whole picture in it
	int border;                  // a black edge round it
	int fb[RBX_LT_MEDIA], nfb;   // (the snap) shown in its place when the game has no snap: box art, marquee
	int attach;                  // (box art, marquee) on a corner of the snap when the snap is shown, else in its own box
	int anchor;                  // 0 bottom-right, 1 bottom-left, 2 top-right, 3 top-left
	float size;                  // its width there, of the snap's
	int dx, dy;                  // moved out of the snap by (px)
	float op;                    // opacity 0..1
	int frame_w, frame_pad;      // (the snap) a frame round its box, drawn only with a picture: its width (0 none), its gap
	rbx_lt_color frame_fill, frame_color;
	int parent;                  // 1: x, y inside the cursor bar (it moves with it), 0: on the screen
} rbx_lt_obj;

typedef struct {   // a text of the loading screen (the game's name, the stage)
	int show, x, y, w;           // y: the line's top
	float scale;
	rbx_lt_color color;          // (kind NONE: the built-in colour)
	int align;
} rbx_lt_ltext;

typedef struct {   // the loading screen (rbx_loading_*)
	int bg;                      // 0 the app's picture, 1 a colour, 2 the palette's gradient, 3 a PNG of the theme
	rbx_lt_color bg_color;
	char bg_image[96];
	float bg_level;              // the picture's brightness (0.2..1)
	rbx_lt_ltext title, stage;
	char txt_load[48], txt_start[48];   // the stage's words
	int percent;                 // the stage's percentage
	int spin_show, spin_auto, spin_x, spin_y, spin_r;   // the spinner (auto: after the stage's text)
	rbx_lt_color spin_color;
	int bar_show, bar_x, bar_y, bar_w, bar_h, bar_stripes, bar_glow;
	rbx_lt_color bar_track, bar_top, bar_bot;
} rbx_lt_loading;

typedef struct {   // a pill: the footer's buttons, the group bar
	int radius;                  // -1: half the height
	rbx_lt_color fill, border, text;
	int border_w;
	float op;
} rbx_lt_pill;

typedef struct {
	char id[32], name[48], author[48];
	char dir[96];                // the theme's folder (its pictures and music are found there), "" for none
	int palette;                 // -1: the user's colours (Display > Menu colors); a built-in one; RBX_THEME_COUNT: pal
	uint8_t pal[7][3];           // top, bottom, panel, accent, dim, item, edge (menu.c ThemeDef)
	int background;              // RBX_LT_BG_*
	int neon_set[7], neon[7];
	uint32_t grad[6];            // the gradient's colours (RGBA8) when the theme gives them (ngrad >= 2)
	int ngrad, grad_angle, grad_radial;    // the neon corridor's knobs given (neon.h RBX_NEON_*), else the user's
	// the header
	int hdr_show, hdr_h, hdr_brand, hdr_battery, hdr_title_x;
	float hdr_title_scale;
	rbx_lt_color hdr_band, hdr_line, hdr_color;
	rbx_lt_color hdr_bat_color;  // the battery and its percentage (kind NONE: the built-in dim)
	// the maker tabs
	int tabs, tab_h, tab_ind, tab_gap;
	int tab_x, tab_y, tab_w;     // the row: x, y (-1: under the header, the list below it), width (0: to the right edge)
	float tab_scale;
	rbx_lt_color tab_color, tab_active, tab_ind_color;
	// the boards (systems column)
	int systems, sys_w;
	int sys_x, sys_y, sys_h;     // the column: x, its rows' band (sys_h 0: the list's band)
	float sys_scale, sys_op;
	rbx_lt_color sys_color, sys_active;
	// the games' list
	int list_xset;               // list.x given (with the boards column too; else right of the column)
	int list_x, list_w;          // (list_w 0: to the scroll bar at the right; list_x with no systems)
	int list_y, list_h;          // its rows' band (list_h 0: from under the header and tabs to the footer)
	int row_h;                   // a row's height (px, 36..72)
	int row_gap;                 // more space between the rows (px, 0..40)
	float row_scale;             // its text
	rbx_lt_color row_color;
	int focus;                   // RBX_LT_FOCUS_*
	int foc_details;             // the grown row's second line
	int foc_det[6], foc_ndet;    // its items in their order (RBX_LT_B_*: publisher, year, board ...)
	int foc_snap;                // RBX_LT_RSNAP_* (only when there is no snap object)
	rbx_lt_obj rsnap;            // that snap's options as a snap object's: fit, border, opacity, fallback (its box: the row's)
	int star, scrollbar, fade;
	int index;                   // the quick index left of the scroll bar (list.index: true / false, or its options)
	int idx_size, idx_zoom;      // its buttons' size (px, away from the middle); the middle ones bigger
	float idx_zmax, idx_zmin;    // with zoom: the middle's size and the ends' (times idx_size)
	float idx_op, idx_sop;       // its opacity with a finger on it, and while a finger scrolls the list
	float idx_sc, idx_ssc;       // the letters' size: on the buttons, and while the list scrolls (no buttons)
	float idx_rad;               // the buttons' corner radius (times their size)
	rbx_lt_color idx_fill, idx_border, idx_color, idx_focus;   // (kind NONE: the palette's panel, edge, list text, accent)
	int row_upper, row_indent, row_inset;   // the titles in capitals; the text's and the bar's distance from the list's left
	rbx_lt_color row_sep;        // a line between the rows (kind NONE: none)
	int mq_on, mq_speed, mq_hold;   // the focused row's long title scrolls ("marquee"): on, px/s, ms held at each end
	int foc_arrow;               // a play mark at the cursor bar's right end
	int foc_shadow;              // the bar's soft shadow under it
	float list_op;               // the rows' (and the boards column's) opacity
	// the focus bar
	int foc_radius, foc_glow;
	int foc_alpha;               // the bar's alpha (0..255), -1 its colour's own (the built-in glass, or #RRGGBBAA)
	rbx_lt_color foc_fill, foc_border;
	// the footer
	uint32_t ctl[RBX_LT_A_COUNT];   // each action's buttons (RBX_LT_K_* / SCE_CTRL_* bits)
	int ft_show, ft_h, ft_gear, ft_btn[RBX_LT_BUTTONS], ft_nbtn;
	float ft_text_scale;         // the buttons' text
	int ft_plain, ft_align, ft_x, ft_gap, ft_upper;   // text only (no pills), left / centre / right, the first's x, the space, capitals
	int ft_y;                    // the buttons' (and the gear's) top, -1: in the footer's band
	rbx_lt_color ft_band, ft_line;
	rbx_lt_pill pill;
	// the group bar (no systems column, the list grouped): gb_h 0 = the band's top row
	int gb_x, gb_y, gb_w, gb_h;
	// the picture objects; the layers' order (z) of the screen's drawing (ui_z) and of the rows (list_z)
	rbx_lt_obj obj[RBX_LT_O_COUNT];
	int blank_set;               // "blank" given: also in the grown row's snap (no snap object)
	char blank[96];              // (the snap) shown when the game has no snap: a PNG of the theme ("" the built-in, "-" none)
	int bgs_on, bgs_cover, bgs_z, bgs_hide;   // the snap as the background: fill, layer, UI hidden after (s, 0 never)
	float bgs_op;
	rbx_lt_loading ld;
	int grp_mode, grp_lock;      // the list's grouping the theme sets (RBX_GROUP_*, -1 none) and whether it is fixed
	int pv_delay;                // the cursor's rest before the pictures are loaded (ms)
	int ui_z, list_z;
	int ntext, nbox, nimage;
	rbx_lt_image image[RBX_LT_IMAGES];
	char font[96];               // a TTF / OTF in the theme's folder ("" the system's)
	float font_scale;
	int font_dy;
	char sfx_move[96];           // the focus move's sound: a WAV of the theme ("" the built-in, "-" none)
	int sfx_volume;
	char music[96];              // a WAV played in a loop while the list is shown ("" none)
	int music_volume;            // percent
	rbx_lt_text text[RBX_LT_TEXTS];
	rbx_lt_box box[RBX_LT_BOXES];
	// the labels: a text of the screen (its English) shown as another
	int nlabel;
	const char *label_from[RBX_LT_LABELS], *label_to[RBX_LT_LABELS];
	char *label_pool;            // (malloc'd, freed with the theme)
} rbx_ltheme;

// the theme's values from a theme.json text (changed in place); 0 ok, -1 not JSON (then the defaults). Pictures carried
// in the file are decoded only with pictures set (they are the theme's then: rbx_lt_free)
int rbx_lt_parse(rbx_ltheme *t, char *json, int pictures);
void rbx_lt_defaults(rbx_ltheme *t);
void rbx_lt_free(rbx_ltheme *t);
int rbx_lt_panel(const rbx_ltheme *t);   // a snap object (the snap out of the rows)

// the themes found (ids, names): the user's folder (<id>/theme.json or <id>.json), then the shipped ones not there.
// "default" always first
int rbx_lt_list(void);
const char *rbx_lt_id(int i);
const char *rbx_lt_name(int i);
// the theme in use (g_settings.layout; "" or an id not found = default), loaded when it changed
const rbx_ltheme *rbx_lt(void);
int rbx_lt_gen(void);          // counts the loads (what was drawn for another theme is drawn again)
void rbx_lt_install(void);     // (at start) the shipped themes copied to the user's folder when missing
const char *rbx_lt_label(const char *s);   // the theme's label for an English text, NULL when it has none

#endif
