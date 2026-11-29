// Layout themes (THEMES.md): how the game list is laid out, as a file. ReBOX's own format (JSON), made after a look
// at how EmulationStation themes its views (elements with a place, a size and a value bound to the game) but none of its
// files or code. A theme is a folder with theme.json: ux0:data/rebox/themes/<id>/ (the user's, and the shipped examples
// copied there when missing) or app0:themes/<id>/ (shipped). Every key may be left out: the default is the built-in
// layout (the "default" theme is an empty file). GPL-2.0-or-later.
#ifndef RBX_FRONTEND_LTHEME_H
#define RBX_FRONTEND_LTHEME_H

#include <stdint.h>

#define RBX_LT_MAX 32          // themes listed
#define RBX_LT_TEXTS 16
#define RBX_LT_BOXES 16
#define RBX_LT_MEDIA 4
#define RBX_LT_IMAGES 4

// the preview's media, in the order tried (rbx_gamelist_media's kinds, and the video)
enum { RBX_MEDIA_MARQUEE, RBX_MEDIA_SNAP, RBX_MEDIA_VIDEO, RBX_MEDIA_BOXART, RBX_MEDIA_COUNT };
// the focused row: grows to two lines and, without a preview panel, to three with the snap in it (the built-in list);
// two lines only; the bar only
enum { RBX_LT_FOCUS_GROW, RBX_LT_FOCUS_TWO, RBX_LT_FOCUS_BAR };
enum { RBX_LT_BG_NEON, RBX_LT_BG_GRADIENT };
enum { RBX_LT_LEFT, RBX_LT_CENTER, RBX_LT_RIGHT };
// a text's value: the game's (title, year ...), "meta" = year and publisher, or the text given
enum { RBX_LT_B_TITLE, RBX_LT_B_YEAR, RBX_LT_B_PUBLISHER, RBX_LT_B_BOARD, RBX_LT_B_GENRE, RBX_LT_B_ROM, RBX_LT_B_SET,
	RBX_LT_B_DESC, RBX_LT_B_META, RBX_LT_B_TEXT };
// a colour: one of the palette's (RBX_LT_C_*), or rgba itself (0xAABBGGRR, ui.h UI_RGBA)
enum { RBX_LT_C_RGBA, RBX_LT_C_TEXT, RBX_LT_C_ITEM, RBX_LT_C_DIM, RBX_LT_C_ACCENT, RBX_LT_C_EDGE, RBX_LT_C_PANEL };
typedef struct { int kind; uint32_t rgba; } rbx_lt_color;

typedef struct {
	int bind;
	char text[64];               // (RBX_LT_B_TEXT)
	int x, y, w, h;              // y: the first line's top; h 0: as many lines as "lines" says
	float scale;
	rbx_lt_color color;
	int align, lines;
	int upper;                   // upper case
	int follow;                  // placed under the text before it (as many lines as that one took): y is the gap
} rbx_lt_text;

typedef struct {
	int x, y, w, h, radius, border_w;
	rbx_lt_color fill, border;
} rbx_lt_box;

typedef struct {   // a picture of the theme's own (a PNG in its folder, or in the file as base64), under the list, scaled to its box
	char path[96];
	unsigned char *png;          // (the PNG itself when the file carries it: "data", malloc'd, freed with the theme)
	int png_len;
	int x, y, w, h;
} rbx_lt_image;

typedef struct {
	char id[32], name[48], author[48];
	char dir[64];                // the theme's folder (its pictures and music are found there), "" for none
	int palette;                 // -1: the user's colours (Display > Theme); a built-in one (RBX_THEME_*); RBX_THEME_COUNT: pal
	uint8_t pal[7][3];           // top, bottom, panel, accent, dim, item, edge (menu.c ThemeDef)
	int background;              // RBX_LT_BG_*
	int tabs;                    // the maker tabs' row (more than one maker)
	int systems;                 // the systems column (0: every game of the maker in one list, as Group: All)
	int list_x, list_w;          // the games' column (list_w 0: to the scroll bar at the right; list_x with no systems)
	int list_y, list_h;          // its rows' band (list_h 0: from under the header and tabs to the footer)
	int row_h;                   // a row's height (px, 36..72)
	float row_scale;             // its text
	int focus;                   // RBX_LT_FOCUS_*
	int panel;                   // a preview panel (preview below): the snap shown there, not in the row
	int pv_x, pv_y, pv_w, pv_h, pv_delay, pv_cover;
	int pv_media[RBX_LT_MEDIA], pv_nmedia;
	int in_media[RBX_LT_MEDIA], in_nmedia;   // the inset (a box art on the snap's corner): none when 0
	float in_size;               // its width, of the picture's
	float in_wide;               // the same for a picture wider than 2:1 (a marquee)
	int pv_border;               // a black edge round a video or a snap (box art and marquees are drawn bare)
	int gb_x, gb_y, gb_w, gb_h;  // the group's bar (no systems column, the list grouped): gb_h 0 = the band's top row
	int in_anchor;               // 0 bottom-right, 1 bottom-left, 2 top-right, 3 top-left
	int in_dx, in_dy;            // moved out of the picture by (px)
	int ntext, nbox, nimage;
	rbx_lt_image image[RBX_LT_IMAGES];
	char music[96];              // a WAV played in a loop while the list is shown ("" none)
	int music_volume;            // percent
	rbx_lt_text text[RBX_LT_TEXTS];
	rbx_lt_box box[RBX_LT_BOXES];
} rbx_ltheme;

// the theme's values from a theme.json text (changed in place); 0 ok, -1 not JSON (then the defaults). Pictures carried
// in the file are decoded only with pictures set (they are the theme's then: rbx_lt_free)
int rbx_lt_parse(rbx_ltheme *t, char *json, int pictures);
void rbx_lt_defaults(rbx_ltheme *t);
void rbx_lt_free(rbx_ltheme *t);

// the themes found (ids, names): the user's folder (<id>/theme.json or <id>.json), then the shipped ones not there.
// "default" always first
int rbx_lt_list(void);
const char *rbx_lt_id(int i);
const char *rbx_lt_name(int i);
// the theme in use (g_settings.layout; "" or an id not found = default), loaded when it changed
const rbx_ltheme *rbx_lt(void);
int rbx_lt_gen(void);          // counts the loads (what was drawn for another theme is drawn again)
void rbx_lt_install(void);     // (at start) the shipped themes copied to the user's folder when missing

#endif
