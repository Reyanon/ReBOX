// In-game menu, game list, loading screen, notices, FPS box, touch buttons and the PS button. Ported from ReSys12
// vita/src/frontend/menu.c (common UI of the Re series of Vita emulators): same layout, controls, animations and
// features (themes, choice windows, toggle switches, smooth scrolling, blinking focus, star favorites, touch layout
// editor, update window), with ReBOX's board tabs, DIP switches, cheats and per-game settings.
// Drawing is in ui.c (system default PGF font drawn to a CPU canvas, shown as vita2d overlay layers, video.h).
#include "frontend/menu.h"
#include "frontend/lang.h"
#include "frontend/neon.h"
#include "frontend/ime.h"
#include "frontend/gamelist.h"
#include "frontend/ratings.h"
#include "frontend/ltheme.h"
#include "frontend/bgm.h"

#include <psp2/appmgr.h>
#include <psp2/ctrl.h>
#include <psp2/io/dirent.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <psp2/kernel/processmgr.h>
#include <psp2/power.h>
#include <psp2/rtc.h>
#include <psp2/shellutil.h>
#include <taihen.h>
#include <vita2d.h>
#include <psp2/display.h>
#include <ctype.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include "common/re_pad.h"
#include "frontend/audio.h"
#include "frontend/avsnap.h"
#include "frontend/present.h"
#include "frontend/settings.h"
#include "frontend/states.h"
#include "frontend/testpad.h"
#include "frontend/touch.h"
#include "frontend/ui.h"
#include "frontend/update.h"
#include "frontend/threads.h"
#include "frontend/video.h"
#include "platform/log.h"
#include "platform/timer.h"
#include "frontend/ime.h"
#include "frontend/core_api.h"
#include "rbx_games.h"
#include "rbx_kctrl.h"
#include "rbx_version.h" // generated at build time (tools/git_version.cmake)
// Device choice list: each source with its device ("Controller 1: Switch Pro")
static char s_devtext[RE_PAD_SRC_COUNT][40];

#define MENU_OPEN_COMBO rbx_menu_open_keys()

#define SCREEN_W 960
#define SCREEN_H 544
#define PANEL_W  (SCREEN_W - SIDE_W)   // (the options fill the screen: the side bar, the page right of it)
#define SIDE_W   232   // the categories' side bar, left of the page's panel
#define SIDE_LH  38
#define MENU_X   0
#define MENU_Y   HDR_H   // (under the header)
#define HDR_H    56      // the options' header: the logo, the game's title
#define LINE_H   40 // menu rows (pages taller than the screen scroll)
#define ABOUT_LH 30 // About text lines
// the game list's layout theme (ltheme.h, THEMES.md): the same struct always, its values read again when the
// theme chosen changes (rbx_lt at each list frame)
static const rbx_ltheme *s_lt;
static inline const rbx_ltheme *lt_get(void) { if (!s_lt) s_lt = rbx_lt(); return s_lt; }
#define LT (lt_get())
static uint32_t lt_col(rbx_lt_color c);
#define GL_LINE  (LT->row_h + LT->row_gap) // game list rows: the bar and the space after it (the list scrolls; 44)
#define GL_BAR   (LT->row_h - 6)   // the focus bar's height in a row
#define GL_SC    (LT->row_scale) // their text
#define GL_TY_SC ((int)((GL_SC - 1.0f) * 8.0f + 0.5f)) // (the text's baseline lower with a bigger text)
#define TITLE_H  56
#define FOOT_H   48
#define VALUE_X  330 // from panel left edge to the value column

// Colour themes (Display > Theme; ReST-V's layout and shapes). Pink is the ReBOX default, Red ReSys12's, Blue ReST-V's. A theme
// is a gradient (top, bottom), the panel, the accent (selection), dim text, row text and the outline colour; the other
// colours are made from these
typedef struct { uint8_t top[3], bot[3], panel[3], sel[3], dim[3], item[3], edge[3]; } ThemeDef;
static const ThemeDef s_theme_def[RBX_THEME_COUNT] = {
	{ { 70, 6, 14 }, { 180, 22, 40 }, { 0x46, 0x0A, 0x12 }, { 0xFF, 0x7C, 0x7C }, { 0xD8, 0xA4, 0xAC }, { 0xFA, 0xDC, 0xE0 }, { 0xE0, 0x4C, 0x5C } },
	{ { 6, 22, 70 }, { 20, 86, 180 }, { 0x0A, 0x1C, 0x46 }, { 0x6C, 0xD0, 0xFF }, { 0x9C, 0xB0, 0xD4 }, { 0xD6, 0xE2, 0xFA }, { 0x4C, 0x8C, 0xE0 } },
	{ { 6, 50, 24 }, { 20, 136, 66 }, { 0x0A, 0x36, 0x1C }, { 0x7C, 0xF0, 0xA0 }, { 0xA0, 0xCC, 0xAC }, { 0xDA, 0xF6, 0xE0 }, { 0x4C, 0xC0, 0x78 } },
	{ { 40, 8, 70 }, { 110, 40, 180 }, { 0x2C, 0x0E, 0x4A }, { 0xD0, 0x9C, 0xFF }, { 0xC0, 0xA8, 0xD8 }, { 0xEC, 0xDE, 0xFA }, { 0xA0, 0x6C, 0xE0 } },
	{ { 70, 30, 4 }, { 186, 88, 20 }, { 0x48, 0x22, 0x08 }, { 0xFF, 0xC4, 0x6C }, { 0xDC, 0xBC, 0x9C }, { 0xFA, 0xEA, 0xD6 }, { 0xE8, 0x96, 0x40 } },
	{ { 24, 24, 28 }, { 70, 72, 82 }, { 0x26, 0x28, 0x2E }, { 0xE0, 0xE6, 0xF0 }, { 0xA8, 0xAC, 0xB4 }, { 0xE2, 0xE4, 0xE8 }, { 0x90, 0x94, 0xA0 } },
	{ { 72, 8, 46 }, { 196, 46, 120 }, { 0x48, 0x0C, 0x30 }, { 0xFF, 0x8C, 0xC8 }, { 0xE0, 0xA8, 0xC8 }, { 0xFC, 0xE0, 0xF0 }, { 0xF0, 0x5C, 0xA8 } },
};
static const char *const s_theme_name[RBX_THEME_COUNT] = { "Red", "Blue", "Green", "Purple", "Orange", "Graphite", "Pink" };
typedef struct {
	uint32_t bg, panel, item, dim, sel, hilite, edge, thumb, focus_still, focus_bright, focus_glow, shade, band, sep, toggle_on,
		toggle_off, grey, grey_sel, bar_track, bar_top, bar_bot, glow1, glow2, glow3, spinner, side,
		glass, pill, pill_dim, line, rim;
	uint8_t panel_rgb[3], glass_rgb[3];
} Theme;
static Theme s_th;
static int s_theme_cur = -1, s_theme_gen; // theme the colours were made for; counts changes (redraw what was kept)
static uint32_t rgb(const uint8_t *c, unsigned a) { return UI_RGBA(c[0], c[1], c[2], a); }
static uint32_t mix(const uint8_t *a, const uint8_t *b, int t, unsigned al) // a..b, t/256 towards b
{
	return UI_RGBA(a[0] + ((b[0] - a[0]) * t >> 8), a[1] + ((b[1] - a[1]) * t >> 8), a[2] + ((b[2] - a[2]) * t >> 8), al);
}
static int s_theme_lgen = -1;   // (the layout theme the colours were made with: its own palette)
static void theme_make(int k)
{
	static const uint8_t white[3] = { 0xFF, 0xFF, 0xFF }, black[3] = { 0, 0, 0 };
	ThemeDef own;
	if (k >= RBX_THEME_COUNT) {   // (the layout theme's palette: top, bottom, panel, accent, dim, item, edge)
		memcpy(own.top, LT->pal[0], 3);
		memcpy(own.bot, LT->pal[1], 3);
		memcpy(own.panel, LT->pal[2], 3);
		memcpy(own.sel, LT->pal[3], 3);
		memcpy(own.dim, LT->pal[4], 3);
		memcpy(own.item, LT->pal[5], 3);
		memcpy(own.edge, LT->pal[6], 3);
	}
	const ThemeDef *d = k >= RBX_THEME_COUNT ? &own : &s_theme_def[k];
	Theme *t = &s_th;
	t->bg = mix(d->top, black, 200, 0xC8);
	t->panel = rgb(d->panel, 0xFF); // opaque: filled without reading what is under it (fast)
	memcpy(t->panel_rgb, d->panel, 3);
	t->item = rgb(d->item, 0xFF);
	t->dim = rgb(d->dim, 0xFF);
	t->sel = rgb(d->sel, 0xFF);
	t->hilite = mix(d->sel, white, 40, 0x30);
	t->edge = rgb(d->edge, 0xFF);
	t->thumb = mix(d->sel, white, 50, 0xB0);
	t->focus_still = rgb(d->sel, 0xB0);
	t->focus_bright = mix(d->sel, white, 190, 0xFF);
	t->focus_glow = rgb(d->sel, 0x50);
	t->shade = mix(d->top, black, 200, 0x30);
	t->band = mix(d->top, black, 170, 0xFF);
	t->sep = mix(d->edge, white, 60, 0xFF);
	t->toggle_on = mix(d->edge, d->sel, 100, 0xFF);
	t->toggle_off = mix(d->dim, d->panel, 128, 0xFF);
	t->grey = mix(d->dim, d->panel, 70, 0xFF);
	t->grey_sel = mix(d->dim, d->item, 128, 0xFF);
	t->bar_track = mix(d->panel, black, 80, 0xE0);
	t->bar_top = mix(d->sel, white, 40, 0xFF);
	t->bar_bot = mix(d->edge, black, 40, 0xFF);
	t->glow1 = rgb(d->sel, 0x28);
	t->glow2 = mix(d->sel, white, 60, 0x60);
	t->glow3 = mix(d->sel, white, 220, 0xFF);
	t->spinner = mix(d->sel, white, 110, 0xFF);
	// the options window: one see-through glass for the side bar and the page (the game dimly under it), hairlines
	// for its rim and dividers, the selection a pill of the accent
	for (int i = 0; i < 3; i++)
		t->glass_rgb[i] = (uint8_t)(d->panel[i] * 150 / 256 + 6);
	t->glass = rgb(t->glass_rgb, 0xEE);
	t->side = t->glass;
	t->pill = mix(d->sel, white, 30, 0x50);
	t->pill_dim = UI_RGBA(0xFF, 0xFF, 0xFF, 0x12);
	t->line = UI_RGBA(0xFF, 0xFF, 0xFF, 0x18);
	t->rim = UI_RGBA(0xFF, 0xFF, 0xFF, 0x30);
	s_theme_cur = k;
	s_theme_gen++;
}
static const Theme *theme(void)
{
	// (a layout theme's palette, built-in or its own, in place of Display > Theme)
	// (user 11-29: Display's Menu colors gone, the UI theme sets them; a theme with no palette is Graphite)
	// (issue #52: Settings > Theme > Menu colors, for the themes without a palette of their own)
	const int lp = LT->palette != RBX_THEME_COUNT && g_settings.theme_color >= 0 ? g_settings.theme_color : LT->palette;
	const int k = lp >= 0 && lp <= RBX_THEME_COUNT ? lp : RBX_THEME_GRAPHITE;
	const int lg = rbx_lt_gen();
	if (k != s_theme_cur || lg != s_theme_lgen) {   // (another layout: everything kept is drawn again, s_theme_gen)
		s_theme_lgen = lg;
		theme_make(k);
	}
	return &s_th;
}
uint32_t rbx_menu_accent(void) { return theme()->edge; }
// "BOX": the theme's accent; Graphite (the default, its accent grey) has it yellow
static uint32_t brand_col(void)
{
	const uint32_t a = rbx_menu_accent();
	return s_theme_cur == RBX_THEME_GRAPHITE ? UI_RGBA(0xFF, 0xCC, 0x33, 0xFF) : s_theme_cur == RBX_THEME_PINK ? UI_RGBA(0xD8, 0x3C, 0xB0, 0xFF) : a;
}
#define COL_BG    (theme()->bg)
#define COL_PANEL (theme()->panel)
#define COL_TEXT  UI_RGBA(0xFF, 0xFF, 0xFF, 0xFF)
#define COL_ITEM  (theme()->item) // rows that are not selected
#define COL_DIM   (theme()->dim)
#define COL_SEL   (theme()->sel)
#define COL_BRAND brand_col()
#define COL_WARN  UI_RGBA(0xFF, 0xC0, 0x40, 0xFF)
#define COL_HILITE (theme()->hilite) // selected row bar
#define COL_EDGE  (theme()->edge)   // panel outline, separators
#define COL_THUMB (theme()->thumb)  // scroll bar

// a key's name in a box (SELECT, START, L ...): between KB and KE, drawn by text_keys
#define KB "\x14"
#define KE "\x15"
// button symbols inside text (drawn by draw_key)
#define G_TRI "\x10"
#define G_CIR "\x11"
#define G_CRO "\x12"
#define G_SQU "\x13"


// rounded rectangle drawn row by row (no overlapping parts, so translucent colours stay even)
static void rrect(UiCanvas *c, int x, int y, int w, int h, int r, uint32_t col)
{
	if (r * 2 > h) r = h / 2;
	if (r * 2 > w) r = w / 2;
	for (int yy = 0; yy < h; yy++) {
		int in = 0;
		const int d = yy < r ? r - yy : (yy >= h - r ? yy - (h - r - 1) : 0);
		if (d > 0) {
			const float dy = (float)d - 0.5f;
			in = r - (int)sqrtf((float)(r * r) - dy * dy);
		}
		ui_rect(c, x + in, y + yy, w - 2 * in, 1, col);
	}
}
// outline of a rounded rectangle, t px thick (rows of the outer shape minus the inner one: no overlap)
static void rrect_outline(UiCanvas *c, int x, int y, int w, int h, int r, int t, uint32_t col)
{
	if (r * 2 > h) r = h / 2;
	const int ri = r - t > 0 ? r - t : 0;
	for (int yy = 0; yy < h; yy++) {
		int in = 0;
		const int d = yy < r ? r - yy : (yy >= h - r ? yy - (h - r - 1) : 0);
		if (d > 0) {
			const float dy = (float)d - 0.5f;
			in = r - (int)sqrtf((float)(r * r) - dy * dy);
		}
		if (yy < t || yy >= h - t) {
			ui_rect(c, x + in, y + yy, w - 2 * in, 1, col);
			continue;
		}
		int ii = 0; // inner shape inset on this row (inner rect is t smaller on every side)
		const int yi = yy - t, hi = h - 2 * t, di = yi < ri ? ri - yi : (yi >= hi - ri ? yi - (hi - ri - 1) : 0);
		if (di > 0 && ri > 0) {
			const float dy = (float)di - 0.5f;
			ii = ri - (int)sqrtf((float)(ri * ri) - dy * dy);
		}
		const int l0 = x + in, l1 = x + t + ii, r0 = x + w - t - ii, r1 = x + w - in;
		if (l1 > l0) ui_rect(c, l0, y + yy, l1 - l0, 1, col);
		if (r1 > r0) ui_rect(c, r0, y + yy, r1 - r0, 1, col);
	}
}
// The focus outline blinks. It is a small layer of its own (slot 1, over the menu canvas), drawn once per position; the
// blink is that layer's opacity, set every frame (no CPU drawing). Only the topmost focus blinks; a focus under an open
// window keeps a steady outline
#define COL_FOCUS_STILL (theme()->focus_still)
static UiCanvas *s_focus_cv;
static int s_focus_x = -1, s_focus_y, s_focus_w, s_focus_h, s_focus_on, s_focus_want, s_focus_gen;
static int s_focus_cy0, s_focus_cy1 = SCREEN_H; // rows the focus layer may cover (the list / menu rows area)
static void focus_at(UiCanvas *c, int x, int y, int w, int h)
{
	enum { CW = SCREEN_W, CH = 56 + 80 };   // (the focused row grown to three lines: 114 + 4)
	if (y - 2 < s_focus_cy0 || y + h + 2 > s_focus_cy1) {
		// partly past the rows area (while scrolling): a steady outline in the canvas, cut there like the rows
		rrect_outline(c, x, y, w, h, 8, 2, COL_FOCUS_STILL);
		return;
	}
	s_focus_want = 1;
	if (!s_focus_cv)
		s_focus_cv = ui_canvas(1, 0, 0, CW, CH);
	if (!s_focus_cv || w + 4 > CW || h + 4 > CH)
		return;
	if (x == s_focus_x && y == s_focus_y && w == s_focus_w && h == s_focus_h && s_focus_on && s_focus_gen == s_theme_gen)
		return;
	if (w != s_focus_w || h != s_focus_h || s_focus_x < 0 || s_focus_gen != s_theme_gen) {
		ui_clear(s_focus_cv);
		rrect_outline(s_focus_cv, 2, 2, w, h, 8, 2, theme()->focus_bright);
		rrect_outline(s_focus_cv, 0, 0, w + 4, h + 4, 10, 2, theme()->focus_glow); // soft glow outside
		s_focus_gen = s_theme_gen;
	}
	s_focus_x = x;
	s_focus_y = y;
	s_focus_w = w;
	s_focus_h = h;
	ui_canvas_move(s_focus_cv, x - 2, y - 2);
	ui_commit(s_focus_cv);
	s_focus_on = 1;
}
static void focus_off(void)
{
	if (s_focus_on)
		ui_hide(s_focus_cv);
	s_focus_on = 0;
}
static void focus_begin(void)
{
	s_focus_want = 0;
	s_focus_cy0 = 0;
	s_focus_cy1 = SCREEN_H;
}
static void focus_end(void)
{
	if (!s_focus_want)
		focus_off();
}
static void focus_tick(void)
{
	if (!s_focus_on)
		return;
	const float p = 0.5f + 0.5f * sinf((float)(rbx_time_us() % 1000000) * 6.2832f / 1e6f);
	rbx_video_layer_alpha(1, 0.12f + 0.88f * p);
}
// favourites as a star: five points, edges smoothed (4 x 4 samples a pixel)
static void star_part(UiCanvas *c, float cx, float cy, float r, uint32_t rgb, uint32_t rgb_off, float fill_x);
static void star(UiCanvas *c, float cx, float cy, float r, uint32_t rgb) { star_part(c, cx, cy, r, rgb, rgb, 1e9f); }
// a star whose part left of fill_x is rgb, the rest rgb_off (a rating's half star)
static void star_part(UiCanvas *c, float cx, float cy, float r, uint32_t rgb, uint32_t rgb_off, float fill_x)
{
	float vx[10], vy[10];
	for (int k = 0; k < 10; k++) {
		const float a = -1.5708f + k * 3.14159f / 5.0f, rr = (k & 1) ? r * 0.42f : r;
		vx[k] = cx + rr * cosf(a);
		vy[k] = cy + rr * sinf(a);
	}
	for (int py = (int)(cy - r) - 1; py <= (int)(cy + r) + 1; py++)
		for (int px = (int)(cx - r) - 1; px <= (int)(cx + r) + 1; px++) {
			int hits = 0;
			for (int s = 0; s < 16; s++) {
				const float sx = px + 0.125f + 0.25f * (s & 3), sy = py + 0.125f + 0.25f * (s >> 2);
				int in = 0;
				for (int a = 0, b = 9; a < 10; b = a++)
					if ((vy[a] > sy) != (vy[b] > sy) && sx < (vx[b] - vx[a]) * (sy - vy[a]) / (vy[b] - vy[a]) + vx[a])
						in = !in;
				hits += in;
			}
			if (hits) {
				const uint32_t col = px + 0.5f < fill_x ? rgb : rgb_off;
				ui_rect(c, px, py, 1, 1, (col & 0x00FFFFFFu) | ((uint32_t)(hits * 255 * (col >> 24) / (16 * 255)) << 24));
			}
		}
}
#define COL_STAR UI_RGBA(0xFF, 0xD2, 0x48, 0xFF)
#define COL_STAR_OFF UI_RGBA(0x80, 0x80, 0x80, 0x70)
// a rating's five stars (half stars 1..10) from x, centred on cy; returns the width drawn
static int rating_stars(UiCanvas *c, float x, float cy, float r, int half, uint32_t rgb)
{
	const float step = r * 2.2f;
	for (int k = 0; k < 5; k++) {
		const float cx = x + r + k * step;
		const int h = half - k * 2;   // (2: full, 1: the left half, else none)
		star_part(c, cx, cy, r, rgb, COL_STAR_OFF, h >= 2 ? 1e9f : h == 1 ? cx : -1e9f);
	}
	return (int)(4 * step + 2 * r + 0.5f);
}
// the settings button: a gear of eight teeth with a hole, edges smoothed as the star's
static void gear(UiCanvas *c, float cx, float cy, float r, uint32_t rgb)
{
	const float body = r * 0.72f, hole = r * 0.32f;
	for (int py = (int)(cy - r) - 1; py <= (int)(cy + r) + 1; py++)
		for (int px = (int)(cx - r) - 1; px <= (int)(cx + r) + 1; px++) {
			int hits = 0;
			for (int s = 0; s < 16; s++) {
				const float dx = px + 0.125f + 0.25f * (s & 3) - cx, dy = py + 0.125f + 0.25f * (s >> 2) - cy;
				const float d = sqrtf(dx * dx + dy * dy);
				if (d < hole || d > r)
					continue;
				hits += d <= body || cosf(8.0f * atan2f(dy, dx)) > 0.25f;   // (the teeth: the outer ring in 8 places)
			}
			if (hits)
				ui_rect(c, px, py, 1, 1, (rgb & 0x00FFFFFFu) | ((uint32_t)(hits * 255 / 16) << 24));
		}
}
// windows with slightly rounded corners and a soft shadow: drop shadow of a window (offset 4, 6, soft over 9 px), only
// outside it: straight edges as one-colour runs, the corners a pixel at a time
enum { SH_OX = 4, SH_OY = 6, SH_B = 9, SH_A = 0x58 };
static uint32_t sh_col(int dx, int dy)
{
	const int d2 = dx * dx + dy * dy;
	return d2 >= SH_B * SH_B ? 0 : UI_RGBA(0x04, 0x04, 0x06, SH_A * (SH_B * SH_B - d2) / (SH_B * SH_B));
}
static void sh_block(UiCanvas *c, int x0, int y0, int x1, int y1, int sx0, int sy0, int sx1, int sy1)
{
	for (int yy = y0; yy < y1; yy++)
		for (int xx = x0; xx < x1; xx++) {
			const uint32_t col = sh_col(xx < sx0 ? sx0 - xx : (xx >= sx1 ? xx - sx1 + 1 : 0), yy < sy0 ? sy0 - yy : (yy >= sy1 ? yy - sy1 + 1 : 0));
			if (col)
				ui_rect(c, xx, yy, 1, 1, col);
		}
}
static void window_shadow(UiCanvas *c, int x, int y, int w, int h)
{
	const int sx0 = x + SH_OX, sy0 = y + SH_OY, sx1 = x + w + SH_OX, sy1 = y + h + SH_OY, B = SH_B;
	const int ex = x + w + 1, ey = y + h + 1; // first column / row past the window and its outline
	for (int xx = ex; xx < sx1 + B; xx++) { // right edge (rows beside the window)
		const uint32_t col = sh_col(xx >= sx1 ? xx - sx1 + 1 : 0, 0);
		if (col)
			ui_rect(c, xx, sy0, 1, ey - sy0, col);
	}
	for (int xx = sx0 - B; xx < x - 1; xx++) { // left edge
		const uint32_t col = sh_col(sx0 - xx, 0);
		if (col)
			ui_rect(c, xx, sy0, 1, ey - sy0, col);
	}
	for (int yy = ey; yy < sy1 + B; yy++) { // bottom edge
		const uint32_t col = sh_col(0, yy >= sy1 ? yy - sy1 + 1 : 0);
		if (col)
			ui_rect(c, sx0, yy, ex - sx0, 1, col);
	}
	sh_block(c, ex, sy0 - B, sx1 + B, sy0, sx0, sy0, sx1, sy1); // corners
	sh_block(c, ex, ey, sx1 + B, sy1 + B, sx0, sy0, sx1, sy1);
	sh_block(c, sx0 - B, ey, sx0, sy1 + B, sx0, sy0, sx1, sy1);
}
static void window_box(UiCanvas *c, int x, int y, int w, int h, uint32_t edge, uint32_t fill)
{
	window_shadow(c, x, y, w, h);
	rrect_outline(c, x - 1, y - 1, w + 2, h + 2, 13, 1, (edge & 0x00FFFFFFu) | 0x90000000u);   // (a soft rim)
	rrect(c, x, y, w, h, 12, fill);
	ui_rect(c, x + 12, y + 1, w - 24, 1, UI_RGBA(0xFF, 0xFF, 0xFF, 0x14));
}
// a rounded rectangle of a see-through colour set as it is (not blended: drawn again it stays the same), its curved
// edges smoothed (the edge pixel blended by its coverage)
static void rrect_set(UiCanvas *c, int x, int y, int w, int h, int r, uint32_t col)
{
	if (r * 2 > h) r = h / 2;
	if (r * 2 > w) r = w / 2;
	const unsigned a = col >> 24;
	for (int yy = 0; yy < h; yy++) {
		const int d = yy < r ? r - yy : (yy >= h - r ? yy - (h - r - 1) : 0);
		if (d <= 0) {
			ui_set_rect(c, x, y + yy, w, 1, col);
			continue;
		}
		const float dy = (float)d - 0.5f, e = (float)r - sqrtf((float)(r * r) - dy * dy);   // (the edge, from the side)
		const int in = (int)ceilf(e);
		const unsigned cov = (unsigned)(((float)in - e) * 255.0f);
		ui_set_rect(c, x + in, y + yy, w - 2 * in, 1, col);
		if (in > 0 && cov) {
			const uint32_t ec = (col & 0x00FFFFFFu) | ((a * cov / 255) << 24);
			ui_rect(c, x + in - 1, y + yy, 1, 1, ec);
			ui_rect(c, x + w - in, y + yy, 1, 1, ec);
		}
	}
}
#define WIN_R 0    // the options' corners (the whole screen: square)
// the glass: see-through over the game; over the game list (drawn in this same canvas, so a colour set over it would
// cut a hole to the screen) solid
static int s_win_solid;
static uint32_t glass_col(void) { return s_win_solid ? theme()->glass | 0xFF000000u : theme()->glass; }
// the options' glass (the whole screen, or the page's part of it)
static void glass_box(UiCanvas *c, int x, int y, int w, int h)
{
	rrect_set(c, x, y, w, h, WIN_R, glass_col());
}
static char s_title[96];
static int draw_brand(UiCanvas *c, int x, int y, float scale);
static const char *fit_text(const char *s, float sc, int w, char *buf, int n);
static int s_list_mode;
// the header: the logo, then the game's title, a hairline under them
static void header_draw(UiCanvas *c)
{
	const int bw = draw_brand(c, 24, HDR_H / 2 + 11, 1.15f);
	ui_rect(c, 0, HDR_H - 1, SCREEN_W, 1, theme()->line);
	if (s_list_mode || !s_title[0])
		return;
	const int tx = 24 + bw + 22;
	ui_rect(c, tx - 12, HDR_H / 2 - 9, 1, 18, theme()->rim);
	char nb[160], fb[160];
	snprintf(nb, sizeof(nb), "%s%s", RBX_NO_TR, s_title);   // (a name: not translated)
	const char *f = fit_text(nb, 1.0f, SCREEN_W - tx - 24, fb, sizeof(fb));
	ui_text(c, tx, HDR_H / 2 + 8, COL_ITEM, 1.0f, f == fb ? fb : nb);
}
// s drawn in lines of at most w pixels (broken at the last space, or anywhere for text without spaces), '\n' a new
// line; returns the y under the last line
static int wrap_text(UiCanvas *c, int x, int y, int w, int lh, uint32_t col, float sc, const char *s)
{
	char line[256];
	while (*s) {
		int n = 0, sp = -1;
		const char *p = s;
		while (*p && *p != '\n') {
			const unsigned char ch = (unsigned char)*p;
			const int cl = ch >= 0xF0 ? 4 : ch >= 0xE0 ? 3 : ch >= 0xC0 ? 2 : 1;
			if (n + cl >= (int)sizeof(line))
				break;
			memcpy(line + n, p, (size_t)cl);
			line[n + cl] = 0;
			if (n > 0 && ui_text_width(sc, line) > w)
				break;
			if (*p == ' ')
				sp = n;
			n += cl;
			p += cl;
		}
		if (*p && *p != '\n' && sp > 0) {
			n = sp;
			p = s + sp + 1;
		}
		line[n] = 0;
		ui_text(c, x, y, col, sc, line);
		y += lh;
		s = *p == '\n' ? p + 1 : p;
	}
	return y;
}
// the reinstall window over the list (the enlarged memory mode missing, update.h): red title band, the steps, and
// "Press any button" once it can close (ready)
static void memwarn_draw(UiCanvas *c, int ready)
{
	const uint32_t red = UI_RGBA(0xE0, 0x30, 0x30, 0xFF);
	const int mw = 880, mh = 330, mx = (SCREEN_W - mw) / 2, my = (SCREEN_H - mh) / 2;
	ui_rect(c, 0, 0, SCREEN_W, SCREEN_H, COL_BG);
	window_box(c, mx, my, mw, mh, red, COL_PANEL);
	rrect_outline(c, mx - 4, my - 4, mw + 8, mh + 8, 10, 3, red);
	rrect(c, mx, my, mw, 64, 6, red);
	ui_text_clip(c, mx + 28, my + 44, COL_TEXT, 1.25f, T("Reinstall ReBOX"), mx + 28, mx + mw - 20);
	int y = wrap_text(c, mx + 28, my + 108, mw - 56, 32, COL_WARN, 0.9f,
		T("ReBOX started without its full memory: some games run slowly."));
	wrap_text(c, mx + 28, y + 10, mw - 56, 32, COL_TEXT, 0.85f,
		T("Install the latest VPK with VitaShell over this one, then restart the Vita. Settings, saves and ROMs are kept. Updates inside ReBOX are off until then."));
	if (ready)
		ui_text(c, mx + 28, my + mh - 22, COL_DIM, 0.8f, T("Press any button"));
}
// the menu background: one colour per row (vertical gradient; the list also gets its header and footer bands). Filled
// row by row: copying a whole-screen image took 8 ms on the device
static uint32_t blend_px(uint32_t d, uint32_t c)
{
	const unsigned a = c >> 24;
	uint32_t o = 0xFF000000u;
	for (int k = 0; k < 24; k += 8)
		o |= ((((d >> k) & 0xFF) * (255 - a) + ((c >> k) & 0xFF) * a + 127) / 255) << k;
	return o;
}
#define LIST_FOOT_H 40 // the list's footer band (one line of button help)
static const uint32_t *theme_rows(int bands)
{
	static uint32_t rows[2][SCREEN_H];
	static int made_gen = -1;
	const Theme *th = theme();
	if (made_gen != s_theme_gen) {
		made_gen = s_theme_gen;
		const ThemeDef *d = &s_theme_def[s_theme_cur];
		const uint32_t band = th->band & 0xFFFFFFu, sep = th->sep & 0xFFFFFFu;
		for (int y = 0; y < SCREEN_H; y++) {
			const int t = y * 256 / (SCREEN_H - 1);
			rows[0][y] = rows[1][y] = mix(d->top, d->bot, t, 0xFF); // deep -> bright
			if (y < TITLE_H - 8)
				rows[1][y] = blend_px(rows[1][y], band | 0x50000000u);
			else if (y == TITLE_H - 8 || y == SCREEN_H - LIST_FOOT_H)
				rows[1][y] = blend_px(rows[1][y], sep | 0x60000000u);
			else if (y > SCREEN_H - LIST_FOOT_H)
				rows[1][y] = blend_px(rows[1][y], band | 0x60000000u);
		}
	}
	return rows[bands ? 1 : 0];
}
// the list's background over a still preview (user 11-14): the Graphite theme's background under the picture (whatever the
// theme), the picture over it at 60% (video.c), and the list's own background fully see-through (alpha 0) so the text
// drawn over it stays opaque. theme_rows_see: the see-through rows for the canvas; s_under_cv: the graphite rows
static UiCanvas *s_under_cv;
// the theme's own background rows as an under layer (the list's canvas see-through always: no preview, the theme under
// it; a preview, Graphite and the picture or video. The switch needs no redraw of the canvas: no hitch, user 11-15)
static UiCanvas *s_under_theme_cv;
static const ReiTex *under_theme(void)
{
	static int made_gen = -1;
	const uint32_t *op = theme_rows(1);
	if (made_gen != s_theme_gen || !s_under_theme_cv) {
		if (!s_under_theme_cv)
			s_under_theme_cv = ui_canvas(-1, 0, 0, 8, SCREEN_H);
		if (!s_under_theme_cv)
			return NULL;
		ui_fill_rows(s_under_theme_cv, op, 0, 0, 8, SCREEN_H);
		ui_commit(s_under_theme_cv);
		made_gen = s_theme_gen;
	}
	return ui_tex(s_under_theme_cv);
}
static const uint32_t *theme_rows_see(void)
{
	static uint32_t rows[SCREEN_H];   // (all 0: see-through)
	static int made;
	if (!made) {
		static const uint8_t black[3] = { 0, 0, 0 };
		static const uint8_t white[3] = { 0xFF, 0xFF, 0xFF };
		const ThemeDef *d = &s_theme_def[RBX_THEME_GRAPHITE];
		static uint32_t op[SCREEN_H];
		const uint32_t band = mix(d->top, black, 170, 0xFF) & 0xFFFFFFu, sep = mix(d->edge, white, 60, 0xFF) & 0xFFFFFFu;
		for (int y = 0; y < SCREEN_H; y++) {   // (as theme_rows(1), in Graphite's colours)
			op[y] = mix(d->top, d->bot, y * 256 / (SCREEN_H - 1), 0xFF);
			if (y < TITLE_H - 8)
				op[y] = blend_px(op[y], band | 0x50000000u);
			else if (y == TITLE_H - 8 || y == SCREEN_H - LIST_FOOT_H)
				op[y] = blend_px(op[y], sep | 0x60000000u);
			else if (y > SCREEN_H - LIST_FOOT_H)
				op[y] = blend_px(op[y], band | 0x60000000u);
		}
		if (!s_under_cv)
			s_under_cv = ui_canvas(-1, 0, 0, 8, SCREEN_H);
		if (s_under_cv) {
			ui_fill_rows(s_under_cv, op, 0, 0, 8, SCREEN_H);
			ui_commit(s_under_cv);
			made = 1;
		}
	}
	return rows;
}
// premultiplied d towards premultiplied s by al / 255 (a fade to the see-through background: blending over it would
// leave the faded part opaque)
static uint32_t lerp_px(uint32_t d, uint32_t s, unsigned al)
{
	uint32_t o = 0;
	for (int k = 0; k < 32; k += 8)
		o |= ((((d >> k) & 0xFF) * (255 - al) + ((s >> k) & 0xFF) * al + 127) / 255) << k;
	return o;
}

// test (log builds): the file ux0:data/rebox/shot (shotload: the loading screen's) makes the menu / list / loading
// canvas an image (ux0:data/rebox/shot.ppm, the canvas over black) and is removed
static void shot_check_as(UiCanvas *c, const char *trigger)
{
#ifdef RBX_ENABLE_LOG
	static unsigned tick;
	SceIoStat st;
	// (rbx_testfile_seen, ADR-161: a watched file looked for here only once the watcher thread saw it)
	if (++tick % 15 == 0 && rbx_testfile_seen(trigger) && sceIoGetstat(trigger, &st) >= 0) {
		sceIoRemove(trigger);
		ui_save_ppm(c, RBX_DATA_DIR "shot.tmp", UI_RGBA(0, 0, 0, 0xFF));
		sceIoRemove(RBX_DATA_DIR "shot.ppm");
		sceIoRename(RBX_DATA_DIR "shot.tmp", RBX_DATA_DIR "shot.ppm"); // (complete when it appears)
		RBX_LOG("menu: shot.ppm written");
	}
	// shotfb: the screen as shown (the canvas with everything the GPU draws over it, such as the list's row strips)
	if (tick % 15 == 7 && rbx_testfile_seen(RBX_DATA_DIR "shotfb") && sceIoGetstat(RBX_DATA_DIR "shotfb", &st) >= 0) {
		sceIoRemove(RBX_DATA_DIR "shotfb");
		SceDisplayFrameBuf dfb;
		memset(&dfb, 0, sizeof(dfb));
		dfb.size = sizeof(dfb);
		const uint32_t *fb = sceDisplayGetFrameBuf(&dfb, SCE_DISPLAY_SETBUF_NEXTFRAME) >= 0 ? (const uint32_t *)dfb.base : NULL;
		const int pitch = fb ? (int)dfb.pitch : SCREEN_W;
		FILE *f = fb ? fopen(RBX_DATA_DIR "shot.tmp", "wb") : NULL;
		if (f) {
			static uint8_t row[SCREEN_W * 3];
			fprintf(f, "P6\n%d %d\n255\n", SCREEN_W, SCREEN_H);
			for (int y = 0; y < SCREEN_H; y++) {
				for (int x = 0; x < SCREEN_W; x++) {
					const uint32_t p = fb[y * pitch + x];
					row[x * 3] = (uint8_t)p;
					row[x * 3 + 1] = (uint8_t)(p >> 8);
					row[x * 3 + 2] = (uint8_t)(p >> 16);
				}
				fwrite(row, 1, sizeof(row), f);
			}
			fclose(f);
			sceIoRemove(RBX_DATA_DIR "shot.ppm");
			sceIoRename(RBX_DATA_DIR "shot.tmp", RBX_DATA_DIR "shot.ppm");
			RBX_LOG("menu: shot.ppm written (screen)");
		}
	}
#else
	(void)c;
	(void)trigger;
#endif
}
#define shot_check(c) shot_check_as(c, RBX_DATA_DIR "shot")

// ================================ menu state ================================
static char s_set[32], s_title[96];
static UiCanvas *s_cv, *s_osd_cv, *s_fps_cv;
static int s_changed; // settings changed since the menu opened (saved on close only then)
enum { PAGE_MAIN, PAGE_STATES, PAGE_DISPLAY, PAGE_CONTROLS, PAGE_DIPS, PAGE_CHEATS, PAGE_ABOUT, PAGE_COMBO, PAGE_TURBO,
	PAGE_TOUCH, PAGE_TEDIT, PAGE_PORT, PAGE_STICK, PAGE_SETTINGS, PAGE_FOLDERS, PAGE_BIOS, PAGE_CONTENT, PAGE_SOUND,
	PAGE_FOLDER_LIST,
	PAGE_GENERAL,   // (General Key Mapping: MAME's general inputs, Controls' first row)
	PAGE_THEME,
	PAGE_AIM,
	PAGE_CMDS, PAGE_CMDEDIT, PAGE_CMDKEYS, PAGE_CMDSTEPS,
	PAGE_HOTKEYS };   // (Settings > Shortcut keys)   // (Controls > Macro input, a macro, 1P / 2P Controller > Macro keys, a macro's steps from lists)     // (Controls > Gun / Wheel / Lever: the running game's)   // (Settings > Theme: the UI theme and its own settings)
// Sound (user 11-26, issue #3): the level-following gain on or off, the volume
enum { SO_NORM, SO_VOL, SO_BACK, SO_COUNT };
// the Settings page (user 11-22) and its sub-pages (user 11-25): Folders (ROM, snap, marquee: 11-24), BIOS (Neo Geo: its
// list of BIOSes)
// (SET_THEME: the UI theme, user 11-29. Group, Sort, Clones: the game list's, in its options only, moved here from the
// options' first page, user 12-01; set_list)
// (SET_CLONE_PICK: with Clones Hide, playing a parent with clones opens the clone picker, user 12-03)
enum { SET_GAMECFG, SET_BOARDCFG, SET_LANG, SET_THEME, SET_HOTKEYS, SET_GROUP, SET_SORT, SET_LR, SET_CLONES, SET_CLONE_PICK, SET_FOLDERS, SET_BIOS, SET_REFRESH, SET_BACK, SET_COUNT };
// Settings > Theme (user 11-29: a page of its own): the theme, its music on / off and volume, its cursor sound, the
// focused title's scrolling, the Theme Store
enum { TH_LAYOUT, TH_COLOR, TH_MUSIC, TH_MVOL, TH_SFX, TH_MARQ, TH_SNAPFIT, TH_STORE, TH_BACK, TH_COUNT };
static const char *const s_marquee_name[RBX_MARQUEE_COUNT] = { "Theme", "On", "Off" };
static const char *const s_snapfit_name[RBX_SNAPFIT_COUNT] = { "Theme", "Original", "Zoom", "Stretch", "Fit" };
static const char *const s_thcolor_name[RBX_THEME_COUNT + 1] = { "Theme", "Red", "Blue", "Green", "Purple", "Orange", "Graphite", "Pink" };
#define TH_OWN_PAL (LT->palette == RBX_THEME_COUNT)   // (the theme in use has its own palette: its colours row greyed)
#define TH_HAS_MUSIC (LT->music[0] && LT->dir[0])   // (the theme in use has music: its volume row not greyed)
static int th_music_vol(void)   // the music's volume as used (percent): the setting, else the theme's
{
	return g_settings.theme_music_vol >= 0 ? g_settings.theme_music_vol : LT->music_volume;
}
// Folders (user 11-28: any number of each): a row for each kind (FD_ROM .. FD_MARQ = RBX_FOLDER_ROM .. MARQUEE), each
// opening its list (PAGE_FOLDER_LIST: the folders in their order, Add folder, Back)
enum { FD_ROM, FD_SNAP, FD_MARQ, FD_BOX, FD_ART, FD_BACK, FD_COUNT };
static int s_fd_kind;   // (the list page's kind)
static int fl_count(void) { return rbx_folder_count(s_fd_kind); }   // (list rows: the folders, then Add, then Back)
#define FL_ADD  (fl_count())
#define FL_BACK (fl_count() + 1)
enum { BI_NEOGEO, BI_BACK, BI_COUNT };
// Content Download (user 11-25): the files of the GitHub content release, each to the folder the app reads it from
enum { CT_CHEAT, CT_STORE, CT_BACK, CT_COUNT };   // (CT_STORE: the theme store, a screen of its own, themestore.inc)
static void theme_store(void);
#define CHEAT_ZIP RBX_DATA_DIR "cheats/cheat.zip"
static void content_get(int row);   // (below: the download, its progress window)
static char s_ct_msg[128];          // (the last download's result: the page's help line)
static int s_page;
// (the side bar's categories: below, by cat_list)
enum { CAT_QUICK, CAT_STATES, CAT_DISPLAY, CAT_SOUND, CAT_CONTROLS, CAT_MACROS, CAT_DIPS, CAT_CHEATS, CAT_SETTINGS,
	CAT_CONTENT, CAT_ABOUT, CAT_COUNT };
static const char *const s_cat_name[CAT_COUNT] = { "Quick menu", "Save / Load", "Display", "Sound", "Controls",
	"Macros", "DIP switches", "Cheats", "Settings", "Content Download", "About" };
static const int s_cat_page[CAT_COUNT] = { PAGE_MAIN, PAGE_STATES, PAGE_DISPLAY, PAGE_SOUND, PAGE_CONTROLS, PAGE_CMDS,
	PAGE_DIPS, PAGE_CHEATS, PAGE_SETTINGS, PAGE_CONTENT, PAGE_ABOUT };
// (the list's options: the main page is Close the app, the side bar's last row)
#define CAT_NAME(cat) ((cat) == CAT_QUICK && s_list_mode ? "Close the app" : s_cat_name[cat])
static int s_side;                    // the side bar has the focus (its rows are the categories)
static int s_cat_sel[CAT_COUNT];      // each category's row when it was left
static int s_side_y0, s_side_n, s_side_cat[CAT_COUNT];   // (where the side bar's rows were drawn: taps)
static int s_mt_wait_up; // the finger that left the touch layout editor: not a tap on the page it came back to
// rows in groups (a gap before M_STATES, M_DISPLAY and M_ABOUT): game, states, settings, about / leave.
// M_REFRESH (read the ROM folders again) only in the game list options
enum { M_RESUME, M_RESET, M_STATES, M_DISPLAY, M_CONTROLS, M_DIPS, M_CHEATS, M_GAME_SAVE, M_GAME_DEL, M_BOARD_SAVE, M_BOARD_DEL,
	M_ABOUT, M_SELECT_GAME,
	M_EXIT, M_BACK, M_REFRESH, M_GROUP, M_SETTINGS, M_CONTENT, M_SOUND, M_SORT, M_CLONES, M_SHOT, M_COUNT };
#define GROUP_GAP 10
// game list options (START in the list): no game. Only Display / Controls / Refresh / Back, global settings only
static int s_list_mode;
// the Theme page's row -> TH_* (in a game no Theme Store row: the store needs the list's memory and textures)
static int th_kind(int row) { return !s_list_mode && row >= TH_STORE ? row + 1 : row; }
#define TH_ROWS (TH_COUNT - !s_list_mode)
// main menu rows -> items (Delete only if per-game settings exist, else Save only. Back only in list options)
static int main_list(int *k)
{
	int n = 0;
	if (s_list_mode) {
		k[n++] = M_EXIT;   // (no Quick menu in the list; its page is the side bar's last row, Close the app,
		                   // Refresh ROM list in Settings)   // (the app can be closed from the list's options too; no Back: START / the
		                   // back button close them)
		return n;
	}
	// (the pages, Display, Controls ..., are categories of the side bar: this page has the game's actions)
	k[n++] = M_RESUME;
	k[n++] = M_RESET;
	k[n++] = M_SHOT;   // (the game's and the board's own settings: in Settings)
	k[n++] = M_SELECT_GAME;
	k[n++] = M_EXIT;
	return n;
}
static int main_rows(void) { int k[M_COUNT]; return main_list(k); }
// the Settings page's rows -> SET_* (the list's Group, Sort, Clones in its options only; no Group with a theme that
// fixes the grouping)
static int set_list(int *k)
{
	int n = 0;
	if (!s_list_mode) {   // (in a game: its own settings and its board's, Save or Delete)
		k[n++] = SET_GAMECFG;
		if (rbx_settings_board_name()[0])
			k[n++] = SET_BOARDCFG;
	}
	k[n++] = SET_LANG;
	k[n++] = SET_THEME;
	k[n++] = SET_HOTKEYS;
	if (s_list_mode) {
		if (!LT->grp_lock)
			k[n++] = SET_GROUP;
		k[n++] = SET_SORT;
		k[n++] = SET_LR;
		k[n++] = SET_CLONES;
		if (g_settings.list_clones)
			k[n++] = SET_CLONE_PICK;
	}
	k[n++] = SET_FOLDERS;
	k[n++] = SET_BIOS;
	if (s_list_mode)
		k[n++] = SET_REFRESH;   // (from the list options' main page to Settings)
	k[n++] = SET_BACK;
	return n;
}
static int set_rows(void) { int k[SET_COUNT]; return set_list(k); }
static int set_kind(int row)
{
	int k[SET_COUNT];
	const int n = set_list(k);
	return row >= 0 && row < n ? k[row] : SET_BACK;
}
static int set_row(int kind)
{
	int k[SET_COUNT];
	const int n = set_list(k);
	for (int i = 0; i < n; i++)
		if (k[i] == kind)
			return i;
	return 0;
}
static int main_kind(int row)
{
	int k[M_COUNT];
	const int n = main_list(k);
	return row >= 0 && row < n ? k[row] : M_RESUME;
}
enum { S_SLOT, S_SAVE, S_LOAD, S_BACK, S_COUNT };

#define D_NEON_N 7   // (user 11-22: the list's corridor knobs, in the list's options for now; the games' stay fixed)
enum { D_FPS, D_FRAMEBUF, D_FRAMESKIP, D_ASPECT, D_ROTATE, D_MONITOR, D_CROP, D_FILTER, D_SCAN, D_SCAN_STR, D_BORDER, D_BORDER_COL, D_ART_OP, D_THEME,
	D_LAYOUT, D_NEON,
	D_NEONGAP = D_NEON + D_NEON_N, D_BACK, D_COUNT };   // (D_NEONGAP: the list corridor's walls apart, user 11-22)
// the rows shown: Border color only with a border that shows it (Color, Marquee); the list's neon only in builds with
// the logger (user 11-23: fixed, debug only)
#ifdef RBX_ENABLE_LOG
#define NEON_ROWS s_list_mode
#else
#define NEON_ROWS 0
#endif
static const char *art_op_name(int k)   // (Off: opaque; then 90% .. 10%)
{
	static const char *const n[10] = { "Off", "90%", "80%", "70%", "60%", "50%", "40%", "30%", "20%", "10%" };
	return n[k >= 0 && k < 10 ? k : 0];
}
static int disp_list(int *k)
{
	int n = 0;
	for (int d = 0; d < D_COUNT; d++)
		if (d != D_LAYOUT && d != D_THEME &&   // (the theme: Settings > Theme, user 11-29; its colours too: the UI theme's)
			// (the game's view, in a game only: Monitor for a cabinet of several, Crop; user 12-01)
			(d != D_MONITOR || (!s_list_mode && rbx_screens() > 1)) && (d != D_CROP || !s_list_mode) &&
			(d != D_BORDER_COL || g_settings.border == RBX_BORDER_COLOR || g_settings.border == RBX_BORDER_MARQUEE) &&
			(d != D_ART_OP || g_settings.border == RBX_BORDER_ARTWORK) &&   // (the bezel's opacity, issue #33)
			(d < D_NEON || d > D_NEONGAP || NEON_ROWS))
			k[n++] = d;
	return n;
}
static int disp_kind(int row)
{
	int k[D_COUNT];
	const int n = disp_list(k);
	return row >= 0 && row < n ? k[row] : D_BACK;
}
// Controls (RetroArch style): Port 1 Controls, Port 2 Controls, Touch controls, menu confirm button, defaults (every
// port), back.
// Port N Controls (PAGE_PORT, s_kp = the port): device, analog stick, Set all controls, the game buttons (as many as the
// game uses, 6 in list options), coin, start, Turbo, Combo keys, reset this port, back. A key row: left / right step
// through the keys, confirm waits for the button to press (key binding).
// Turbo page: turbo key, turbo button, turbo speed, back (the port's). Touch page: on, show, edit, clear, back
enum { CK_ACT, CK_TURBO_KEY, CK_TURBO_BTN, CK_TURBO_SPEED, CK_TURBO, CK_STICK, CK_CONFIRM, CK_COMBO, CK_DEFAULTS, CK_BACK,
	CK_TOUCH, CK_T_ON, CK_T_SHOW, CK_T_EDIT, CK_T_CLEAR, CK_PORT1, CK_PORT2, CK_DEVICE, CK_BIND_ALL, CK_RESET_PORT, CK_ENGINE,
	CK_SMAP_SET, CK_SMAP_DIR, CK_ACT2, CK_GENERAL, CK_GLOBAL,
	// (the Gun / Wheel / Lever page, ADR-425: only for a game that has one)
	CK_AIM, CK_G_TOUCH, CK_G_FIRE, CK_G_RELOAD, CK_G_STICK, CK_G_MODE, CK_G_SENS, CK_G_CROSS, CK_W_STICK, CK_L_STICK,
	// (the Touch page's rear touch pad on / off; its areas are edited in the touch layout editor)
	CK_R_ON,
	CK_CMDS, CK_CMDKEYS };   // (Controls > Commands, 1P / 2P Controller > Command keys: issue #51)
#define TOUCH_ROWS 6
// Analog sticks page: per stick its row and the four directions; act = the row (stick = act / STICK_ROWS)
#define STICK_ROWS (1 + RBX_SDIR_COUNT)
#define STICK_PAGE_ROWS (2 * STICK_ROWS + 1)
static int s_nbuttons = RBX_TURBO_BUTTONS;
static int ctrl_buttons(void) { return s_list_mode ? RBX_TURBO_BUTTONS : s_nbuttons; }
// the port whose page is open (0 = Port 1 = 1P, 1 = Port 2 = 2P): its settings
static int s_kp;
// the controls the page shows: the profile of the device the player reads now (they belong to the device)
static rbx_port *prt(void) { return &g_settings.port[re_pad_player_profile(s_kp)]; }
// key binding (the rows that assign a key): confirm on the row waits for the button to use. Left / right step through
// the keys as before (no wait)
static int s_bind;          // waiting for a button
static int s_bind_all;      // Set all controls: on to the next key row after each button, until Start
static int s_bind_ready;    // every button was released since the wait began (not the confirm press itself)
static uint64_t s_bind_t;   // when the wait began: 5 s without a button cancels
#define BIND_US 5000000
// game button rows (button 1..6) -> RBX_ACT_*
static int button_act(int i) { return i < 2 ? i : RBX_ACT_B3 + (i - 2); }
// Controls page rows
// (CK_GLOBAL, Use global controls: in a game only, whose controls are its own: issue #25)
static const int s_ctrl_list[] = { CK_GENERAL, CK_PORT1, CK_PORT2, CK_ENGINE, CK_TOUCH, CK_CONFIRM, CK_GLOBAL,
	CK_DEFAULTS, CK_BACK };
#define CTRL_ROWS ((int)(sizeof(s_ctrl_list) / sizeof(s_ctrl_list[0])))
// the 2P Controller row: there with a second device to play with (re_pad_devices), or added by hand (Add on the 1P row,
// its device None until one is picked); only a hand-added one without a controller can be deleted (Delete on its row)
static int p2_shown(void) { return re_pad_player_shown(1) || g_settings.p2_added; }
static int p2_deletable(void) { return g_settings.p2_added && !re_pad_player_shown(1); }
// the running game's gun / wheel / lever (Controls > Gun, Wheel, Lever: shown only for such a game, not in list options)
// the page's player's (s_kp, 1P / 2P Controller > Gun: each player its own, ADR-426)
static int aim_shown(void) { return s_list_mode || s_kp > 1 ? 0 : rbx_core_aim_player(s_kp); }
static rbx_aim_cfg *aimc(void) { return &g_settings.aim[s_kp & 1]; }
// the Gun / Wheel / Lever page's rows (what the game has), then Back
static int aim_list(int *k)
{
	const int a = aim_shown();
	int n = 0;
	if (a & RBX_AIM_GUN) {
		static const int g[] = { CK_G_TOUCH, CK_G_FIRE, CK_G_RELOAD, CK_G_STICK, CK_G_MODE, CK_G_SENS, CK_G_CROSS };
		for (int j = 0; j < (int)(sizeof(g) / sizeof(g[0])); j++)
			k[n++] = g[j];
	}
	if (a & RBX_AIM_WHEEL)
		k[n++] = CK_W_STICK;
	if (a & RBX_AIM_LEVER)
		k[n++] = CK_L_STICK;
	k[n++] = CK_BACK;
	return n;
}
#define AIM_ROWS 10
// the controller page's row and the page's name: what the game has
static const char *aim_name(void)
{
	const int a = aim_shown();
	return (a & RBX_AIM_GUN) ? "Gun" : (a & RBX_AIM_WHEEL) && (a & RBX_AIM_LEVER) ? "Wheel / lever" :
		(a & RBX_AIM_WHEEL) ? "Wheel" : "Lever";
}
static const char *aim_title(void)
{
	const int a = aim_shown();
	const int p2 = s_kp & 1;
	return (a & RBX_AIM_GUN) ? (p2 ? "2P GUN" : "1P GUN") : (a & RBX_AIM_WHEEL) && (a & RBX_AIM_LEVER) ?
		(p2 ? "2P WHEEL / LEVER" : "1P WHEEL / LEVER") : (a & RBX_AIM_WHEEL) ? (p2 ? "2P WHEEL" : "1P WHEEL") :
		(p2 ? "2P LEVER" : "1P LEVER");
}
// Controls rows now: Port 2 only while it is shown (p2_shown), Use global controls only in a game. k may be NULL
static int ctrl_list(int *k)
{
	int n = 0;
	for (int j = 0; j < (int)(sizeof(s_ctrl_list) / sizeof(s_ctrl_list[0])); j++)
		if ((s_ctrl_list[j] != CK_PORT2 || p2_shown()) && // (hidden while 2P's controller is away and not added)
		    (s_ctrl_list[j] != CK_GLOBAL || !s_list_mode)) {
			if (k)
				k[n] = s_ctrl_list[j];
			n++;
		}
	return n;
}
static int ctrl_rows(void) { return ctrl_list(NULL); }
// Port page: rows before the buttons, and after the buttons, coin and start
static const int s_port_head[] = { CK_DEVICE, CK_STICK, CK_BIND_ALL };
static const int s_port_tail[] = { CK_AIM, CK_TURBO, CK_COMBO, CK_CMDKEYS, CK_RESET_PORT, CK_BACK };
#define PORT_HEAD ((int)(sizeof(s_port_head) / sizeof(s_port_head[0])))
#define PORT_TAIL_ALL ((int)(sizeof(s_port_tail) / sizeof(s_port_tail[0])))
// (CK_AIM, Gun / Wheel / Lever: only while the running game has one for this player)
// (CK_CMDKEYS, Macro keys: in a game only, they are its family's)
static int port_tail_shown(int k) { return (k != CK_AIM || aim_shown()) && k != CK_CMDKEYS; }   // (macro keys: the Macros page)
static int port_tail_n(void)
{
	int n = 0;
	for (int j = 0; j < PORT_TAIL_ALL; j++)
		n += port_tail_shown(s_port_tail[j]);
	return n;
}
static int port_tail_at(int i)
{
	for (int j = 0; j < PORT_TAIL_ALL; j++)
		if (port_tail_shown(s_port_tail[j]) && i-- == 0)
			return s_port_tail[j];
	return CK_BACK;
}
#define PORT_TAIL port_tail_n()
#define PORT_TAIL_AT(j) port_tail_at(j)
// the player reads no device (Device None, or its controller away with nothing free): its page has only Device and Back
// (the controls belong to a device: with none there is nothing to set)
static int port_none(void) { return re_pad_port(s_kp) < 0; }
// an action's rows: its key, then one row for each more key (CK_ACT2: act = the action + (which more key + 1) * 256)
#define ACT2_ACT(v) ((v) & 0xFF)
#define ACT2_X(v) (((v) >> 8) - 1)
#define KEY_PENDING (RBX_KEY_NONE + 1) // (a more key waiting for its button)
static int act_extras(int a)
{
	int n = 0;
	while (n < RBX_KEY_EXTRA && prt()->keyx[a][n] != RBX_KEY_NONE)
		n++;
	return n;
}
static void act_remove(int a, int x) // (the ones after it move up)
{
	for (; x + 1 < RBX_KEY_EXTRA; x++)
		prt()->keyx[a][x] = prt()->keyx[a][x + 1];
	prt()->keyx[a][RBX_KEY_EXTRA - 1] = RBX_KEY_NONE;
}
// a twin-stick game's second joystick on the page (the running game's; not in list options)
static int ctrl_twin(void) { return !s_list_mode && rbx_core_twin_stick(); }
// the running game's pedals of the page's player (user 12-03: a player's controls, each controller its own keys)
static int ctrl_pedals(void) { return s_list_mode || s_kp > 1 ? 0 : rbx_core_pedals(s_kp + 1); }
static int ctrl_npedals(void) { return __builtin_popcount((unsigned)ctrl_pedals()); }
// a rotary joystick or dial (rbx_core_spin) on the second stick: only its left / right (Rotate / Dial Left, Right)
static int ctrl_spin(void) { return ctrl_twin() ? rbx_core_spin() : 0; }
static int ctrl_rows2(void) { return ctrl_twin() ? (ctrl_spin() ? 2 : 4) : 0; }
static int ctrl_acts(void) { return ctrl_buttons() + ctrl_rows2() + ctrl_npedals() + 2; }
// the actions on the page: the game's buttons, its second joystick (twin-stick games), its pedals, coin, start
static int act_of(int j)
{
	const int b = ctrl_buttons(), r = ctrl_rows2(), np = ctrl_npedals();
	if (j < b)
		return button_act(j);
	if (j < b + r)
		return (r == 2 ? RBX_ACT_R_LEFT : RBX_ACT_R_UP) + (j - b);
	if (j < b + r + np) {
		for (int k = 0, i = 0; k < 3; k++)
			if ((ctrl_pedals() >> k) & 1 && i++ == j - b - r)
				return RBX_ACT_PEDAL1 + k;
	}
	return j == b + r + np ? RBX_ACT_COIN : RBX_ACT_START;
}
// an action the running game uses (its buttons, its second joystick, coin, start)
static int act_used(int a)
{
	for (int j = 0; j < ctrl_acts(); j++)
		if (act_of(j) == a)
			return 1;
	return 0;
}
static int act_rows(void)
{
	int n = 0;
	for (int j = 0; j < ctrl_acts(); j++)
		n += 1 + act_extras(act_of(j));
	return n;
}
static int port_rows(void) { return port_none() ? 2 : PORT_HEAD + act_rows() + PORT_TAIL; }
static int port_kind(int i, int *act)
{
	*act = -1;
	if (port_none())
		return i == 0 ? CK_DEVICE : CK_BACK;
	if (i < PORT_HEAD)
		return s_port_head[i];
	i -= PORT_HEAD;
	for (int j = 0; j < ctrl_acts(); j++) {
		const int a = act_of(j), ne = act_extras(a);
		if (i == 0) {
			*act = a;
			return CK_ACT;
		}
		if (i <= ne) {
			*act = a | i << 8;
			return CK_ACT2;
		}
		i -= 1 + ne;
	}
	return i < PORT_TAIL ? PORT_TAIL_AT(i) : CK_BACK;
}
// row of a key action on the Port page
static int port_row_of_act(int act)
{
	int r = PORT_HEAD;
	for (int j = 0; j < ctrl_acts(); j++) {
		if (act_of(j) == act)
			break;
		r += 1 + act_extras(act_of(j));
	}
	return r;
}
// row of a kind on the Controls page (coming back from a sub page) or the Port page
static int ctrl_row_of(int kind)
{
	int k[CTRL_ROWS];
	const int n = ctrl_list(k);
	for (int j = 0; j < n; j++)
		if (k[j] == kind)
			return j;
	return 0;
}
static int port_row_of(int kind)
{
	for (int j = 0; j < PORT_HEAD; j++)
		if (s_port_head[j] == kind)
			return j;
	for (int j = 0; j < PORT_TAIL; j++)
		if (PORT_TAIL_AT(j) == kind)
			return PORT_HEAD + act_rows() + j;
	return 0;
}
// current row's kind: Controls, Port, Turbo or Touch
static int row_kind(int i, int *act)
{
	*act = -1;
	if (s_page == PAGE_TURBO)
		return i < 3 ? CK_TURBO_KEY + i : CK_BACK;
	if (s_page == PAGE_STICK) {
		*act = i;
		return i >= 2 * STICK_ROWS ? CK_BACK : i % STICK_ROWS ? CK_SMAP_DIR : CK_SMAP_SET;
	}
	if (s_page == PAGE_PORT)
		return port_kind(i, act);
	if (s_page == PAGE_AIM) {
		int k[AIM_ROWS];
		const int n = aim_list(k);
		return i >= 0 && i < n ? k[i] : CK_BACK;
	}
	if (s_page == PAGE_TOUCH) {
		static const int k[TOUCH_ROWS] = { CK_T_ON, CK_T_SHOW, CK_T_EDIT, CK_T_CLEAR, CK_R_ON, CK_BACK };
		return i >= 0 && i < TOUCH_ROWS ? k[i] : CK_BACK;
	}
	int k[CTRL_ROWS];
	const int n = ctrl_list(k);
	return i >= 0 && i < n ? k[i] : CK_BACK;
}
#define CTRL_PAGE (s_page == PAGE_CONTROLS || s_page == PAGE_TURBO || s_page == PAGE_TOUCH || s_page == PAGE_PORT || \
	s_page == PAGE_STICK || s_page == PAGE_AIM)
static const char *act_name(int act)
{
	static const char *const n[RBX_ACT_COUNT] = { "Button 1", "Button 2", "Coin", "Start", "Button 3", "Button 4", "Button 5",
		"Button 6", "2nd stick Up", "2nd stick Down", "2nd stick Left", "2nd stick Right", "Pedal", "Pedal 2", "Pedal 3" };
	// a button's name in the running game: MAME's ("Button 2 (R Paddle Forward)") or a pedal it works ("Button 1 (Pedal)")
	const int b = act == RBX_ACT_ATTACK ? 0 : act == RBX_ACT_JUMP ? 1 : act >= RBX_ACT_B3 && act <= RBX_ACT_B6 ? act - RBX_ACT_B3 + 2 : -1;
	const char *what = b >= 0 && !s_list_mode ? rbx_core_button_label(b) : NULL;
	const int sp = (act == RBX_ACT_R_LEFT || act == RBX_ACT_R_RIGHT) ? ctrl_spin() : 0;
	if (sp) {   // (Button 5 / 6's key turns it too while the game has no such button: input.c)
		static char ns[2][64];
		const int r = act == RBX_ACT_R_RIGHT, bk = prt()->keymap[r ? RBX_ACT_B6 : RBX_ACT_B5];
		const char *nm = T(sp == 1 ? (r ? "Rotate Right" : "Rotate Left") : (r ? "Dial Right" : "Dial Left"));
		if (s_nbuttons < (r ? 6 : 5) && bk < RBX_KEY_COUNT)
			snprintf(ns[r], sizeof(ns[r]), "%s (+ %s)", nm, T(rbx_key_name(bk)));
		else
			snprintf(ns[r], sizeof(ns[r]), "%s", nm);
		return ns[r];
	}
	if (what) {
		static char nb[6][64];
		snprintf(nb[b], sizeof(nb[b]), "%s (%s)", T(n[act]), T(what));
		return nb[b];
	}
	return n[act];
}

// ---- General Key Mapping (PAGE_GENERAL): the running game's general inputs (rbx_core.h RBX_GEN_*: test / service
// switches, tilt, pedals, throttle ...; every one in list options), then Back. A row's key is a key or two keys pressed
// together on any device (settings.h rbx_gen_key): confirm waits for it, Square clears it. Under an input's row, a row for
// each more key it has (as a player's key rows: Triangle or the row's button adds one; on a more key's row takes it away)
// the wait for a general input's key: the first device a key goes down on; one key is taken when it is let go (a second
// one may still come), two keys down together at once
static int s_gb_prof;
static uint32_t s_gb_keys;
static int s_gb_add = -1;   // (a more key being given: its input * RBX_GEN_KEYS + key; its row shows while it waits)
static int gen_extras(int g)   // (its more keys, packed from key 1)
{
	int n = 0;
	while (1 + n < RBX_GEN_KEYS && g_settings.gen[g][1 + n].keys)
		n++;
	return n;
}
// the page's rows: an input's key (input * RBX_GEN_KEYS), then its more keys (+ 1 ...)
static int gen_list(int *r)
{
	int n = 0;
	for (int i = 0; i < RBX_GEN_COUNT; i++)
		if (s_list_mode || rbx_core_general(i)) {
			r[n++] = i * RBX_GEN_KEYS;
			const int x = gen_extras(i);
			for (int s = 1; s <= x; s++)
				r[n++] = i * RBX_GEN_KEYS + s;
			if (s_gb_add == i * RBX_GEN_KEYS + 1 + x)
				r[n++] = s_gb_add;
		}
	return n;
}
static int gen_rows(void) { int r[RBX_GEN_COUNT * RBX_GEN_KEYS]; return gen_list(r) + 1; }
static int gen_code(int row)   // (-1: Back)
{
	int r[RBX_GEN_COUNT * RBX_GEN_KEYS];
	const int n = gen_list(r);
	return row >= 0 && row < n ? r[row] : -1;
}
static int gen_of(int row) { const int c = gen_code(row); return c < 0 ? -1 : c / RBX_GEN_KEYS; }
static int gen_slot(int row) { const int c = gen_code(row); return c < 0 ? 0 : c % RBX_GEN_KEYS; }
static int gen_row_of(int code)
{
	int r[RBX_GEN_COUNT * RBX_GEN_KEYS];
	const int n = gen_list(r);
	for (int i = 0; i < n; i++)
		if (r[i] == code)
			return i;
	return 0;
}
// a more key taken away: the ones after it move up
static void gen_remove(int g, int s)
{
	for (; s + 1 < RBX_GEN_KEYS; s++)
		g_settings.gen[g][s] = g_settings.gen[g][s + 1];
	g_settings.gen[g][RBX_GEN_KEYS - 1].keys = 0;
}
static int bits_n(uint32_t v) { int n = 0; for (; v; v &= v - 1) n++; return n; }

// combo keys in screen order (Square, Triangle, Cross, Circle, L, R) and the choices for one key: None, then every pair
// (then Select, Start, the sticks' directions: keys too; the d-pad's directions only as keys a combo presses)
static const int s_combo_order[RBX_COMBO_TGT] = { RBX_KEY_SQUARE, RBX_KEY_TRIANGLE, RBX_KEY_CROSS, RBX_KEY_CIRCLE,
	RBX_KEY_L, RBX_KEY_R, RBX_KEY_L2, RBX_KEY_R2, RBX_KEY_L3, RBX_KEY_R3, RBX_KEY_SELECT, RBX_KEY_START,
	RBX_KEY_LUP, RBX_KEY_LDOWN, RBX_KEY_LLEFT, RBX_KEY_LRIGHT, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT,
	RBX_KEY_DUP, RBX_KEY_DDOWN, RBX_KEY_DLEFT, RBX_KEY_DRIGHT };
// the keys the combo windows list (the d-pad's eight directions together)
#define COMBO_PICKS 28
static const int s_combo_pick[COMBO_PICKS] = { RBX_KEY_SQUARE, RBX_KEY_TRIANGLE, RBX_KEY_CROSS, RBX_KEY_CIRCLE,
	RBX_KEY_L, RBX_KEY_R, RBX_KEY_L2, RBX_KEY_R2, RBX_KEY_L3, RBX_KEY_R3, RBX_KEY_DUP, RBX_KEY_DDOWN, RBX_KEY_DLEFT,
	RBX_KEY_DRIGHT, RBX_KEY_DUL, RBX_KEY_DUR, RBX_KEY_DDL, RBX_KEY_DDR, RBX_KEY_SELECT, RBX_KEY_START, RBX_KEY_LUP,
	RBX_KEY_LDOWN, RBX_KEY_LLEFT, RBX_KEY_LRIGHT, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT };
static int has_keys(int mask, int key) { const int b = rbx_key_bits(key); return b && (mask & b) == b; }
#define COMBO_PAIR_KEYS 10   // (left / right steps through the pairs of the buttons; the combo window picks any keys)
#define COMBO_CHOICES (1 + COMBO_PAIR_KEYS * (COMBO_PAIR_KEYS - 1) / 2)
#define COMBO_ROWS (RBX_COMBO_SRC + 1)
static int combo_choice(int i) // choice index -> key mask
{
	if (i <= 0)
		return 0;
	for (int a = 0, n = 1; a < COMBO_PAIR_KEYS; a++)
		for (int b = a + 1; b < COMBO_PAIR_KEYS; b++, n++)
			if (n == i)
				return (1 << s_combo_order[a]) | (1 << s_combo_order[b]);
	return 0;
}
static int combo_index(int mask) // key mask -> choice index (0 if not a pair)
{
	for (int i = 1; i < COMBO_CHOICES; i++)
		if (combo_choice(i) == mask)
			return i;
	return 0;
}


// ---- commands (issue #51): Controls > Commands edits them (PAGE_CMDS, PAGE_CMDEDIT), a controller's Command keys page
// gives keys one (PAGE_CMDKEYS, rows as the combo page's)
enum { CE_NAME, CE_RECORD, CE_PICK, CE_TEXT, CE_DELETE, CE_BACK, CE_COUNT };
static int s_cmd_i;   // the command the edit page shows (its index)
static int p2_shown(void);
// the Macros page's rows of macro keys (a player's keys page each): in a game only (the keys are the game's)
static int cmd_key_rows(void) { return s_list_mode ? 0 : 1 + p2_shown(); }
static rbx_cmd *cmd_at(int i) { return i >= 0 && i < g_settings.ncmd ? &g_settings.cmd[i] : NULL; }
static const char *cmd_label(const rbx_cmd *c, char *buf, int n)
{
	if (c && c->name[0])
		snprintf(buf, (size_t)n, RBX_NO_TR "%s", c->name);
	else
		snprintf(buf, (size_t)n, T("Macro %d"), c ? c->id : 0);
	return buf;
}
static int cmd_index(int id)   // a command's index by its id, -1 none
{
	for (int i = 0; id > 0 && i < g_settings.ncmd; i++)
		if (g_settings.cmd[i].id == id)
			return i;
	return -1;
}
// a macro's steps from lists (PAGE_CMDSTEPS): each step a direction (left / right: the eight and none) and buttons
static const int s_dir_cycle[9] = { 0, RBX_CMD_UP, RBX_CMD_UP | RBX_CMD_RIGHT, RBX_CMD_RIGHT, RBX_CMD_DOWN | RBX_CMD_RIGHT,
	RBX_CMD_DOWN, RBX_CMD_DOWN | RBX_CMD_LEFT, RBX_CMD_LEFT, RBX_CMD_UP | RBX_CMD_LEFT };
static const char *const s_dir_name[9] = { "Neutral", "Up", "Up-Right", "Right", "Down-Right", "Down", "Down-Left", "Left",
	"Up-Left" };
static const char *const s_step_btn[RBX_CMD_BTNS] = { "Button 1", "Button 2", "Button 3", "Button 4",
	"Button 5", "Button 6", "Coin", "Start" };
#define STEP_DIRS 8   // (the step window's directions: the eight, none when none is set)
#define STEP_PAD 1   // (the step window's first row: the step pressed on the pad)
static int page_items(void);
static int page_rows_all(void);
static int dir_pos(int dirs)
{
	for (int i = 0; i < 9; i++)
		if (s_dir_cycle[i] == dirs)
			return i;
	return 0;
}
static int steps_get(rbx_cmd_step *st)
{
	const rbx_cmd *c = cmd_at(s_cmd_i);
	return c ? rbx_cmd_parse(c->seq, st, RBX_CMD_STEPS) : 0;
}
static int steps_set(const rbx_cmd_step *st, int n)   // 0: too long to keep
{
	rbx_cmd *c = cmd_at(s_cmd_i);
	char t[RBX_CMD_SEQ * 4];
	if (!c)
		return 0;
	rbx_cmd_text(st, n, t, sizeof(t));
	if (strlen(t) >= sizeof(c->seq)) {
		rbx_osd_show("%s", T("No more steps fit"));
		return 0;
	}
	memcpy(c->seq, t, strlen(t) + 1);
	return 1;
}
static int step_ticks(const rbx_cmd_step *st) { return st->hold ? st->hold : RBX_CMD_FRAMES_DEF; }
// "Down-Right + Button 1 + Coin", "Button 1" (no direction), "Wait" (no keys)
static const char *step_text(const rbx_cmd_step *st, char *buf, int n)
{
	int o = snprintf(buf, (size_t)n, RBX_NO_TR "%s", st->dirs ? T(s_dir_name[dir_pos(st->dirs)]) : "");
	if (!st->dirs && !st->btns)
		snprintf(buf + o, (size_t)(n - o), "%s", T("Wait"));
	for (int k = 0; k < RBX_CMD_BTNS && o < n; k++)
		if (st->btns & (1 << k))
			o += snprintf(buf + o, (size_t)(n - o), "%s%s", o > 1 ? " + " : "", T(s_step_btn[k]));
	return buf;
}
// recording a command (the edit page's Record): the player presses the keys on the pad as in the game. Each state of
// the keys is a step held for the ticks it lasted; no keys between two steps is a wait of its ticks (before the first
// key and after the last: not kept). START: done, SELECT: the last step taken away
static int s_dirty, s_drawn_h, s_sel;   // (defined below: the panel redrawn, the row)
static int s_rec, s_rec_ready, s_rec_n, s_rec_closed;
static rbx_cmd_step s_rec_st[RBX_CMD_STEPS];
static rbx_cmd_step s_rec_prev;
static uint64_t s_rec_t0;   // (the present state of the keys since)
static void rec_add(rbx_cmd_step st, uint64_t us)   // the state held us microseconds: a step (or more, past the most ticks)
{
	int t = (int)((us + 8333) / 16667);
	if (t < 1)
		t = 1;
	while (t > 0 && s_rec_n < RBX_CMD_STEPS) {
		st.hold = (uint8_t)(t > RBX_CMD_HOLD_MAX ? RBX_CMD_HOLD_MAX : t);
		s_rec_st[s_rec_n++] = st;
		t -= st.hold;
	}
}
static void cmd_type(rbx_cmd *cm)   // the steps written as text (the keyboard)
{
	char t[RBX_CMD_SEQ];
	if (cm && rbx_ime_input("Macro: 1-9 directions, a-h keys, *N held N frames, 5*N a wait", cm->seq, t, sizeof(t))) {
		rbx_cmd_step st[RBX_CMD_STEPS];
		if (!t[0] || rbx_cmd_parse(t, st, RBX_CMD_STEPS) > 0) {
			snprintf(cm->seq, sizeof(cm->seq), "%s", t);
			rbx_cmd_fill_hold(cm);   // (a step without *N: the default ticks, written out)
			s_changed = 1;
		} else
			rbx_osd_show("%s", T("Not a macro: use 1-9, a-h and spaces"));
	}
	s_drawn_h = 0;
}
static void rec_begin(void)
{
	s_rec = 1;
	s_rec_ready = s_rec_n = 0;
	s_rec_closed = 1;
	memset(&s_rec_prev, 0, sizeof(s_rec_prev));
}
// the pad now as a step: directions (d-pad, left stick), game buttons by 1P's keys
static rbx_cmd_step rec_read(uint32_t bb)
{
	rbx_cmd_step st = { 0, 0, 0 };
	const rbx_port *pr = &g_settings.port[re_pad_player_profile(0)];
	if (bb & (SCE_CTRL_UP | rbx_key_mask(RBX_KEY_LUP))) st.dirs |= RBX_CMD_UP;
	if (bb & (SCE_CTRL_DOWN | rbx_key_mask(RBX_KEY_LUP + 1))) st.dirs |= RBX_CMD_DOWN;
	if (bb & (SCE_CTRL_LEFT | rbx_key_mask(RBX_KEY_LUP + 2))) st.dirs |= RBX_CMD_LEFT;
	if (bb & (SCE_CTRL_RIGHT | rbx_key_mask(RBX_KEY_LUP + 3))) st.dirs |= RBX_CMD_RIGHT;
	if ((st.dirs & (RBX_CMD_UP | RBX_CMD_DOWN)) == (RBX_CMD_UP | RBX_CMD_DOWN))
		st.dirs &= ~(RBX_CMD_UP | RBX_CMD_DOWN);
	if ((st.dirs & (RBX_CMD_LEFT | RBX_CMD_RIGHT)) == (RBX_CMD_LEFT | RBX_CMD_RIGHT))
		st.dirs &= ~(RBX_CMD_LEFT | RBX_CMD_RIGHT);
	for (int i = 0; i < RBX_TURBO_BUTTONS; i++)
		if (bb & rbx_act_bits(pr, button_act(i)) & ~(SCE_CTRL_START | SCE_CTRL_SELECT | RBX_STICK_BITS_L))
			st.btns |= (uint8_t)(1 << i);
	return st;
}
static void rec_step(uint32_t bb)   // one frame of recording
{
	const rbx_cmd_step st = rec_read(bb);
	const uint64_t now = rbx_time_us();
	if (!s_rec_ready) {   // (the confirm press let go first)
		if (!st.dirs && !st.btns) {
			s_rec_ready = 1;
			s_rec_prev = st;
			s_rec_t0 = now;
		}
		return;
	}
	if (st.dirs == s_rec_prev.dirs && st.btns == s_rec_prev.btns)
		return;
	if (s_rec_prev.dirs || s_rec_prev.btns || s_rec_n)   // (no keys before the first: not a wait)
		rec_add(s_rec_prev, now - s_rec_t0);
	s_rec_prev = st;
	s_rec_t0 = now;
	s_dirty = 1;
}
static void rec_end(int keep)
{
	rbx_cmd *c = cmd_at(s_cmd_i);
	if (s_rec == 2) {   // one step of the steps page: the keys held together, its hold kept
		rbx_cmd_step st[RBX_CMD_STEPS];
		const int n = steps_get(st);
		if (keep && s_rec_n && s_sel < n) {
			st[s_sel] = s_rec_st[0];
			steps_set(st, n);
			s_changed = 1;
		}
	} else {
		if (keep && s_rec_ready && (s_rec_prev.dirs || s_rec_prev.btns))   // (keys still held at START: their step)
			rec_add(s_rec_prev, rbx_time_us() - s_rec_t0);
		while (s_rec_n && !s_rec_st[s_rec_n - 1].dirs && !s_rec_st[s_rec_n - 1].btns)
			s_rec_n--;   // (a wait at the end: none)
		if (keep && c && s_rec_n) {
			char t[RBX_CMD_SEQ * 2];
			rbx_cmd_text(s_rec_st, s_rec_n, t, sizeof(t));
			if (strlen(t) < sizeof(c->seq)) {
				memcpy(c->seq, t, strlen(t) + 1);
				s_changed = 1;
			} else
				rbx_osd_show("%s", T("No more steps fit"));
		}
	}
	s_rec = 0;
	s_drawn_h = 0;
	s_dirty = 1;
}

// ---- duplicate keys: one Vita key that drives two different things in the running game (list options: the 6-button
// layout). func = what the key presses
enum { KF_TURBO = 16, KF_COMBO = 32, KF_CMD = 64, KF_GUN = 128 };   // (KF_GUN, + 1: a gun's trigger, reload key)
typedef struct { int key, func; const char *what; } KeyUse;
static int key_uses(KeyUse *u)
{
	int n = 0;
	for (int i = 0; i < ctrl_acts() - 2; i++) {
		const int a = act_of(i);
		if (prt()->keymap[a] < RBX_KEY_COUNT)
			u[n++] = (KeyUse){ prt()->keymap[a], a, act_name(a) };
	}
	u[n++] = (KeyUse){ prt()->keymap[RBX_ACT_COIN], RBX_ACT_COIN, "Coin" };
	u[n++] = (KeyUse){ prt()->keymap[RBX_ACT_START], RBX_ACT_START, "Start" };
	for (int a = 0; a < RBX_ACT_COUNT; a++)
		for (int x = 0; x < RBX_KEY_EXTRA; x++)
			if (prt()->keyx[a][x] < RBX_KEY_COUNT && act_used(a))
				u[n++] = (KeyUse){ prt()->keyx[a][x], a, act_name(a) };
	if (prt()->turbo_key < RBX_KEY_COUNT)
		u[n++] = (KeyUse){ prt()->turbo_key, KF_TURBO, "Turbo key" };
	for (int k = 0; k < RBX_KEY_COUNT; k++)
		if (prt()->combo[k])
			u[n++] = (KeyUse){ k, KF_COMBO + k, "a combo key" };
	for (int k = 0; k < RBX_KEY_COUNT; k++)
		if (prt()->cmdk[k])
			u[n++] = (KeyUse){ k, KF_CMD + k, "a macro key" };
	return n;
}
// another use of key that presses something else, or NULL
static const char *key_clash(int key, int func)
{
	KeyUse u[160];
	// (a gun's trigger and reload keys take their key from the player's other uses in a gun game: no duplicate)
	const int n = key >= 0 && key < RBX_KEY_COUNT && func < KF_GUN ? key_uses(u) : 0;
	for (int j = 0; j < n; j++)
		if (u[j].key == key && u[j].func != func)
			return u[j].what;
	return NULL;
}
// key and func of a Controls / Turbo row that assigns a key (0 = not such a row)
static int row_key(int kind, int act, int *key, int *func)
{
	switch (kind) {
	case CK_ACT: *key = prt()->keymap[act]; *func = act; return 1;
	case CK_ACT2: *key = prt()->keyx[ACT2_ACT(act)][ACT2_X(act)]; *func = ACT2_ACT(act); return 1;
	case CK_TURBO_KEY: *key = prt()->turbo_key; *func = KF_TURBO; return 1;
	case CK_G_FIRE: *key = aimc()->gun_fire; *func = KF_GUN; return 1;
	case CK_G_RELOAD: *key = aimc()->gun_reload; *func = KF_GUN + 1; return 1;
	default: return 0;
	}
}
// set the key of such a row
static void row_set_key(int kind, int act, int key)
{
	if (kind == CK_ACT)
		prt()->keymap[act] = key;
	else if (kind == CK_ACT2) {
		if (key == RBX_KEY_NONE)
			act_remove(ACT2_ACT(act), ACT2_X(act));
		else
			prt()->keyx[ACT2_ACT(act)][ACT2_X(act)] = key;
	} else if (kind == CK_TURBO_KEY)
		prt()->turbo_key = key;
	else if (kind == CK_G_FIRE)
		aimc()->gun_fire = key;
	else if (kind == CK_G_RELOAD)
		aimc()->gun_reload = key;
}
// name of such a row
static const char *row_key_name(int kind, int act)
{
	return kind == CK_ACT ? act_name(act) : kind == CK_ACT2 ? act_name(ACT2_ACT(act)) : kind == CK_G_FIRE ? "Gun trigger" :
		kind == CK_G_RELOAD ? "Reload" : "Turbo key";
}
// notice after a key change that made a duplicate (not while the choice window steps to a value)
static int s_quiet;
static void warn_clash(int key, int func)
{
	(void)key; // (a duplicate is shown on its row, "! duplicate": no notice, notices are for what matters)
	(void)func;
}

// DIP switch page: the groups, Test mode (a game with a test switch), Restore defaults, Back. Cheat page: (nbbatman family) two built-in cheats, the user cheat
// file's cheats (cheats/<set>.xml), Back
static int dip_items(void) { return rbx_core_dip_count() + (rbx_core_has_test() ? 1 : 0) + 2; }
static int dip_test_row(void) { return rbx_core_has_test() ? rbx_core_dip_count() : -1; }
static int dips_open(void) { return rbx_core_dip_count() > 0 || rbx_core_has_test(); }
enum { HK_STAGE, HK_HEALTH, HK_FILE, HK_BACK };
static int cheat_rows(void) { return (rbx_core_has_cheats() ? 2 : 0) + rbx_core_cheat_count() + 1; }
static int cheat_kind(int row, int *idx)
{
	const int b = rbx_core_has_cheats() ? 2 : 0;
	if (row < b)
		return row == 0 ? HK_STAGE : HK_HEALTH;
	row -= b;
	if (row < rbx_core_cheat_count()) {
		*idx = row;
		return HK_FILE;
	}
	return HK_BACK;
}
static int any_cheats(void) { return rbx_core_has_cheats() || rbx_core_cheat_count() > 0; }
static void save_dips(void)
{
	g_settings.dip_count = rbx_core_dip_raw(g_settings.dip, RBX_DIP_BYTES_MAX);
}

static int s_sel, s_main_sel, s_reset_armed, s_state_slot, s_about_scroll, s_dirty = 1;
// ---- Settings > Shortcut keys: the menu's, quick save's and quick load's keys (one or two of the Vita's buttons) ----
#define HK_DEFAULTS RBX_HK_COUNT
#define HK_ROWS (RBX_HK_COUNT + 2)   // (the keys, Restore defaults, Back)
static const char *const s_hk_name[RBX_HK_COUNT] = { "Open the menu", "Quick save", "Quick load" };
static int s_hk_bind;          // the row waiting for its keys + 1
static int s_hk_ready;         // every button was let go since the wait began
static uint32_t s_hk_mask;     // the keys pressed so far
static uint64_t s_hk_t;        // the wait's start: 5 s without a key cancels
static void hk_text(uint32_t m, char *b, int n)
{
	static const struct { uint32_t bit; const char *name; } k[] = { { SCE_CTRL_SELECT, "SELECT" }, { SCE_CTRL_START, "START" },
		{ SCE_CTRL_LTRIGGER, "L" }, { SCE_CTRL_RTRIGGER, "R" }, { SCE_CTRL_TRIANGLE, G_TRI }, { SCE_CTRL_CIRCLE, G_CIR },
		{ SCE_CTRL_CROSS, G_CRO }, { SCE_CTRL_SQUARE, G_SQU }, { SCE_CTRL_UP, "Up" }, { SCE_CTRL_DOWN, "Down" },
		{ SCE_CTRL_LEFT, "Left" }, { SCE_CTRL_RIGHT, "Right" } };
	int o = 0;
	b[0] = 0;
	for (int i = 0; i < (int)(sizeof(k) / sizeof(k[0])) && o < n; i++)
		if (m & k[i].bit)
			o += snprintf(b + o, (size_t)(n - o), "%s%s", o ? "+" : "", T(k[i].name));
	if (!o)
		snprintf(b, (size_t)n, "%s", T("None"));
}
// the footer line on the Controls pages: what the selected row does (NULL: the page's own footer)
static const char *row_help(int kind)
{
	switch (kind) {
	case CK_GENERAL: return "Keys for the cabinet's test and service switches, tilt, pedals, throttle ... (MAME's general inputs)";
	case CK_PORT1: return "1P Controller: its device, buttons, analog stick, turbo and combo keys";
	case CK_PORT2: return "2P Controller: its device, buttons, analog stick, turbo and combo keys";
	case CK_ENGINE: return "Native: the Vita's own controls. RePad: Bluetooth controllers through the RePad plugin that comes "
		"with the app (a controller as 2P). VitaControl: the VitaControl plugin installed on the Vita (1P only)";
	case CK_TOUCH: return "On-screen touch buttons: on or off, shown or not, their layout";
	case CK_CONFIRM: return "The button that confirms in the menus (the other one goes back)";
	case CK_DEFAULTS: return "Every player's buttons, analog stick, turbo and combo keys back to the defaults";
	case CK_GLOBAL: return "Delete this game's own controls: it uses the global ones (set in the game list's options) again";
	case CK_DEVICE: return "The device this player reads. Auto: the Vita for 1P, then the controllers in order";
	case CK_STICK: return "What each direction of the left and right analog stick presses";
	case CK_SMAP_SET: return "The whole stick as the d-pad, or off. Or set each direction below";
	case CK_SMAP_DIR: return "What this direction presses, in addition to the buttons";
	case CK_BIND_ALL: return "Press each button in turn, from Button 1 to Start";
	case CK_ACT: return "Confirm, then press the button or tilt a stick. Left / Right: all keys, a whole stick too. Triangle or +: one more key";
	case CK_ACT2: return "One more key for this action. Confirm: press another. Left / Right: all keys";
	case CK_TURBO: return "A key that repeats a game button while it is held";
	case CK_COMBO: return "Keys that press two keys together";
	case CK_CMDS: return "Macro input: input sequences, as a dash or a special move, that a macro key plays";
	case CK_CMDKEYS: return "Keys that play a macro (Controls > Macro input)";
	case CK_RESET_PORT: return "This player's buttons, analog stick, turbo and combo keys back to the defaults";
	case CK_TURBO_KEY: return "The key that repeats the turbo button while held (None: off). Confirm, then press the key. Square: None";
	case CK_TURBO_BTN: return "The game button the turbo key repeats";
	case CK_TURBO_SPEED: return "How fast the turbo button repeats";
	case CK_T_ON: return "The touch buttons press their keys";
	case CK_T_SHOW: return "The touch buttons are drawn over the game";
	case CK_T_EDIT: return "Add, move and resize touch buttons and give them keys";
	case CK_T_CLEAR: return "Remove every touch button (press twice)";
	case CK_R_ON: return "The rear touch pad's areas press their keys (Edit touch layout, SELECT: rear)";
	case CK_AIM: return "Light gun, wheel and lever controls";
	case CK_G_TOUCH: return "Touch the screen to aim and fire";
	case CK_G_FIRE: return "The key that fires the gun (None: off). Confirm, then press the key. Square: None";
	case CK_G_RELOAD: return "The key that fires off the screen (None: off). Confirm, then press the key. Square: None";
	case CK_G_STICK: return "The stick that aims the gun";
	case CK_G_MODE: return "Position: where the stick points. Move: the stick moves the aim";
	case CK_G_SENS: return "How fast the aim follows the stick";
	case CK_G_CROSS: return "The aim point drawn over the game";
	case CK_W_STICK: return "The stick that turns the wheel (the d-pad turns it too)";
	case CK_L_STICK: return "The stick that moves the lever (the d-pad moves it too)";
	default: return NULL;
	}
}
// the other pages' rows
static const char *page_row_help(void)
{
	switch (s_page) {
	case PAGE_MAIN:
		switch (main_kind(s_sel)) {
		case M_RESUME: return "Back to the game";
		case M_RESET: return "Start the game again from power-on";
		case M_STATES: return "Save the game at this point or load it again";
		case M_DISPLAY: return "Screen size, rotation, filter, scanlines, border and FPS";
		case M_SETTINGS: return "The app's language and its other settings";
		case M_CONTENT: return "Download extra files from ReBOX's GitHub (cheats ...)";
		case M_SOUND: return "Volume and the automatic level of the sound";
		case M_CONTROLS: return "Controllers, input engine, buttons, analog stick, turbo, combo keys and touch buttons";
		case M_DIPS: return "The board's DIP switches: difficulty, lives, coins and the game's other settings";
		case M_CHEATS: return "Start stage, infinite health and the cheats of cheats/<set>.xml";
		case M_GAME_SAVE: return "Keep the display and control settings as they are now for this game only";
		case M_GAME_DEL: return "This game uses the global settings again";
		case M_BOARD_SAVE: return "Keep the display and control settings as they are now for every game of this board";
		case M_BOARD_DEL: return "The games of this board use the global settings again (a game's own settings stay)";
		case M_SHOT: return "Save the paused game screen to the screenshot folder; the game list shows it when the game has no snap";
		case M_ABOUT: return "Version, credits and licenses";
		case M_SELECT_GAME: return "Back to the game list";
		case M_EXIT: return "Close the app";
		case M_BACK: return "Close the options";
		case M_REFRESH: return "Read the ROM folders again (ROMs copied while the app runs)";
		case M_GROUP: return "How the game list is grouped: machine, board maker, year, genre, rating, publisher, or all the games";
		case M_SORT: return "The games' order: by name, A to Z or Z to A, or by rating (best first)";
		case M_CLONES: return "Hide: only the parent sets are listed (and searched), not their clones";
		}
		return NULL;
	case PAGE_DISPLAY:
		switch (disp_kind(s_sel)) {
		case D_FPS: return "Frames per second in a corner of the game picture";
		case D_FRAMEBUF: return "1 frame: the game may run a frame ahead to even out slow frames (input about 17 ms later). Auto: on for the games that need it";
		case D_FRAMESKIP: return "Frames run but not drawn. Auto: when the game falls behind. 1 / 2: only every 2nd / 3rd frame drawn";
		case D_ASPECT: return "4:3, 14:9 (between 4:3 and full), the full screen, or the largest whole-number scale";
		case D_ROTATE: return "Auto: vertical games upright. Vertical L / R: hold the Vita turned, the controls turn with it";
		case D_MONITOR: return "This game's monitors side by side: all of them, or only one (kept for this game)";
		case D_CROP: return "Cut the picture's sides, as MAME's cropped view (Neo Geo's bars at the edges; kept for this game)";
		case D_FILTER: return "Smooth or sharp pixels";
		case D_SCAN: return "Scanlines over the game picture, as on an arcade monitor";
		case D_SCAN_STR: return "How dark the scanlines are";
		case D_BORDER: return "Beside the game picture (4:3, Integer): black, a graphic, a color, or the marquee on a color";
		case D_ART_OP: return "How much of the MAME artwork (bezel) shows: Off (all), or 90% to 10%";
		case D_BORDER_COL: return "The border color (Border: Color, Marquee)";
		case D_THEME: return "The colors of the menus";
		case D_LAYOUT: return "The game list's layout (themes in ux0:data/rebox/themes/, see THEMES.md)";
		}
		if (disp_kind(s_sel) == D_NEONGAP)
			return "How far apart the list's neon walls are (the middle of the screen between them)";
		if (disp_kind(s_sel) >= D_NEON && disp_kind(s_sel) < D_BACK)
			return "The game list's neon background (for now: to be fixed once set)";
		return NULL;
	case PAGE_SETTINGS:
		switch (set_kind(s_sel)) {
		case SET_GAMECFG: return rbx_settings_has_game() ? "This game uses the global settings again" :
			"Keep the display and control settings as they are now for this game only";
		case SET_BOARDCFG: return rbx_settings_has_board() ? "The games of this board use the global settings again (a game's own settings stay)" :
			"Keep the display and control settings as they are now for every game of this board";
		case SET_FOLDERS: return "Other folders for ROMs, snaps and marquees (e.g. RetroArch's)";
		case SET_BIOS: return "The system BIOS a board starts with (Neo Geo: the Universe BIOS ...)";
		case SET_REFRESH: return "Read the ROM folders again (ROMs copied while the app runs)";
		case SET_THEME: return "The game list's theme, its music and sounds, and the Theme Store";
		case SET_HOTKEYS: return "The keys that open the menu, quick save and quick load";
		case SET_LANG: return "The language of the menus and messages";
		case SET_GROUP: return "How the game list is grouped: machine, board maker, year, genre, rating, publisher, or all the games";
		case SET_SORT: return "The games' order: by name, A to Z or Z to A, or by rating (best first)";
		case SET_LR: return "L/R in the game list: a page up or down, or the first game of the letter before or after";
		case SET_CLONES: return "Hide: only the parent sets are listed (and searched), not their clones";
		case SET_CLONE_PICK: return "On: playing a game with clones first shows the parent and its clones to choose from";
		}
		return NULL;
	case PAGE_THEME:
		switch (th_kind(s_sel)) {
		case TH_LAYOUT: return "The game list's theme (themes in ux0:data/rebox/themes/, see THEMES.md)";
		case TH_COLOR: return TH_OWN_PAL ? "This theme has its own colors" : "The colors of the menus";
		case TH_MUSIC: return "The theme's background music in the game list (Off: kept off for every theme)";
		case TH_MVOL: return TH_HAS_MUSIC ? "The volume of the theme's music (at first the theme's own)" : "This theme has no music";
		case TH_SFX: return "The sound the cursor makes when it moves in the game list";
		case TH_MARQ: return "A title too long for its row scrolls when it is selected. Theme: as the theme sets it";
		case TH_SNAPFIT: return "The snap in its box: Original its own size, Zoom fills the box (cut), Stretch fills it (out of shape), Fit all of it. Theme: as the theme sets it";
		case TH_STORE: return "UI themes made for ReBOX, each with its picture: download one and choose it here";
		}
		return NULL;
	case PAGE_FOLDERS:
		if (s_sel == FD_ROM)
			return "More folders searched for ROM zips, in their order (after roms/), e.g. RetroArch's";
		if (s_sel == FD_SNAP)
			return "Folders where snaps are looked for first, in their order: <set>.png / .jpg, or RetroArch's thumbnail names";
		if (s_sel == FD_MARQ)
			return "Folders where marquees are looked for first, in their order: <set>.png / .jpg, or RetroArch's thumbnail names";
		if (s_sel == FD_BOX)
			return "Folders of box art (layout themes), in their order: <set>.png / .jpg, or RetroArch's Named_Boxarts names";
		if (s_sel == FD_ART)
			return "MAME artwork folders (bezels), in their order: <set>/default.lay and its pictures. Border Graphic, not when the Vita is turned upright";
		return NULL;
	case PAGE_FOLDER_LIST:
		if (s_sel < fl_count())
			return "Change this folder (the folder browser). Square: remove it";
		return s_sel == FL_ADD ? "Add a folder to the end of the list (the folder browser)" : NULL;
	case PAGE_HOTKEYS:
		return s_sel < RBX_HK_COUNT ? (s_sel == RBX_HK_MENU ? "Confirm, then press one key or two together"
			: "Confirm, then press one key or two together. Square: none")
			: s_sel == HK_DEFAULTS ? "SELECT+START: the menu, SELECT+L: quick save, SELECT+R: quick load" : NULL;
	case PAGE_BIOS:
		return s_sel == BI_NEOGEO ? "The Neo Geo BIOS (its file in the game's zip or neogeo.zip). From the next game start" : NULL;
	case PAGE_SOUND:
		if (s_sel == SO_NORM)
			return "On: quiet and loud games played at a like level (it follows the game's level). Off: the game's own level";
		return s_sel == SO_VOL ? "The volume of the games' sound" : NULL;
	case PAGE_GENERAL:
		if (gen_of(s_sel) >= 0 && gen_slot(s_sel))
			return "One more key for this input. Confirm: press another. Triangle: delete it";
		if (gen_of(s_sel) == RBX_GEN_THROTTLE_UP || gen_of(s_sel) == RBX_GEN_THROTTLE_DOWN)
			return "Moves the throttle lever while held; it stays where it is left. Confirm: press a key or two. Square: none";
		return gen_of(s_sel) >= 0 ? "Confirm, then press a key, or two keys together, on any controller. Square: none" : NULL;
	case PAGE_CONTENT:
		if (s_sel == CT_CHEAT && s_ct_msg[0])
			return s_ct_msg;
		if (s_sel == CT_STORE)
			return "UI themes made for ReBOX, each with its picture: download one and choose it in Settings > Theme";
		return s_sel == CT_CHEAT ? "MAME cheats for every game (cheat.zip, about 8 MB) into cheats/: Cheats in the game's menu" : NULL;
	case PAGE_STATES:
		switch (s_sel) {
		case S_SLOT: return "The slot to save to or load from";
		case S_SAVE: case S_LOAD: {
			static char hb[160];
			char kn[48];
			const int sv = s_sel == S_SAVE;
			hk_text(g_settings.hotkey[sv ? RBX_HK_SAVE : RBX_HK_LOAD], kn, sizeof(kn));
			snprintf(hb, sizeof(hb), T(sv ? "Save the game in this slot (in the game: %s)" : "Load this slot (in the game: %s)"),
				kn);
			return hb;
		}
		}
		return NULL;
	case PAGE_COMBO:
		return s_sel < RBX_COMBO_SRC ? "This key presses the keys picked here together (None: it is itself). Back: done. Square: None" : NULL;
	case PAGE_CMDS:
		return s_sel < g_settings.ncmd_shown ? "Confirm: edit this macro" : s_sel == g_settings.ncmd_shown ? "Make a new macro"
			: s_sel <= g_settings.ncmd_shown + cmd_key_rows() ? "The keys that play the macros in this game and its other versions" : NULL;
	case PAGE_CMDEDIT:
		switch (s_sel) {
		case CE_NAME: return "The macro's name";
		case CE_RECORD: return "Press the keys on the pad as in the game (facing right): how long each is held is kept. START: done";
		case CE_PICK: return "Each step from lists: a direction (diagonals too) and buttons, Coin, Start";
		case CE_TEXT: return "Write it: 1-9 directions as a keypad (6 forward, 2 down, 3 down-forward), a-f buttons 1-6, g Coin, h Start, *N held N frames (60 frames = 1 s), 5*N a wait, spaces between steps";
		case CE_DELETE: return "Delete this macro";
		}
		return NULL;
	case PAGE_CMDSTEPS:
		return s_sel < page_rows_all() - 3 ? "Left/Right: how long it is held (60 frames = 1 s). Confirm: the pad, direction, buttons and its place. Square: delete the step"
			: s_sel == page_rows_all() - 3 ? "One more step at the end"
			: s_sel == page_rows_all() - 2 ? "A wait at the end: no keys for a while (Left/Right: how long)" : NULL;
	case PAGE_CMDKEYS:
		return s_sel < RBX_COMBO_SRC ? "A press plays the macro once (held left: mirrored). Square: None" : NULL;
	case PAGE_DIPS:
		if (s_sel < rbx_core_dip_count())
			return "A DIP switch of the board, as on the cabinet. Some settings take effect after Reset game";
		if (s_sel == dip_test_row())
			return "The board's test menu (settings kept in the game's EEPROM)";
		return s_sel == dip_items() - 2 ? "Every DIP switch back to the game's defaults" : NULL;
	case PAGE_CHEATS: {
		int ci = 0;
		switch (cheat_kind(s_sel, &ci)) {
		case HK_STAGE: return "The stage a new game starts at (it applies when a new game starts)";
		case HK_HEALTH: return "1P never loses health";
		case HK_FILE: return rbx_core_cheat_name(ci);   // (its whole name: the row cuts a long one)
		default: return NULL;
		}
	}
	default:
		return NULL;
	}
}
static int s_help_scroll;   // the footer help is longer than the line: it scrolls (the menu is drawn every frame)
static int s_help_key = -1; // page and row the help belongs to (scrolling starts over on another row)
static uint64_t s_help_t0;
// VitaControl keeps RePad out: the window that offers to switch it off and restart the Vita
// a restart the chosen input engine needs, asked when Back leaves Controls (0 = none):
// 1 RePad chosen, VitaControl keeps it out: switch VitaControl off and restart
// 2 VitaControl chosen, its plugin list line is commented out: switch it on and restart
// 3 VitaControl chosen and listed, but not running since the last restart: restart
static int s_vc_ask;
static int engine_restart_ask(void)
{
	if (g_settings.input_engine == RE_PAD_ENGINE_REPAD)
		return !re_pad_plugin() && re_pad_vitacontrol_listed() ? 1 : 0;
	if (g_settings.input_engine == RE_PAD_ENGINE_VITACONTROL) {
		const int st = re_pad_vitacontrol_state();
		if (st == RE_PAD_VC_OFF)
			return 2;
		if (st == RE_PAD_VC_ON && !re_pad_vitacontrol_running())
			return 3;
	}
	return 0;
}
static int s_drawn_h; // panel height currently drawn on the menu canvas (0 = other content)
static uint32_t s_prev_buttons;
static uint32_t s_bind_prev; // the bound player's buttons last frame
static void bind_begin(int all)
{
	s_bind = 1;
	s_bind_all = all;
	s_bind_ready = 0;
	s_bind_t = rbx_time_us();
	s_bind_prev = ~0u; // (pressed only after a release)
	s_dirty = 1;
}
// one more key for an action: its row appears and waits for the button (cancelled: the row goes)
static void key_add(int act)
{
	const int x = act_extras(act);
	if (x >= RBX_KEY_EXTRA)
		return;
	prt()->keyx[act][x] = KEY_PENDING;
	s_sel = port_row_of_act(act) + 1 + x;
	s_changed = 1;
	bind_begin(0);
}
// General Key Mapping: an input's row gets one more key (its row appears and waits for the key); a more key's row goes
static void gen_add_del(int row)
{
	const int g = gen_of(row), s = gen_slot(row);
	if (g < 0)
		return;
	if (s) {
		gen_remove(g, s);
		s_sel = gen_row_of(g * RBX_GEN_KEYS);
	} else {
		const int x = gen_extras(g);
		if (1 + x >= RBX_GEN_KEYS)
			return;
		s_gb_add = g * RBX_GEN_KEYS + 1 + x;
		s_sel = gen_row_of(s_gb_add);
		s_gb_keys = 0;
		bind_begin(0);
	}
	s_changed = 1;
	s_dirty = 1;
}

// About: vertically scrolling text (empty string = blank line, starting with '#' = heading line)
static const char *const s_about[] = {
	"#ReBOX for Vita",
	"Version " RBX_VERSION " (" RBX_VERSION_DATE ")",
	"Developed by Reyanon",
	"  https://github.com/Reyanon",
	"",
	"'Re', an emulator project for the PS Vita",
	"Games (c) their makers. ROM images are not included.",
	"Not affiliated with or endorsed by any of the makers.",
	"Free software: GNU GPL (see LICENSE).",
	"",
	"#Open source used",
	"MAME - board drivers, video and sound chips, and the CPU cores",
	"  (ARM, ARM7, HuC6280, HD6309, i386, 8080, Konami, M37710, 6502,",
	"  6800, 6805, 6809, M740, MCS-48 / 51, NEC V20-V35, PIC16C5x,",
	"  SH-2, SH-3, TLCS-90, TMS320C1x, TMS34010, TMS57002, uPD7810,",
	"  V60, ADSP-2100)",
	"  https://github.com/mamedev/mame",
	"Musashi - 68000 core (MIT)",
	"  https://github.com/kstenerud/Musashi",
	"superzazu/z80 - Z80 core (MIT)",
	"  https://github.com/superzazu/z80",
	"ymfm - Yamaha FM sound chips (BSD-3-Clause)",
	"  https://github.com/aaronsgiles/ymfm",
	"PCSX-ReARMed - PlayStation core for the PS1-based boards",
	"  (GPL-2.0-or-later files only)",
	"  https://github.com/notaz/pcsx_rearmed",
	"taiHEN - kernel hooks of the helper module (PS button, CPU3)",
	"  https://github.com/yifanlu/taiHEN",
	"CoreUnlocker80000H - the fourth CPU core unlock method",
	"catver.ini, bestgames.ini - game genres and ratings",
	"  (MAME_SupportFiles, AntoPISA)",
	"  https://github.com/AntoPISA/MAME_SupportFiles",
	"RePad - Bluetooth controllers (MIT)",
	"  https://github.com/Reyanon/RePad",
	"VitaSDK - toolchain, newlib, pthread, system stubs",
	"  https://github.com/vitasdk",
	"libvita2d - graphics",
	"  https://github.com/xerpi/libvita2d",
	"Mbed TLS - update check (HTTPS)",
	"  https://github.com/Mbed-TLS/mbedtls",
	"libpng (used by libvita2d)",
	"  https://github.com/pnggroup/libpng",
	"libjpeg-turbo (used by libvita2d)",
	"  https://github.com/libjpeg-turbo/libjpeg-turbo",
	"zlib - ROM zip reading",
	"  https://github.com/madler/zlib",
	"newlib - C library",
	"  https://sourceware.org/newlib",
	"",
	"License texts: LICENSE and the third-party notices in the source repository.",
};
#define ABOUT_LINES ((int)(sizeof(s_about) / sizeof(s_about[0])))
#define ABOUT_VISIBLE 12

static void ensure_canvases(void)
{
	ui_init();
	if (!s_cv)
		s_cv = ui_canvas(0, 0, 0, SCREEN_W, SCREEN_H);
	if (!s_osd_cv)
		s_osd_cv = ui_canvas(2, 0, 0, SCREEN_W, 40);
	if (!s_fps_cv)
		s_fps_cv = ui_canvas(3, SCREEN_W - 4 - 240, 4, 240, 32); // top right (rbx_fps_tick aligns the box right)
}

void rbx_menu_init(void)
{
	ensure_canvases();
}

void rbx_menu_fini(void)
{
	ui_fini();
}

void rbx_menu_set_game(const char *set, const char *title, int buttons)
{
	s_nbuttons = buttons < 2 ? 2 : buttons > RBX_TURBO_BUTTONS ? RBX_TURBO_BUTTONS : buttons;
	for (int i = 0; i < RBX_PROFILES; i++)
		if (g_settings.port[i].turbo_btn > s_nbuttons)
			g_settings.port[i].turbo_btn = 1;
	snprintf(s_set, sizeof(s_set), "%s", set);
	snprintf(s_title, sizeof(s_title), "%s", title ? title : set);
	s_page = PAGE_MAIN;
	s_sel = s_main_sel = 0;
	s_side = 0;
	memset(s_cat_sel, 0, sizeof(s_cat_sel));
	rbx_menu_states_changed();
}

// save state slots of the running game: used or not, and when (read when the game starts and after a save, not when
// the menu opens: ten file stats held the menu up; the
// emulation is stopped then)
static int s_slot_used[RBX_STATE_SLOTS];
static SceDateTime s_slot_time[RBX_STATE_SLOTS];

void rbx_menu_states_changed(void)
{
	for (int k = 0; k < RBX_STATE_SLOTS; k++) {
		char path[128];
		SceIoStat st;
		rbx_state_path(k, path, sizeof(path));
		if (s_set[0] && rbx_core_state_pending(path)) {   // (saved, its file still being written: now)
			s_slot_used[k] = 1;
			sceRtcGetCurrentClock(&s_slot_time[k], 0);   // (UTC, as a file's mtime)
			continue;
		}
		s_slot_used[k] = s_set[0] && sceIoGetstat(path, &st) >= 0 && st.st_size > 0;
		if (s_slot_used[k])
			s_slot_time[k] = st.st_mtime;
	}
	s_dirty = 1;
}

static int s_pop_top = -1;   // (the choice window's scroll: -1 = put around the current value when it opens)
// (user 11-25: the dropdown scrolls by pixels, eased; a drag moves it with the finger, a flick goes on and slows)
static float s_pop_pos, s_pop_tgt, s_pop_vel;
static int s_pop_drag, s_pop_seen = -1, s_pop_n, s_pop_vis;
static int s_keep_place, s_pop, s_pop_sel; // menu closed with SELECT+START (keep its page); choice window open, its row
// The PS button belongs to the app everywhere (locked for the system from the start). One press opens the menu (in a
// game) or the options (in the game list) and closes them again like SELECT+START; nothing while loading. Only a
// double press goes to the home screen: the app lets go of the lock and the kernel helper presses PS for the system
#define RBX_KCTRL_LOADED 0x8002D013u // taiLoadStartKernelModule: already loaded (device)
static int s_kctrl = -1;    // kernel helper usable (module/rbx_kctrl.skprx): 1 yes, -1 no
static int s_cpu3_hooked;   // (rbx_kctrl_cpu3: the kernel helper's CPU3 unlock made by this run)
static int s_ps_locked;     // the system's PS button handling locked by the app
static unsigned s_ps_one, s_ps_two; // helper counts already acted on (single, double presses)
static uint64_t s_ps_home_t; // when a double press sent the app home (lock taken again a while later)
static volatile int s_ps_mx;     // (ps_lock from the frame loop and from the watch thread)
static volatile uint64_t s_ps_beat; // the frame loop's last ps_poll
static void ps_lock_do(int on);
static void ps_lock(int on)
{
	while (__atomic_exchange_n(&s_ps_mx, 1, __ATOMIC_ACQUIRE))
		sceKernelDelayThread(100);
	ps_lock_do(on);
	__atomic_store_n(&s_ps_mx, 0, __ATOMIC_RELEASE);
}
static void ps_lock_do(int on)
{
	if (s_kctrl < 0 || on == s_ps_locked)
		return;
	const int r = on ? sceShellUtilLock(SCE_SHELL_UTIL_LOCK_TYPE_PS_BTN_2) : sceShellUtilUnlock(SCE_SHELL_UTIL_LOCK_TYPE_PS_BTN_2);
	RBX_LOG("menu: PS button %s (%08x)", on ? "locked" : "unlocked", (unsigned)r);
	(void)r;
	s_ps_locked = on;
	if (on) { // (presses made while unlocked are not acted on)
		const unsigned st = reiKCtrlPsState();
		s_ps_one = st & 0x7FFF;
		s_ps_two = (st >> 15) & 0x7FFF;
	}
}
// before the app exits or relaunches itself: give the PS button back to the system (a relaunch with the shell lock
// still held sometimes left the new process unable to start, error C1-2569-2)
void rbx_ps_release(void)
{
	ps_lock(0);
	if (s_kctrl > 0 && s_cpu3_hooked) {   // (the CPU3 unlock is the system's: given back too)
		reiKCtrlCpu3(0, NULL);
		s_cpu3_hooked = 0;
	}
}
// CPU3 for the app's threads (the CoreUnlocker80000H plugin's patch made by the kernel helper when the check's code is
// the verified one; else, or with RBX_DATA_DIR "nocpu3", CPU3 stays closed and the threads plan for three cores; the
// unlock is given back when the thread test still finds CPU3 closed). hook 0 (CPU3 already open: a
// plugin or another app's unlock): nothing hooked, only this module's unlock left by a run that did not exit is taken
// over, to be given back at exit
void rbx_kctrl_cpu3(int hook)
{
	if (s_kctrl <= 0) {
		RBX_LOG("cpu3: unlock not tried (no kernel helper)");
		return;
	}
	SceIoStat st;
	const int off = hook && sceIoGetstat(RBX_DATA_DIR "nocpu3", &st) >= 0;
	if (off)
		hook = 0;
	unsigned int info[4] = { 0, 0, 0, 0 };
	const int r = reiKCtrlCpu3(hook ? 1 : -1, info);
	s_cpu3_hooked = info[3] == 1;
	RBX_LOG("cpu3: unlock %d (%s; SceKernelThreadMgr NID %08x, code %08x %08x)", r,
	        off ? "off: nocpu3" : !hook ? (s_cpu3_hooked ? "already open, ours taken over" : "already open, not ours")
	        : r == 1 ? "hooked" : r == 2 ? "code differs from the verified one" : r == 0 ? "not hooked" : "failed", info[0],
	        info[1], info[2]);
}
// the unlock made but CPU3 still closed (the thread test after it): given back at once
void rbx_kctrl_cpu3_undo(void)
{
	if (s_kctrl <= 0 || !s_cpu3_hooked)
		return;
	reiKCtrlCpu3(0, NULL);
	s_cpu3_hooked = 0;
	RBX_LOG("cpu3: unlock released (CPU3 still closed after it)");
}
// The home screen also when the frame loop does not run (a game stopped at a black screen, a load that does not end):
// a double PS press goes home from this thread, and so does a single one once the frame loop has not looked at the
// button for 2 s
static int ps_watch(SceSize args, void *argp)
{
	(void)args; (void)argp;
	unsigned one0 = 0, two0 = 0;
	int seen = 0;
	for (;;) {
		sceKernelDelayThread(30000);
		if (!__atomic_load_n(&s_ps_locked, __ATOMIC_ACQUIRE)) {
			seen = 0;   // (presses made while unlocked are not acted on)
			continue;
		}
		const unsigned st = reiKCtrlPsState(), one = st & 0x7FFF, two = (st >> 15) & 0x7FFF;
		if (!seen) {
			one0 = one;
			two0 = two;
			seen = 1;
			continue;
		}
		const int stale = rbx_time_us() - s_ps_beat > 2000000;
		if (two != two0 || (stale && one != one0 && !(st & (1u << 30)))) {
			RBX_LOG("menu: PS %s, home", two != two0 ? "double press" : "press with the frame loop stopped");
			s_ps_home_t = rbx_time_us();   // (first: the frame loop takes the lock again only 1.5 s after it)
			ps_lock(0);
			reiKCtrlGoHome();
			seen = 0;
			continue;
		}
		one0 = one;
	}
	return 0;
}
// Load the kernel helper at start (module/rbx_kctrl.skprx in the VPK). Its syscall is linked into this app only if the module was loaded before the app
// started (a call right after a first load crashed on the device), so a first load since boot restarts the app once
// (argument "kctrl"); the module then stays loaded until the Vita reboots
void rbx_kctrl_init(int restarted)
{
	const SceUID m = taiLoadStartKernelModule("ux0:app/RBOX00001/module/rbx_kctrl.skprx", 0, NULL, 0); // (the kernel cannot open app0:)
	// (the module name has a version, rbx_kctrl_v2: a module of an older build may still be loaded until reboot)
	if (m >= 0 && !restarted) {
		static char *const av[] = { "kctrl", NULL };
		sceAppMgrLoadExec("app0:eboot.bin", av, NULL);
	}
	s_kctrl = (unsigned)m == RBX_KCTRL_LOADED ? 1 : -1;
	RBX_LOG("kctrl: %08x (%s)", (unsigned)m, s_kctrl > 0 ? "ready" : "not available");
	if (s_kctrl > 0) {
		sceShellUtilInitEvents(0);
		ps_lock(1);
		s_ps_beat = rbx_time_us();
		const SceUID t = sceKernelCreateThread("rbx_pswatch", ps_watch, 0x10000100 - 10, 0x2000, 0,
		                                     SCE_KERNEL_CPU_MASK_USER_ALL, NULL);   // (any core: the stopped thread may hold one)
		if (t >= 0)
			sceKernelStartThread(t, 0, NULL);
	}
}
int rbx_kctrl_ready(void) { return s_kctrl > 0; } // (the update installs through it)
// call every frame anywhere: 1 once per single PS press, when PS is let go (PS + START takes a screenshot, the menu must
// not cover it: START while PS is held drops that press); a double press goes home
static int s_ps_pending; // a single press counted, PS still held
static int ps_poll(void)
{
	if (s_kctrl < 0)
		return 0;
	s_ps_beat = rbx_time_us();
	if (!s_ps_locked) {
		if (rbx_time_us() - s_ps_home_t > 1500000)
			ps_lock(1); // (back from the home screen)
		return 0;
	}
	const unsigned st = reiKCtrlPsState(), one = st & 0x7FFF, two = (st >> 15) & 0x7FFF;
	if (two != s_ps_two) {   // (a double press: home from ps_watch)
		s_ps_two = two;
		s_ps_one = one;
		s_ps_pending = 0;
		return 0;
	}
	if (one != s_ps_one) {
		s_ps_one = one;
		s_ps_pending = 1;
	}
	if (!s_ps_pending)
		return 0;
	if (st & (1u << 30)) { // still held: START with it is the system's screenshot
		SceCtrlData pad;
		if (sceCtrlPeekBufferPositive(0, &pad, 1) >= 0 && (pad.buttons & SCE_CTRL_START))
			s_ps_pending = 0;
		return 0;
	}
	s_ps_pending = 0;
	return 1;
}

uint32_t rbx_menu_open_keys(void)
{
	const uint32_t k = g_settings.hotkey[RBX_HK_MENU];
	return k ? k : SCE_CTRL_SELECT | SCE_CTRL_START;
}

int rbx_menu_should_open(uint32_t buttons)
{
	const int combo = (buttons & MENU_OPEN_COMBO) == MENU_OPEN_COMBO;
	const int prev_combo = (s_prev_buttons & MENU_OPEN_COMBO) == MENU_OPEN_COMBO;
	const int ps = ps_poll();
	const int open = (combo && !prev_combo) || ps;
	s_prev_buttons = buttons; // so the same press does not act right away inside the menu
	if (open) {
		s_mt_wait_up = 1; // (a finger down now, e.g. on a touch Menu button, is not a tap in the menu; none: cleared at once)
		if (!s_keep_place) { // (closed with SELECT+START or PS: opens where it was, sub pages too)
			s_page = PAGE_MAIN;
			s_sel = 0;
			s_side = 0;
		}
		s_keep_place = 0;
		s_pop = 0;
		s_bind = 0;
		s_reset_armed = 0;
		s_dirty = 1;
		s_changed = 0;
	}
	return open;
}

int rbx_menu_state_slot(void)
{
	return s_state_slot;
}

// every page's rows, its last one Back (not shown: the side bar and the back button take its place)
static int page_rows_all(void)
{
	switch (s_page) {
	case PAGE_DISPLAY: { int k[D_COUNT]; return disp_list(k); }
	case PAGE_CONTROLS: return ctrl_rows();
	case PAGE_TURBO: return 4;
	case PAGE_STICK: return STICK_PAGE_ROWS;
	case PAGE_TOUCH: return TOUCH_ROWS;
	case PAGE_AIM: { int k[AIM_ROWS]; return aim_list(k); }
	case PAGE_PORT: return port_rows();
	case PAGE_TEDIT: return 1;
	case PAGE_COMBO: return COMBO_ROWS;
	case PAGE_CMDS: return g_settings.ncmd_shown + 2 + cmd_key_rows();   // (the macros, New macro, 1P / 2P macro keys, Back)
	case PAGE_CMDEDIT: return CE_COUNT;
	case PAGE_CMDSTEPS: {   // (the steps, Add step, Add wait, Back)
		rbx_cmd_step st[RBX_CMD_STEPS];
		return steps_get(st) + 3;
	}
	case PAGE_CMDKEYS: return COMBO_ROWS;
	case PAGE_DIPS: return dip_items();
	case PAGE_CHEATS: return cheat_rows();
	case PAGE_STATES: return S_COUNT;
	case PAGE_SETTINGS: return set_rows();
	case PAGE_THEME: return TH_ROWS;
	case PAGE_FOLDERS: return FD_COUNT;
	case PAGE_FOLDER_LIST: return fl_count() + 2;
	case PAGE_BIOS: return BI_COUNT;
	case PAGE_HOTKEYS: return HK_ROWS;
	case PAGE_CONTENT: return CT_COUNT;
	case PAGE_SOUND: return SO_COUNT;
	case PAGE_GENERAL: return gen_rows();
	case PAGE_ABOUT: return ABOUT_LINES;   // (all its lines: the page scrolls as the others, user 11-25)
	default: return main_rows();
	}
}
// the rows shown: all but the last one, Back, on the pages that have it
static int page_items(void)
{
	const int n = page_rows_all();
	return s_page == PAGE_MAIN || s_page == PAGE_ABOUT || s_page == PAGE_TEDIT ? n : n - 1;
}

// ---- the side bar's categories: each a page of its own (its sub-pages under it); the main page is Quick menu ----
static int cat_list(int *k)
{
	int n = 0;
	if (!s_list_mode) {
		k[n++] = CAT_QUICK;
		k[n++] = CAT_STATES;
	}
	k[n++] = CAT_DISPLAY;
	k[n++] = CAT_SOUND;
	k[n++] = CAT_CONTROLS;
	if (!s_list_mode)
		k[n++] = CAT_MACROS;   // (the macros are a game's)
	if (!s_list_mode && dips_open())
		k[n++] = CAT_DIPS;
	if (!s_list_mode && any_cheats())
		k[n++] = CAT_CHEATS;
	k[n++] = CAT_SETTINGS;
	k[n++] = CAT_CONTENT;   // (in a game too)
	k[n++] = CAT_ABOUT;
	if (s_list_mode)
		k[n++] = CAT_QUICK;   // (the list: Close the app, the last row)
	return n;
}
// the category a page is in
static int page_cat(int page)
{
	switch (page) {
	case PAGE_STATES: return CAT_STATES;
	case PAGE_DISPLAY: return CAT_DISPLAY;
	case PAGE_SOUND: return CAT_SOUND;
	case PAGE_CONTROLS: case PAGE_PORT: case PAGE_TURBO: case PAGE_COMBO: case PAGE_STICK: case PAGE_TOUCH: case PAGE_TEDIT:
	case PAGE_GENERAL: case PAGE_AIM: return CAT_CONTROLS;
	case PAGE_CMDS: case PAGE_CMDEDIT: case PAGE_CMDSTEPS: case PAGE_CMDKEYS: return CAT_MACROS;
	case PAGE_DIPS: return CAT_DIPS;
	case PAGE_CHEATS: return CAT_CHEATS;
	case PAGE_SETTINGS: case PAGE_FOLDERS: case PAGE_FOLDER_LIST: case PAGE_BIOS: case PAGE_THEME: case PAGE_HOTKEYS:
		return CAT_SETTINGS;
	case PAGE_CONTENT: return CAT_CONTENT;
	case PAGE_ABOUT: return CAT_ABOUT;
	default: return CAT_QUICK;
	}
}
static int page_items(void);
static int page_rows_all(void);
// to a category's own page, at the row it was left on
static void cat_go(int cat)
{
	s_cat_sel[page_cat(s_page)] = s_sel;
	s_page = s_cat_page[cat];
	s_sel = s_cat_sel[cat];
	if (s_sel >= page_items())
		s_sel = 0;
	if (s_page == PAGE_ABOUT)
		s_about_scroll = 0;
	s_reset_armed = 0;
	s_pop = 0;
}
// the page is a category's own (opened from the side bar): Left goes back to the side bar there (RetroArch), its
// values are chosen with the confirm button (a choice window, or the next value)
static int top_page(void) { return s_page == s_cat_page[page_cat(s_page)]; }
// the next / previous category shown (step +1 / -1)
static void cat_step(int step)
{
	int k[CAT_COUNT];
	const int n = cat_list(k), cur = page_cat(s_page);
	int i = 0;
	while (i < n && k[i] != cur)
		i++;
	cat_go(k[((i < n ? i : 0) + step + n) % n]);
}

static void go_page(int page)
{
	if (page == PAGE_MAIN && page_cat(s_page) != CAT_QUICK) {   // (a category's own page left: back to the side bar)
		s_side = 1;
		s_reset_armed = 0;
		return;
	}
	if (s_page == PAGE_MAIN)
		s_main_sel = s_sel;
	s_page = page;
	s_sel = (page == PAGE_MAIN) ? s_main_sel : 0;
	if (page == PAGE_MAIN && s_sel >= main_rows())
		s_sel = 0;
	s_reset_armed = 0;
}
static int s_about_direct, s_close_now;   // (About opened from the list's footer: closing it goes back to the list)
// the game list's options reopened where they were closed (user 11-29: START / PS closed them in Settings, they came
// back on the first page): the page, its row and the first page's row
static int s_lo_page = -1, s_lo_sel, s_lo_main;
static void list_options_keep(void)
{
	if (s_about_direct || s_page == PAGE_TEDIT || s_page == PAGE_ABOUT) {   // (About, the touch editor: not reopened
		// there; About from the footer is closed with its flag already cleared, so its page says it)
		s_lo_page = -1;
		return;
	}
	s_lo_page = s_page;
	s_lo_sel = s_sel;
	s_lo_main = s_page == PAGE_MAIN ? s_sel : s_main_sel;
}
static void list_options_open(void)
{
	s_page = PAGE_DISPLAY;   // (no Quick menu in the list; its first category)
	s_sel = s_main_sel = 0;
	s_side = 1;
	if (s_lo_page < 0 || s_lo_page == PAGE_MAIN || page_cat(s_lo_page) == CAT_MACROS)
		return;
	s_side = 0;
	s_main_sel = s_lo_main < main_rows() ? s_lo_main : 0;
	s_page = s_lo_page;
	s_sel = s_lo_sel;
	if (s_sel >= page_items())
		s_sel = 0;
}
// back one level: Turbo and Combo keys return to their row in the Port page; a Port page and Touch to their row in
// Controls; the touch editor to the Touch page; other pages to the main page
static void page_back(void)
{
	const int from = s_page;
	if (from == PAGE_ABOUT && s_about_direct) {
		s_close_now = 1;
		return;
	}
	if (from == PAGE_TEDIT) {
		go_page(PAGE_TOUCH);
		s_sel = 2; // (Edit touch layout)
		s_mt_wait_up = 1;
		return;
	}
	if (from == PAGE_TURBO || from == PAGE_COMBO || from == PAGE_STICK) {
		go_page(PAGE_PORT);
		s_sel = port_row_of(from == PAGE_TURBO ? CK_TURBO : from == PAGE_COMBO ? CK_COMBO : CK_STICK);
		return;
	}
	if (from == PAGE_CMDKEYS) {
		go_page(PAGE_CMDS);
		s_sel = g_settings.ncmd_shown + 1 + s_kp;
		return;
	}
	if (from == PAGE_CMDSTEPS) {
		go_page(PAGE_CMDEDIT);
		s_sel = CE_PICK;
		return;
	}
	if (from == PAGE_CMDEDIT) {
		go_page(PAGE_CMDS);
		s_sel = s_cmd_i;
		return;
	}
	if (from == PAGE_CMDS) {
		go_page(PAGE_MAIN);   // (its category's own page: the side bar)
		return;
	}
	if (from == PAGE_AIM) {   // (a player's Gun page: back to its controller page)
		go_page(PAGE_PORT);
		s_sel = port_row_of(CK_AIM);
		return;
	}
	if (from == PAGE_TOUCH || from == PAGE_PORT || from == PAGE_GENERAL) {
		go_page(PAGE_CONTROLS);
		s_sel = ctrl_row_of(from == PAGE_PORT ? (s_kp ? CK_PORT2 : CK_PORT1) : from == PAGE_GENERAL ? CK_GENERAL : CK_TOUCH);
		return;
	}
	if (from == PAGE_FOLDER_LIST) {   // (a kind's list: back to its row in Folders)
		go_page(PAGE_FOLDERS);
		s_sel = s_fd_kind;
		return;
	}
	if (from == PAGE_FOLDERS || from == PAGE_BIOS || from == PAGE_THEME || from == PAGE_HOTKEYS) {   // (Settings' sub-pages)
		go_page(PAGE_SETTINGS);
		s_sel = set_row(from == PAGE_FOLDERS ? SET_FOLDERS : from == PAGE_BIOS ? SET_BIOS : from == PAGE_HOTKEYS ? SET_HOTKEYS :
			SET_THEME);
		return;
	}
	go_page(PAGE_MAIN);
}

#define REPEAT_KEYS (SCE_CTRL_UP | SCE_CTRL_DOWN | SCE_CTRL_LEFT | SCE_CTRL_RIGHT)
// held directions repeat after 300 ms, then every 60 ms. Timed by the clock, not by loop passes: a slow redraw made a
// pass-counted repeat late and slow
static uint32_t key_repeat(uint32_t held, uint32_t pressed, uint64_t *next)
{
	const uint32_t dir = held & REPEAT_KEYS;
	const uint64_t now = rbx_time_us();
	// (the repeat's time passed by far: a long stop, a theme loading, not a key held that long; one right press changed
	// the theme four times, each load 0.6 s)
	const int stalled = now > *next + 100000;
	if (!dir || (pressed & REPEAT_KEYS) || stalled) {
		*next = now + 300000;
		return pressed;
	}
	if (now >= *next) {
		*next = now + 60000;
		pressed |= dir;
	}
	return pressed;
}

static int wrap(int v, int n)
{
	return n > 0 ? (v % n + n) % n : 0;
}

// value names (items and the choice window)
static const char *const aspect[] = { "4:3", "14:9", "Full screen", "Integer" };   // (in s_aspect_order, as ReST-V)
static const int s_aspect_order[RBX_ASPECT_COUNT] = { RBX_ASPECT_4_3, RBX_ASPECT_WIDE, RBX_ASPECT_FULL, RBX_ASPECT_INT2X };
static int aspect_pos(int a)
{
	for (int i = 0; i < RBX_ASPECT_COUNT; i++)
		if (s_aspect_order[i] == a)
			return i;
	return 0;
}
static const char *const filter[] = { "Smooth", "Sharp" };
static const char *const rotate[] = { "Auto", "Off", "Vertical L", "Vertical R" };
// Monitor (a cabinet of several side by side: Outrunners, Darius ...): all of them, or one; its names by the count
static const char *monitor_name(int i)
{
	static const char *const two[] = { "All", "Left", "Right" }, *const three[] = { "All", "Left", "Center", "Right" };
	static char k[16];
	const int n = rbx_screens();
	if (n == 2 && i < 3)
		return two[i];
	if (n == 3 && i < 4)
		return three[i];
	if (!i)
		return "All";
	snprintf(k, sizeof(k), "%d", i);
	return k;
}
static const char *crop_name(int i)
{
	static char k[RBX_CROP_STEPS][16];
	if (!i)
		return "Off";
	snprintf(k[i], sizeof(k[i]), T("%d px"), RBX_CROP_PX(i));
	return k[i];
}
static const char *const framebuf[] = { "Auto", "Off", "1 frame" };
static const char *const frameskip[] = { "Off", "Auto", "1", "2" };
// Frame buffer's value as shown: Auto with what it means for the running game
static const char *framebuf_text(void)
{
	if (g_settings.frame_buffer != RBX_FRAMEBUF_AUTO)
		return framebuf[g_settings.frame_buffer];
	return s_list_mode ? "Auto" : rbx_present_auto_text();
}
static const char *const scan[] = { "Off", "CRT soft", "CRT sharp", "Every 2 px", "Every 3 px", "Every 4 px", "Grid" };
static const char *const scan_str[] = { "Light", "Medium", "Heavy" };
static const char *const border[] = { "Black", "Graphic", "Color", "Marquee" };
static const char *const border_col[] = { "Navy", "Gray", "Maroon", "Green", "Purple", "Brick", "Black", "Charcoal",
	"Silver", "White", "Blue", "Sky", "Teal", "Olive", "Forest", "Brown", "Orange", "Gold", "Red", "Wine", "Pink", "Indigo" };
static const char *const stick_dir[RBX_SDIR_COUNT] = { "Up", "Down", "Left", "Right" };
static const char *const stick_tgt[RBX_STGT_COUNT] = { "None", "Up", "Down", "Left", "Right", "Button 1", "Button 2", "Button 3",
	"Button 4", "Button 5", "Button 6", "Coin", "Start" };
// a stick's row: the whole stick as the d-pad, off, or directions set one by one
static const char *stick_state(int st)
{
	int dpad = 1, off = 1;
	for (int d = 0; d < RBX_SDIR_COUNT; d++) {
		dpad &= prt()->smap[st][d] == RBX_STGT_UP + d;
		off &= prt()->smap[st][d] == RBX_STGT_NONE;
	}
	return dpad ? "D-pad" : off ? "Off" : "Custom";
}
static const char *const turbo_speed[] = { "Fast (15/s)", "Medium (10/s)", "Slow (7.5/s)" };
static const char *const stages[RBX_STAGE_COUNT] = {
	"1 Seattle", "2 San Francisco", "3 Las Vegas", "4 Texas", "5 Florida", "6 Chicago", "Final New York",
};

// Apply display settings to the game video (in the game list there is no game video yet: rbx_video_init applies them)
static void apply_video(void)
{
	if (!s_list_mode)
		rbx_video_apply_settings();
}

static void change(int dir);
static const char *const s_group_name[RBX_GROUP_COUNT] = { "Machine", "Year", "Genre", "Publisher", "All", "Hardware",
	"Board Maker", "Game Maker", "Rating" };
// the groupings offered, in their order (Hardware no longer: user 12-05; Maker after Machine: user 12-06; Board Maker
// then Game Maker, user 12-06)
// (Game Maker hidden for now, user 12-07: the Game Maker filter looked wrong, hide it)
// (Rating after Genre, issue #45)
static const int s_group_order[RBX_GROUP_SHOWN] = { RBX_GROUP_MACHINE, RBX_GROUP_MAKER, RBX_GROUP_YEAR,
	RBX_GROUP_GENRE, RBX_GROUP_RATING, RBX_GROUP_PUBLISHER, RBX_GROUP_ALL };
static int group_pos(int g)
{
	for (int i = 0; i < RBX_GROUP_SHOWN; i++)
		if (s_group_order[i] == g)
			return i;
	return 0;
}
// (Rating, issue #45: best first, the same rating by name A-Z; RBX_SORT_RATING)
static const char *const s_sort_name[RBX_SORT_COUNT] = { "Name A-Z", "Name Z-A", "Rating" };
static const char *const s_clones_name[2] = { "Show", "Hide" };
static const char *const s_lr_name[RBX_LR_COUNT] = { "Page scroll", "Letter scroll" };
static void engine_pick(int engine);
static int engine_list(int *e);
// an item with several values opens a window listing them all on the confirm button. The values of the selected item:
// names, count (0 = not such an item), current index
#define MAX_CHOICES 256   // (the choice window scrolls: POP_VIS rows on screen)
#define POP_VIS 9
enum { CH_TEXT, CH_KEYS, CH_COMBO, CH_CMD, CH_TICK }; // how the choice window draws the values: names, button icons, key pairs,
                                             // commands with their steps
// Combo page window: s_combo_mask holds the keys picked so far (0 on the first step, which offers None or a first
// key). Each confirm adds a key until all are picked. Back closes the window and keeps the keys if two or more.
static int s_combo_mask, s_pop_keep;
static int combo_left(void) // number of keys not picked yet
{
	int n = 0;
	for (int k = 0; k < COMBO_PICKS; k++)
		n += !has_keys(s_combo_mask, s_combo_pick[k]);
	return n;
}
// key at row i of that window: None (-1) and the ten keys on the first step, then only the keys not picked yet
static int combo_pick(int i)
{
	if (!s_combo_mask)
		return i <= 0 ? -1 : s_combo_pick[i - 1];
	for (int k = 0, n = 0; k < COMBO_PICKS; k++)
		if (!has_keys(s_combo_mask, s_combo_pick[k]) && n++ == i)
			return s_combo_pick[k];
	return -1;
}
// called when the combo window closes: two or more picked keys become the key's combo
static void combo_done(void)
{
	int n = 0;
	for (int k = 0; k < RBX_KEY_ALL; k++)
		n += (s_combo_mask >> k) & 1;
	if (n >= 2) {
		prt()->combo[s_combo_order[s_sel]] = s_combo_mask;
		s_changed = 1;
	}
	s_combo_mask = 0;
}
static int s_choice_kind; // the last item_choices() listed (drawn that way)
// the layout themes' names (the folders read once a run) and the one in use
static int lt_names(const char **out, int *cur);
static void lt_step(int dir)   // the next layout theme (Settings > Theme)
{
	const char *lv[RBX_LT_MAX];
	int cur;
	const int n = lt_names(lv, &cur);
	const int k = wrap(cur + dir, n);
	snprintf(g_settings.layout, sizeof(g_settings.layout), "%s", k ? rbx_lt_id(k) : "");
	s_lt = rbx_lt();
	s_drawn_h = 0; // (its colours too)
}
static int s_lt_count;   // (0: the themes' folder read again, e.g. after the theme store installed one)
static int lt_names(const char **out, int *cur)
{
	if (!s_lt_count)
		s_lt_count = rbx_lt_list();
	const int n = s_lt_count;
	*cur = 0;
	for (int i = 0; i < n; i++) {
		out[i] = rbx_lt_name(i);
		if (i && !strcasecmp(rbx_lt_id(i), g_settings.layout))
			*cur = i;
	}
	return n;
}

static int folder_browse(int kind, int i);   // (folderbrowse.inc: the Settings' folder rows)
static int item_choices(const char **out, int *cur, const char **title)
{
	static char num[MAX_CHOICES][24];
	int n = 0;
	*cur = 0;
	*title = "";
	s_choice_kind = CH_TEXT;
	if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_GROUP) {
		for (int i = 0; i < RBX_GROUP_SHOWN; i++)
			out[i] = s_group_name[s_group_order[i]];
		*cur = group_pos(g_settings.list_group);
		*title = "Group games by";
		return RBX_GROUP_SHOWN;
	}
	if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_SORT) {
		for (int k = 0; k < RBX_SORT_COUNT; k++)
			out[k] = s_sort_name[k];
		*cur = g_settings.list_sort;
		*title = "Sort games";
		return RBX_SORT_COUNT;
	}
	if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_LR) {
		for (int k = 0; k < RBX_LR_COUNT; k++)
			out[k] = s_lr_name[k];
		*cur = g_settings.list_lr;
		*title = "L/R in the list";
		return RBX_LR_COUNT;
	}
	if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_CLONES) {
		out[0] = s_clones_name[0];
		out[1] = s_clones_name[1];
		*cur = g_settings.list_clones;
		*title = "Clones";
		return 2;
	}
	if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_CLONE_PICK) {
		out[0] = "Off";
		out[1] = "On";
		*cur = g_settings.clone_pick;
		*title = "Clone picker";
		return 2;
	}
	if (s_page == PAGE_DISPLAY) {
		const char *const *v = NULL;
		switch (disp_kind(s_sel)) {
		case D_ASPECT: v = aspect; n = RBX_ASPECT_COUNT; *cur = aspect_pos(g_settings.aspect); *title = "Screen"; break;
		case D_ROTATE: v = rotate; n = RBX_ROT_COUNT; *cur = g_settings.rotate; *title = "Rotate"; break;
		case D_MONITOR: {
			static const char *mv[9];
			n = rbx_screens() + 1;
			for (int i = 0; i < n && i < 9; i++)
				mv[i] = monitor_name(i);
			v = mv;
			*cur = g_settings.screen_sel;
			*title = "Monitor";
			break;
		}
		case D_CROP: {
			static const char *cv[RBX_CROP_STEPS];
			for (int i = 0; i < RBX_CROP_STEPS; i++)
				cv[i] = crop_name(i);
			v = cv;
			n = RBX_CROP_STEPS;
			*cur = g_settings.crop;
			*title = "Crop";
			break;
		}
		case D_FRAMEBUF: v = framebuf; n = RBX_FRAMEBUF_COUNT; *cur = g_settings.frame_buffer; *title = "Frame buffer"; break;
		case D_FRAMESKIP: v = frameskip; n = RBX_FSKIP_COUNT; *cur = g_settings.frame_skip; *title = "Frame skip"; break;
		case D_FILTER: v = filter; n = RBX_FILTER_COUNT; *cur = g_settings.filter; *title = "Filter"; break;
		case D_SCAN: v = scan; n = RBX_SCAN_COUNT; *cur = g_settings.scan_type; *title = "Scanlines"; break;
		case D_SCAN_STR: v = scan_str; n = RBX_SCAN_STRENGTH_COUNT; *cur = g_settings.scan_strength; *title = "Scanline strength"; break;
		case D_BORDER: v = border; n = RBX_BORDER_COUNT; *cur = g_settings.border; *title = "Border"; break;
		case D_ART_OP: {
			static const char *ao[10];
			for (int i = 0; i < 10; i++)
				ao[i] = art_op_name(i);
			v = ao; n = 10; *cur = g_settings.art_opacity; *title = "Artwork opacity";
			break;
		}
		case D_BORDER_COL: v = border_col; n = RBX_BCOL_COUNT; *cur = g_settings.border_color; *title = "Border color"; break;
		case D_THEME: v = s_theme_name; n = RBX_THEME_COUNT; *cur = g_settings.theme; *title = "Menu colors"; break;
		case D_LAYOUT: {
			static const char *lv[RBX_LT_MAX];
			n = lt_names(lv, cur);
			v = lv;
			*title = "Layout";
			break;
		}
		default: return 0;
		}
		for (int i = 0; i < n; i++)
			out[i] = v[i];
	} else if (CTRL_PAGE) {
		int act;
		const int k = row_kind(s_sel, &act);
		int key, func;
		if (row_key(k, act, &key, &func)) {
			// buttons 3-6 and the turbo key can also be None
			const int with_none = k == CK_TURBO_KEY || k == CK_G_FIRE || k == CK_G_RELOAD || (k == CK_ACT && act >= RBX_ACT_B3);
			n = RBX_KEY_COUNT + with_none;
			for (int i = 0; i < n; i++)
				out[i] = rbx_key_name(i);
			*cur = key;
			s_choice_kind = CH_KEYS;
			*title = row_key_name(k, act);
		} else if (k == CK_ENGINE) {
			int e[RE_PAD_ENGINE_COUNT];
			n = engine_list(e);
			for (int i = 0; i < n; i++) {
				out[i] = re_pad_engine_name(e[i]);
				if (e[i] == g_settings.input_engine)
					*cur = i;
			}
			*title = "Input engine";
		} else if (k == CK_DEVICE) {
			// the sources there are now (connected controllers only), with their devices
			int src[RE_PAD_SRC_COUNT];
			n = re_pad_sources(s_kp, src, cur);
			for (int i = 0; i < n; i++)
				out[i] = re_pad_source_text(src[i], s_devtext[i], sizeof(s_devtext[i]));
			*title = "Device";
		} else if (k == CK_TURBO_BTN) {
			n = ctrl_buttons();
			for (int i = 0; i < n; i++) {
				snprintf(num[i], sizeof(num[i]), T("Button %d"), i + 1);
				out[i] = num[i];
			}
			*cur = prt()->turbo_btn - 1;
			*title = "Turbo button";
		} else if (k == CK_TURBO_SPEED) {
			n = RBX_TURBO_SPEED_COUNT;
			for (int i = 0; i < n; i++)
				out[i] = turbo_speed[i];
			*cur = prt()->turbo_speed;
			*title = "Turbo speed";
		} else if (k == CK_SMAP_DIR) {
			static char tb[32];
			const int st = act / STICK_ROWS, d = act % STICK_ROWS - 1;
			n = RBX_STGT_COUNT;
			for (int i = 0; i < n; i++)
				out[i] = stick_tgt[i];
			*cur = prt()->smap[st][d];
			snprintf(tb, sizeof(tb), T("%s stick %s"), st ? "Right" : "Left", stick_dir[d]);
			*title = tb;
		} else if (k == CK_G_STICK || k == CK_W_STICK || k == CK_L_STICK) {
			n = RBX_AIM_STICK_COUNT;
			out[RBX_AIM_LEFT] = "Left stick";
			out[RBX_AIM_RIGHT] = "Right stick";
			*cur = k == CK_G_STICK ? aimc()->aim_stick : k == CK_W_STICK ? aimc()->wheel_stick : aimc()->lever_stick;
			*title = k == CK_G_STICK ? "Aim stick" : k == CK_W_STICK ? "Wheel stick" : "Lever stick";
		} else if (k == CK_G_MODE) {
			n = RBX_AIM_MODE_COUNT;
			out[RBX_AIM_POSITION] = "Position";
			out[RBX_AIM_MOVE] = "Move";
			*cur = aimc()->aim_mode;
			*title = "Aim mode";
		} else if (k == CK_G_SENS) {
			n = 10;
			for (int i = 0; i < n; i++) {
				snprintf(num[i], sizeof(num[i]), "%d", i + 1);
				out[i] = num[i];
			}
			*cur = aimc()->gun_sens - 1;
			*title = "Gun sensitivity";
		}
	} else if (s_page == PAGE_STATES && s_sel == S_SLOT) {
		n = RBX_STATE_SLOTS < MAX_CHOICES ? RBX_STATE_SLOTS : MAX_CHOICES;
		for (int i = 0; i < n; i++) {
			snprintf(num[i], sizeof(num[i]), T("Slot %d%s"), i, s_slot_used[i] ? "" : "  (empty)");
			out[i] = num[i];
		}
		*cur = s_state_slot;
		*title = "Save slot";
	} else if (s_page == PAGE_SOUND && s_sel == SO_VOL) {
		n = RBX_VOLUME_MAX / RBX_VOLUME_STEP + 1;
		for (int i = 0; i < n; i++) {
			snprintf(num[i], sizeof(num[i]), "%d%%", i * RBX_VOLUME_STEP);
			out[i] = num[i];
		}
		*cur = g_settings.snd_volume / RBX_VOLUME_STEP;
		*title = "Volume";
	} else if (s_page == PAGE_BIOS && s_sel == BI_NEOGEO) {   // (the Neo Geo BIOS: a dropdown, user 11-25)
		n = rbx_bios_count() < MAX_CHOICES ? rbx_bios_count() : MAX_CHOICES;
		for (int i = 0; i < n; i++)
			out[i] = rbx_bios_desc(i);
		*cur = rbx_bios_get();
		*title = "Neo Geo BIOS";
	} else if (s_page == PAGE_THEME && th_kind(s_sel) == TH_LAYOUT) {
		static const char *lv[RBX_LT_MAX];
		n = lt_names(lv, cur);
		if (n > MAX_CHOICES)
			n = MAX_CHOICES;
		for (int i = 0; i < n; i++)
			out[i] = lv[i];
		*title = "Theme";
	} else if (s_page == PAGE_THEME && th_kind(s_sel) == TH_COLOR && !TH_OWN_PAL) {
		n = RBX_THEME_COUNT + 1;
		for (int i = 0; i < n; i++)
			out[i] = s_thcolor_name[i];
		*cur = g_settings.theme_color + 1;
		*title = "Menu colors";
	} else if (s_page == PAGE_THEME && th_kind(s_sel) == TH_MVOL && TH_HAS_MUSIC) {   // (0 to 100 %, step 10)
		n = 11;
		for (int i = 0; i < n; i++) {
			snprintf(num[i], sizeof(num[i]), "%d%%", i * 10);
			out[i] = num[i];
		}
		*cur = (th_music_vol() + 5) / 10;
		*title = "Music volume";
	} else if (s_page == PAGE_THEME && th_kind(s_sel) == TH_MARQ) {
		n = RBX_MARQUEE_COUNT;
		for (int i = 0; i < n; i++)
			out[i] = s_marquee_name[i];
		*cur = g_settings.list_marquee;
		*title = "Title scrolling";
	} else if (s_page == PAGE_THEME && th_kind(s_sel) == TH_SNAPFIT) {
		n = RBX_SNAPFIT_COUNT;
		for (int i = 0; i < n; i++)
			out[i] = s_snapfit_name[i];
		*cur = g_settings.snap_fit;
		*title = "Snap display";
	} else if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_LANG && rbx_lang_count() > 0) {
		// the languages by their own names (user 11-23: the row's choice window, as the other rows)
		n = rbx_lang_count() < MAX_CHOICES ? rbx_lang_count() : MAX_CHOICES;
		for (int i = 0; i < n; i++)
			out[i] = rbx_lang_at(i)->name;
		const int li = rbx_lang_index(g_settings.language);
		*cur = li >= 0 && li < n ? li : 0;
		*title = "Language";
	} else if (s_page == PAGE_CMDKEYS && s_sel < RBX_COMBO_SRC) {   // None, then the commands (their steps beside)
		static char nb[MAX_CHOICES][RBX_CMD_NAME + 16];
		n = 1 + (g_settings.ncmd_shown < MAX_CHOICES - 1 ? g_settings.ncmd_shown : MAX_CHOICES - 1);
		out[0] = "None";
		for (int i = 1; i < n; i++)
			out[i] = cmd_label(&g_settings.cmd[i - 1], nb[i], sizeof(nb[i]));
		*cur = 1 + cmd_index(prt()->cmdk[s_combo_order[s_sel]]);
		if (*cur >= n)
			*cur = 0;
		s_choice_kind = CH_CMD;
		*title = "Macro for";
	} else if (s_page == PAGE_CMDS && s_sel == g_settings.ncmd_shown) {   // a new macro: how its keys are put in
		static const char *const m[3] = { "Press the keys on the pad", "Pick the keys from lists", "Type the steps" };
		n = 3;
		for (int i = 0; i < n; i++)
			out[i] = m[i];
		*cur = 0;
		*title = "Input method";
	} else if (s_page == PAGE_CMDSTEPS && s_sel < page_rows_all() - 3) {   // a step: its direction (one or none), buttons, Done
		static char tb[40];
		rbx_cmd_step st[RBX_CMD_STEPS];
		const int sn = steps_get(st);
		n = STEP_PAD + STEP_DIRS + RBX_CMD_BTNS + 3;
		out[0] = "Press the keys on the pad";
		for (int i = 0; i < STEP_DIRS; i++)
			out[STEP_PAD + i] = s_dir_name[i + 1];
		for (int i = 0; i < RBX_CMD_BTNS; i++)
			out[STEP_PAD + STEP_DIRS + i] = s_step_btn[i];
		out[n - 3] = "Move up";
		out[n - 2] = "Move down";
		out[n - 1] = "Done";
		*cur = s_sel < sn && st[s_sel].dirs ? STEP_PAD + dir_pos(st[s_sel].dirs) - 1 : 0;   // (no direction: no dot)
		s_choice_kind = CH_TICK;
		const int to = snprintf(tb, sizeof(tb), RBX_NO_TR);
		snprintf(tb + to, sizeof(tb) - (size_t)to, T("Step %d"), s_sel + 1);
		*title = tb;
	} else if (s_page == PAGE_COMBO && s_sel < RBX_COMBO_SRC) {
		// one key per step, since every combination would not fit in one list: None or a first key, then the others
		const int v = prt()->combo[s_combo_order[s_sel]];
		n = s_combo_mask ? combo_left() : 1 + COMBO_PICKS;
		*cur = 0;
		for (int i = 0, found = 0; i < n; i++) {
			const int key = combo_pick(i);
			out[i] = key < 0 ? "None" : rbx_key_name(key);
			if (key >= 0 && has_keys(v, key) && !found && !s_combo_mask) {
				*cur = i;
				found = 1;
			}
		}
		s_choice_kind = CH_COMBO;
		*title = "Combo for";
	} else if (s_page == PAGE_DIPS && s_sel < rbx_core_dip_count()) {
		n = rbx_core_dip_options(s_sel);
		if (n > MAX_CHOICES)
			n = MAX_CHOICES;
		for (int i = 0; i < n; i++)
			out[i] = rbx_core_dip_option_name(s_sel, i);
		*cur = rbx_core_dip_get(s_sel) < 0 ? 0 : rbx_core_dip_get(s_sel);
		*title = rbx_core_dip_name(s_sel);
	} else if (s_page == PAGE_CHEATS) {
		int ci = 0;
		const int k = cheat_kind(s_sel, &ci);
		if (k == HK_STAGE) {
			n = RBX_STAGE_COUNT;
			for (int i = 0; i < n; i++)
				out[i] = stages[i];
			*cur = g_settings.start_stage;
			*title = "Start stage";
		} else if (k == HK_FILE) {
			n = rbx_core_cheat_options(ci);
			if (n > MAX_CHOICES)
				n = MAX_CHOICES;
			for (int i = 0; i < n; i++)
				out[i] = rbx_core_cheat_option_name(ci, i);
			*cur = rbx_core_cheat_get(ci);
			*title = rbx_core_cheat_name(ci);
		}
	}
	if (s_page == PAGE_COMBO && s_sel < RBX_COMBO_SRC && s_combo_mask)
		return n; // keep listing even when only one or two keys are left
	return n >= 3 ? n : 0; // two values: the button just flips them
}
static void set_choice(int idx)
{
	const char *names[MAX_CHOICES], *title;
	int cur, n = item_choices(names, &cur, &title);
	int eact;
	if (s_page == PAGE_COMBO && s_sel < RBX_COMBO_SRC) { // combo window: each step picks one key
		const int key = combo_pick(idx);
		if (key < 0) { // None
			prt()->combo[s_combo_order[s_sel]] = 0;
			s_combo_mask = 0;
			return;
		}
		s_combo_mask |= rbx_key_bits(key);
		if (combo_left() > 0) {
			s_pop_keep = 1; // keep the window open for the next key
			return;
		}
		combo_done(); // all keys picked
		return;
	}
	if (s_page == PAGE_CMDKEYS && s_sel < RBX_COMBO_SRC) {
		if (idx >= 0 && idx <= g_settings.ncmd_shown)
			prt()->cmdk[s_combo_order[s_sel]] = idx ? g_settings.cmd[idx - 1].id : 0;
		return;
	}
	if (s_page == PAGE_CMDS && s_sel == g_settings.ncmd_shown) {   // a new macro, then its keys the way picked
		if (idx < 0 || idx > 2 || !rbx_cmd_add())
			return;
		s_cmd_i = g_settings.ncmd_shown - 1;
		go_page(idx == 1 ? PAGE_CMDSTEPS : PAGE_CMDEDIT);
		if (idx == 0) {
			s_sel = CE_RECORD;
			rec_begin();
		} else if (idx == 2) {
			s_sel = CE_TEXT;
			cmd_type(cmd_at(s_cmd_i));
		}
		return;
	}
	if (s_page == PAGE_CMDSTEPS) {   // the step from the pad, its direction, or a button on or off; the window stays until Done
		rbx_cmd_step st[RBX_CMD_STEPS];
		const int n = steps_get(st);
		if (idx == 0) {
			rec_begin();
			s_rec = 2;
			return;
		}
		idx -= STEP_PAD;
		if (s_sel < n && (idx == STEP_DIRS + RBX_CMD_BTNS || idx == STEP_DIRS + RBX_CMD_BTNS + 1)) {
			const int to = s_sel + (idx == STEP_DIRS + RBX_CMD_BTNS ? -1 : 1);   // (Move up / Move down: swapped with the next)
			if (to >= 0 && to < n) {
				const rbx_cmd_step t = st[s_sel];
				st[s_sel] = st[to];
				st[to] = t;
				steps_set(st, n);
				s_sel = to;
				s_dirty = 1;
			}
			s_pop_keep = 1;
			return;
		}
		if (s_sel < n && idx >= 0 && idx < STEP_DIRS + RBX_CMD_BTNS) {
			if (idx < STEP_DIRS)   // (the one set again: none)
				st[s_sel].dirs = st[s_sel].dirs == s_dir_cycle[idx + 1] ? 0 : (uint8_t)s_dir_cycle[idx + 1];
			else
				st[s_sel].btns ^= (uint8_t)(1 << (idx - STEP_DIRS));
			steps_set(st, n);
			s_pop_keep = 1;
		}
		return;
	}
	if (CTRL_PAGE && row_kind(s_sel, &eact) == CK_DEVICE) { // the source picked, set even when it is the one shown
		g_settings.pad_src[s_kp] = re_pad_pick_source(s_kp, idx);
		return;
	}
	if (CTRL_PAGE && row_kind(s_sel, &eact) == CK_ENGINE) {
		// the engine directly (stepping would pass RePad on the way and load it)
		int e[RE_PAD_ENGINE_COUNT];
		const int ne = engine_list(e);
		if (idx >= 0 && idx < ne && e[idx] != g_settings.input_engine)
			engine_pick(e[idx]);
		return;
	}
	if (s_page == PAGE_BIOS && s_sel == BI_NEOGEO) {
		if (idx >= 0 && idx < rbx_bios_count() && idx != rbx_bios_get()) {
			rbx_bios_set(rbx_bios_name(idx));
			snprintf(g_settings.bios_neogeo, sizeof(g_settings.bios_neogeo), "%s", rbx_bios_name(idx));
			if (!s_list_mode)
				rbx_osd_show("%s", T("The BIOS is used from the next game start"));
		}
		return;
	}
	if (s_page == PAGE_SOUND && s_sel == SO_VOL) {   // (directly: the steps stop at the ends)
		if (idx >= 0 && idx < n && idx != cur) {
			g_settings.snd_volume = idx * RBX_VOLUME_STEP;
			rbx_audio_set_level(g_settings.snd_normalize, g_settings.snd_volume);
			s_changed = 1;
		}
		return;
	}
	if (s_page == PAGE_THEME && th_kind(s_sel) == TH_MVOL) {   // (directly: the steps stop at the ends)
		if (idx >= 0 && idx < n && idx != cur) {
			g_settings.theme_music_vol = idx * 10;
			s_changed = 1;
		}
		return;
	}
	if (s_page == PAGE_SETTINGS && set_kind(s_sel) == SET_LANG) {
		// the language directly (stepping would load each language on the way)
		if (idx >= 0 && idx < n && idx != cur) {
			snprintf(g_settings.language, sizeof(g_settings.language), "%s", rbx_lang_at(idx)->code);
			rbx_lang_use(g_settings.language);
			s_theme_gen++;   // (the rows kept as textures: made again)
			s_drawn_h = 0;
			s_changed = 1;
		}
		return;
	}
	s_quiet = 1; // (the steps between pass other values: warn once at the end)
	for (int guard = 0; n && cur != idx && guard < MAX_CHOICES + 2; guard++) {
		change(+1); // the same steps as the right button (wraps, applies)
		n = item_choices(names, &cur, &title);
	}
	s_quiet = 0;
	int act, key, func;
	if (CTRL_PAGE && row_key(row_kind(s_sel, &act), act, &key, &func))
		warn_clash(key, func);
	else if (s_page == PAGE_COMBO && s_sel < RBX_COMBO_SRC && prt()->combo[s_combo_order[s_sel]])
		warn_clash(s_combo_order[s_sel], KF_COMBO + s_combo_order[s_sel]);
}

// the input engine picked (left / right or its choice window): at once, either way. VitaControl keeping RePad out is
// asked about when Back leaves Controls (switch it off and restart, or back to Native)
static void engine_pick(int engine)
{
	g_settings.input_engine = engine;
	re_pad_engine_set(engine);
	if (engine == RE_PAD_ENGINE_REPAD && !re_pad_plugin() && !re_pad_vitacontrol_listed())
		rbx_osd_show("RePad could not start: another controller plugin is running");
	s_changed = 1;
}
// the engines offered: Native, RePad, VitaControl when a plugin list names it
static int engine_list(int *e)
{
	int n = 0;
	e[n++] = RE_PAD_ENGINE_NATIVE;
	e[n++] = RE_PAD_ENGINE_REPAD;
	if (re_pad_vitacontrol_state() != RE_PAD_VC_NONE)
		e[n++] = RE_PAD_ENGINE_VITACONTROL;
	return n;
}

static void change(int dir)
{
	switch (s_page) {
	case PAGE_MAIN:
		break;
	case PAGE_DISPLAY:
		switch (disp_kind(s_sel)) {
		case D_FPS: g_settings.show_fps = !g_settings.show_fps; break;
		case D_ASPECT: g_settings.aspect = s_aspect_order[wrap(aspect_pos(g_settings.aspect) + dir, RBX_ASPECT_COUNT)]; break;
		case D_ROTATE: g_settings.rotate = wrap(g_settings.rotate + dir, RBX_ROT_COUNT); break;
		case D_MONITOR:   // (the game's alone: its view file at once)
			g_settings.screen_sel = wrap(g_settings.screen_sel + dir, rbx_screens() + 1);
			rbx_settings_save_view();
			break;
		case D_CROP:
			g_settings.crop = wrap(g_settings.crop + dir, RBX_CROP_STEPS);
			rbx_settings_save_view();
			break;
		case D_FRAMEBUF: g_settings.frame_buffer = wrap(g_settings.frame_buffer + dir, RBX_FRAMEBUF_COUNT); break;
		case D_FRAMESKIP: g_settings.frame_skip = wrap(g_settings.frame_skip + dir, RBX_FSKIP_COUNT); break;
		case D_FILTER: g_settings.filter = wrap(g_settings.filter + dir, RBX_FILTER_COUNT); break;
		case D_SCAN: g_settings.scan_type = wrap(g_settings.scan_type + dir, RBX_SCAN_COUNT); break;
		case D_SCAN_STR: g_settings.scan_strength = wrap(g_settings.scan_strength + dir, RBX_SCAN_STRENGTH_COUNT); break;
		case D_BORDER: {   // (Border color comes and goes below it: the selection stays on a row)
			g_settings.border = wrap(g_settings.border + dir, RBX_BORDER_COUNT);
			int k[D_COUNT];
			const int n = disp_list(k);
			if (s_sel >= n)
				s_sel = n - 1;
			break;
		}
		case D_BORDER_COL: g_settings.border_color = wrap(g_settings.border_color + dir, RBX_BCOL_COUNT); break;
		case D_ART_OP: g_settings.art_opacity = wrap(g_settings.art_opacity + dir, 10); break;
		case D_THEME:
			g_settings.theme = wrap(g_settings.theme + dir, RBX_THEME_COUNT);
			s_drawn_h = 0; // (every colour changes: the whole screen again)
			break;
		case D_LAYOUT: lt_step(dir); break;
		default: {
			const int dk = disp_kind(s_sel);
			if (dk == D_NEONGAP) {
				g_settings.neon_list_gap += dir * 20;
				g_settings.neon_list_gap = g_settings.neon_list_gap > 520 ? 40 : g_settings.neon_list_gap < 40 ? 520 : g_settings.neon_list_gap;
				break;
			}
			if (dk < D_NEON || dk >= D_BACK)
				return;
			const rbx_neon_param *p = &rbx_neon_params[dk - D_NEON];
			int *v = &g_settings.neon_list[dk - D_NEON];
			*v += dir * p->step;
			*v = *v > p->max ? p->min : *v < p->min ? p->max : *v;
			break;
		}
		}
		apply_video();
		s_changed = 1;
		break;
	case PAGE_CONTROLS:
	case PAGE_TURBO:
	case PAGE_STICK:
	case PAGE_TOUCH:
	case PAGE_AIM:
	case PAGE_PORT: {
		int act;
		const int k = row_kind(s_sel, &act);
		if (k == CK_ACT && act >= 0) // buttons 3-6 can also be None
			prt()->keymap[act] = wrap(prt()->keymap[act] + dir, act >= RBX_ACT_B3 ? RBX_KEY_COUNT + 1 : RBX_KEY_COUNT);
		else if (k == CK_ACT2) {
			int *v = &prt()->keyx[ACT2_ACT(act)][ACT2_X(act)];
			*v = wrap(*v + dir, RBX_KEY_COUNT);
		}
		else if (k == CK_ENGINE)
			engine_pick(re_pad_engine_step(g_settings.input_engine, dir)); // (VitaControl only when a list names it)
		else if (k == CK_DEVICE) // (through the sources there are now)
			g_settings.pad_src[s_kp] = re_pad_step_source(s_kp, dir);
		else if (k == CK_PORT1 || k == CK_PORT2) // (the player's device, as its Device row)
			g_settings.pad_src[k == CK_PORT2] = re_pad_step_source(k == CK_PORT2, dir);
		else if (k == CK_TURBO_KEY)
			prt()->turbo_key = wrap(prt()->turbo_key + dir, RBX_KEY_COUNT + 1); // + None (off)
		else if (k == CK_TURBO_BTN) // 1..number of game buttons
			prt()->turbo_btn = wrap(prt()->turbo_btn - 1 + dir, ctrl_buttons()) + 1;
		else if (k == CK_TURBO_SPEED)
			prt()->turbo_speed = wrap(prt()->turbo_speed + dir, RBX_TURBO_SPEED_COUNT);
		else if (k == CK_SMAP_SET)
			rbx_stick_preset(prt(), act / STICK_ROWS, strcmp(stick_state(act / STICK_ROWS), "D-pad"));
		else if (k == CK_SMAP_DIR) {
			int *v = &prt()->smap[act / STICK_ROWS][act % STICK_ROWS - 1];
			*v = wrap(*v + dir, RBX_STGT_COUNT);
		}
		else if (k == CK_T_ON)
			g_settings.touch_keys = !g_settings.touch_keys;
		else if (k == CK_T_SHOW)
			g_settings.touch_show = !g_settings.touch_show;
		else if (k == CK_R_ON)
			g_settings.rear.on = !g_settings.rear.on;
		else if (k == CK_CONFIRM)
			g_settings.menu_confirm = wrap(g_settings.menu_confirm + dir, RBX_CONFIRM_COUNT);
		else if (k == CK_G_TOUCH) {   // (one screen: one player's touch gun at a time)
			aimc()->touch_gun = !aimc()->touch_gun;
			if (aimc()->touch_gun)
				g_settings.aim[!(s_kp & 1)].touch_gun = 0;
		}
		else if (k == CK_G_FIRE)
			aimc()->gun_fire = wrap(aimc()->gun_fire + dir, RBX_KEY_COUNT + 1);   // + None
		else if (k == CK_G_RELOAD)
			aimc()->gun_reload = wrap(aimc()->gun_reload + dir, RBX_KEY_COUNT + 1);
		else if (k == CK_G_STICK)
			aimc()->aim_stick = wrap(aimc()->aim_stick + dir, RBX_AIM_STICK_COUNT);
		else if (k == CK_G_MODE)
			aimc()->aim_mode = wrap(aimc()->aim_mode + dir, RBX_AIM_MODE_COUNT);
		else if (k == CK_G_SENS)
			aimc()->gun_sens = wrap(aimc()->gun_sens - 1 + dir, 10) + 1;
		else if (k == CK_G_CROSS)
			aimc()->crosshair = !aimc()->crosshair;
		else if (k == CK_W_STICK)
			aimc()->wheel_stick = wrap(aimc()->wheel_stick + dir, RBX_AIM_STICK_COUNT);
		else if (k == CK_L_STICK)
			aimc()->lever_stick = wrap(aimc()->lever_stick + dir, RBX_AIM_STICK_COUNT);
		else
			return;
		s_changed = 1;
		int key, func;
		if (row_key(k, act, &key, &func))
			warn_clash(key, func);
		break;
	}
	case PAGE_STATES:
		if (s_sel == S_SLOT)
			s_state_slot = wrap(s_state_slot + dir, RBX_STATE_SLOTS);
		break;
	case PAGE_SOUND:
		if (s_sel == SO_NORM)
			g_settings.snd_normalize = !g_settings.snd_normalize;
		else if (s_sel == SO_VOL) {   // (stops at the ends: no wrap from silent to loudest)
			const int v = g_settings.snd_volume + dir * RBX_VOLUME_STEP;
			g_settings.snd_volume = v < 0 ? 0 : v > RBX_VOLUME_MAX ? RBX_VOLUME_MAX : v;
		} else
			break;
		rbx_audio_set_level(g_settings.snd_normalize, g_settings.snd_volume);
		s_changed = 1;
		break;
	case PAGE_BIOS:
		if (s_sel == BI_NEOGEO) {   // (the next / previous BIOS)
			const int b = wrap(rbx_bios_get() + dir, rbx_bios_count());
			rbx_bios_set(rbx_bios_name(b));
			snprintf(g_settings.bios_neogeo, sizeof(g_settings.bios_neogeo), "%s", rbx_bios_name(b));
			s_changed = 1;
		}
		break;
	case PAGE_THEME:
		switch (th_kind(s_sel)) {
		case TH_LAYOUT: lt_step(dir); break;
		case TH_COLOR:
			if (TH_OWN_PAL)
				return;
			g_settings.theme_color = wrap(g_settings.theme_color + 1 + dir, RBX_THEME_COUNT + 1) - 1;
			s_drawn_h = 0; // (every colour changes: the whole screen again)
			break;
		case TH_MUSIC: g_settings.theme_music = !g_settings.theme_music; break;   // (the list's loop starts / stops it)
		case TH_MVOL: {   // (stops at the ends; the theme's own volume the first value)
			if (!TH_HAS_MUSIC)
				return;
			const int v = (th_music_vol() + 5) / 10 * 10 + dir * 10;
			g_settings.theme_music_vol = v < 0 ? 0 : v > 100 ? 100 : v;
			break;
		}
		case TH_SFX: g_settings.theme_sfx = !g_settings.theme_sfx; break;
		case TH_MARQ: g_settings.list_marquee = wrap(g_settings.list_marquee + dir, RBX_MARQUEE_COUNT); break;
		case TH_SNAPFIT: g_settings.snap_fit = wrap(g_settings.snap_fit + dir, RBX_SNAPFIT_COUNT); break;
		default: return;
		}
		s_changed = 1;
		break;
	case PAGE_SETTINGS:
		if (set_kind(s_sel) == SET_GROUP) {
			g_settings.list_group = s_group_order[wrap(group_pos(g_settings.list_group) + dir, RBX_GROUP_SHOWN)];
			g_settings.list_group_own = -1;   // (the user's choice: kept when the theme changes)
			s_changed = 1;
		}
		if (set_kind(s_sel) == SET_SORT) {
			g_settings.list_sort = wrap(g_settings.list_sort + dir, RBX_SORT_COUNT);
			s_changed = 1;
		}
		if (set_kind(s_sel) == SET_LR) {
			g_settings.list_lr = wrap(g_settings.list_lr + dir, RBX_LR_COUNT);
			s_changed = 1;
		}
		if (set_kind(s_sel) == SET_CLONES) {
			g_settings.list_clones = !g_settings.list_clones;
			s_changed = 1;
		}
		if (set_kind(s_sel) == SET_CLONE_PICK) {
			g_settings.clone_pick = !g_settings.clone_pick;
			s_changed = 1;
		}
		if (set_kind(s_sel) == SET_LANG && rbx_lang_count() > 0) {   // (the next language: every text drawn again in it)
			int i = rbx_lang_index(g_settings.language);
			i = wrap((i < 0 ? 0 : i) + dir, rbx_lang_count());
			snprintf(g_settings.language, sizeof(g_settings.language), "%s", rbx_lang_at(i)->code);
			rbx_lang_use(g_settings.language);
			s_theme_gen++;   // (the rows kept as textures: made again)
			s_drawn_h = 0;
			s_changed = 1;
		}
		if (s_changed)   // (the Settings page's choices saved at once, user 12-07: the grouping came back as Machine after
			rbx_settings_save();   // a restart, the app closed before the menu was and its save on close never ran)
		break;
	case PAGE_CMDKEYS:
		if (s_sel >= RBX_COMBO_SRC)
			return;
	{
		int *v = &prt()->cmdk[s_combo_order[s_sel]];
		const int i = wrap(1 + cmd_index(*v) + dir, g_settings.ncmd_shown + 1);
		*v = i ? g_settings.cmd[i - 1].id : 0;
		s_changed = 1;
		break;
	}
	case PAGE_CMDSTEPS: {   // a step's ticks (1 .. the most)
		rbx_cmd_step st[RBX_CMD_STEPS];
		const int n = steps_get(st);
		if (s_sel >= n)
			return;
		const int t = step_ticks(&st[s_sel]) + dir;
		st[s_sel].hold = (uint8_t)(t < 1 ? 1 : t > RBX_CMD_HOLD_MAX ? RBX_CMD_HOLD_MAX : t);
		steps_set(st, n);
		s_changed = 1;
		break;
	}
	case PAGE_COMBO: {
		if (s_sel >= RBX_COMBO_SRC)
			return;
		int *v = &prt()->combo[s_combo_order[s_sel]];
		*v = combo_choice(wrap(combo_index(*v) + dir, COMBO_CHOICES));
		s_changed = 1;
		if (*v)
			warn_clash(s_combo_order[s_sel], KF_COMBO + s_combo_order[s_sel]);
		break;
	}
	case PAGE_DIPS:
		if (s_sel < rbx_core_dip_count()) {
			const int n = rbx_core_dip_options(s_sel), cur = rbx_core_dip_get(s_sel);
			if (n > 0) {
				rbx_core_dip_set(s_sel, wrap((cur < 0 ? 0 : cur) + dir, n));
				save_dips();
				s_changed = 1;
			}
		}
		break;
	case PAGE_CHEATS: {
		int ci = 0;
		const int k = cheat_kind(s_sel, &ci);
		if (k == HK_STAGE) {
			g_settings.start_stage = wrap(g_settings.start_stage + dir, RBX_STAGE_COUNT);
			rbx_core_set_start_stage(g_settings.start_stage);
		} else if (k == HK_HEALTH) {
			g_settings.cheat_health = !g_settings.cheat_health;
			rbx_core_set_infinite_health(g_settings.cheat_health);
		} else if (k == HK_FILE && rbx_core_cheat_options(ci) > 0)
			rbx_core_cheat_set(ci, wrap(rbx_core_cheat_get(ci) + dir, rbx_core_cheat_options(ci)));
		break;
	}
	}
}

// ---- touch layout editor (Controls > Touch controls > Edit touch layout) ----
// Drag on an empty spot: a new button (then its key). Tap a button: its key, or Delete. Drag a button: move it; drag its
// lower right corner: its size. Square adds one in the middle, Triangle opens the selected one's keys (no touch needed).
// START, the back button or Done leave (the layout is saved then)
#define TE_MIN 42    // smallest button side (sizes go in TE_STEP steps)
#define TE_STEP 6
#define TE_GRAB 22   // an edge or corner is grabbed this far from it, inside or outside the button
// the key window: the keys in two columns (TE_GRID_ROWS rows), then Combo >, Duplicate and Delete across. An item is a
// key (RBX_TKEY_*) or one of TE_ROW_*; te_pop_sel is the item
#define TE_ROW_COMBO RBX_TKEY_COUNT
#define TE_ROW_CMD (RBX_TKEY_COUNT + 1)
#define TE_ROW_DUP (RBX_TKEY_COUNT + 2)
#define TE_ROW_DEL (RBX_TKEY_COUNT + 3)
#define TE_GRID_ROWS 9
#define TE_POP_N (TE_GRID_ROWS + 4 - s_list_mode) // rows of the window (no Macro row in the list: they are a game's)
static const int te_grid[2][TE_GRID_ROWS] = {
	{ RBX_KEY_CROSS, RBX_KEY_CIRCLE, RBX_KEY_SQUARE, RBX_KEY_TRIANGLE, RBX_TKEY_UP, RBX_TKEY_DOWN, RBX_TKEY_LEFT, RBX_TKEY_RIGHT,
	  RBX_TKEY_MENU },
	{ RBX_KEY_L, RBX_KEY_R, RBX_TKEY_L2, RBX_TKEY_R2, RBX_TKEY_L3, RBX_TKEY_R3, RBX_KEY_SELECT, RBX_KEY_START, -1 } };
static int te_item_at(int col, int row) // the item at a column and row (-1: none)
{
	if (row < 0 || row >= TE_POP_N)
		return -1;
	if (row < TE_GRID_ROWS)
		return te_grid[col & 1][row];
	const int i = TE_ROW_COMBO + (row - TE_GRID_ROWS);
	return s_list_mode && i >= TE_ROW_CMD ? i + 1 : i;
}
static void te_item_pos(int item, int *col, int *row)
{
	*col = 0;
	*row = 0;
	if (item >= TE_ROW_COMBO) {
		*row = TE_GRID_ROWS + (item - TE_ROW_COMBO) - (s_list_mode && item > TE_ROW_CMD);
		return;
	}
	for (int c = 0; c < 2; c++)
		for (int r = 0; r < TE_GRID_ROWS; r++)
			if (te_grid[c][r] == item) {
				*col = c;
				*row = r;
				return;
			}
}
// the key window's selection moved by the d-pad (dc: column, dr: row)
static int te_item_step(int item, int dc, int dr)
{
	int col, row;
	te_item_pos(item, &col, &row);
	if (dr) {
		row = (row + dr + TE_POP_N) % TE_POP_N;
		int it = te_item_at(col, row);
		return it >= 0 ? it : te_item_at(0, row);
	}
	if (dc && row < TE_GRID_ROWS) {
		const int it = te_item_at(col ^ 1, row);
		return it >= 0 ? it : item;
	}
	return item;
}
#define TE_CPOP_N (COMBO_PICKS + 1) // the combo list: its keys (ticked: pressed together), then Done
#define TE_CPOP_RH 26
#define TE_POP_RH 28 // (12 rows: the keys in two columns, then Combo, Duplicate, Delete)
enum { TE_IDLE, TE_NEW, TE_MOVE, TE_SIZE };
enum { TE_L = 1, TE_R = 2, TE_T = 4, TE_B = 8 }; // edges being dragged (TE_SIZE)
static int te_sel = -1, te_mode, te_prev_n, te_sx, te_sy, te_ox, te_oy, te_ow, te_oh, te_moved, te_pop = -1, te_pop_sel;
static int te_cpop, te_cpop_sel, te_cmask; // the combo list (1, from the key window's Combo row) and the keys ticked there,
                                           // or the command list (2, its Command row)
#define TE_CMD_VIS 12   // (the command and combo lists' rows on screen: they scroll)
static int te_cmd_rows(void) { return g_settings.ncmd_shown > 0 ? g_settings.ncmd_shown : 1; }   // (none: one "no commands" row)
static int te_cpop_rows(void) { return te_cpop == 2 ? te_cmd_rows() : TE_CPOP_N; }
static int te_cmd_top(void)   // the first command row shown (the selected one kept in view)
{
	const int n = te_cpop_rows(), vis = n < TE_CMD_VIS ? n : TE_CMD_VIS;
	int t = te_cpop_sel - vis / 2;
	return t < 0 ? 0 : t > n - vis ? n - vis : t;
}
static int te_ckey(int i) { return i >= 0 && i < COMBO_PICKS ? s_combo_pick[i] : -1; } // (-1: the Done row)
static int te_ccount(void)
{
	int n = 0;
	for (int k = 0; k < RBX_KEY_ALL; k++)
		n += (te_cmask >> k) & 1;
	return n;
}
static int te_edges;
static int te_snap(int v) // a size in TE_STEP steps, at least TE_MIN
{
	v = (v + TE_STEP / 2) / TE_STEP * TE_STEP;
	return v < TE_MIN ? TE_MIN : v;
}
// the edges of button a a touch grabs (0: none). Within TE_GRAB of an edge, outside too; inside a small button at
// most a quarter of its side, so its middle still moves it
static int te_edges_at(const ReiTouchArea *a, int x, int y)
{
	const int gx = a->w / 4 < TE_GRAB ? a->w / 4 : TE_GRAB, gy = a->h / 4 < TE_GRAB ? a->h / 4 : TE_GRAB;
	if (x < a->x - TE_GRAB || x >= a->x + a->w + TE_GRAB || y < a->y - TE_GRAB || y >= a->y + a->h + TE_GRAB)
		return 0;
	int e = 0;
	if (x < a->x + gx)
		e |= TE_L;
	else if (x >= a->x + a->w - gx)
		e |= TE_R;
	if (y < a->y + gy)
		e |= TE_T;
	else if (y >= a->y + a->h - gy)
		e |= TE_B;
	return e;
}
static int te_nx, te_ny, te_nw, te_nh; // the button being drawn (TE_NEW)
static int te_test; // rear: the test view (touched areas lit, their keys shown; no editing)
static void tedit_open(void)
{
	rbx_touch_edit_layout(0);   // (the screen's buttons first; SELECT or the header switches to the rear pad's)
	te_sel = -1;
	te_mode = TE_IDLE;
	te_prev_n = 1; // (a finger already down does nothing until it is lifted)
	te_pop = -1;
	te_test = 0;
	s_drawn_h = 0;
	s_dirty = 1;
}
static void te_pop_rect(int *x, int *y, int *w, int *h)
{
	const int cr = te_cpop_rows() < TE_CMD_VIS ? te_cpop_rows() : TE_CMD_VIS;
	*w = te_cpop == 2 ? 520 : 380;
	*h = 64 + (te_cpop ? cr * TE_CPOP_RH : TE_POP_N * TE_POP_RH) + 12;
	*x = (SCREEN_W - *w) / 2;
	*y = (SCREEN_H - *h) / 2;
}
static int te_done_hit(int x, int y) { return x >= SCREEN_W - 130 && y < 46; }
// the header's Front / Rear switch: the layout a tap there shows (-1: not on it)
#define TE_SW_X (SCREEN_W - 350)
#define TE_SW_W 100
static int te_switch_hit(int x, int y)
{
	if (y >= 46 || x < TE_SW_X || x >= TE_SW_X + 2 * TE_SW_W + 4)
		return -1;
	return x >= TE_SW_X + TE_SW_W + 2;
}
// the header's Test button (rear only)
#define TE_TEST_X (TE_SW_X - TE_SW_W - 16)
static int te_test_hit(int x, int y) { return rbx_touch_editing_rear() && y < 46 && x >= TE_TEST_X && x < TE_TEST_X + TE_SW_W; }
// the screen's or the rear pad's layout to edit (the one left is saved)
static int te_rear_n = -1; // (rear: the touches drawn last, to draw again when they change)
static void te_show_layout(int rear)
{
	if (rear == rbx_touch_editing_rear())
		return;
	rbx_touch_save();
	rbx_touch_edit_layout(rear);
	te_sel = -1;
	te_mode = TE_IDLE;
	te_pop = -1;
	te_rear_n = -1;
	te_test = 0;
	s_dirty = 1;
}
static void te_pop_open(int i)
{
	const ReiTouchArea *a = rbx_touch_area(i);
	if (!a)
		return;
	te_pop = i;
	te_cpop = 0;
	te_pop_sel = RBX_TKEY_IS_COMBO(a->key) ? TE_ROW_COMBO
		: RBX_TKEY_IS_CMD(a->key) ? (s_list_mode ? TE_ROW_COMBO : TE_ROW_CMD) : a->key;
}
static void te_pop_apply(int row)
{
	ReiTouchArea *a = rbx_touch_area(te_pop);
	if (te_cpop == 2) {   // the command list: a command sets it (no commands: back to the key window)
		if (row >= 0 && row < g_settings.ncmd_shown && a) {
			a->key = RBX_TKEY_CMD + g_settings.cmd[row].id;
			rbx_touch_changed();
			te_pop = -1;
		}
		te_cpop = 0;
		return;
	}
	if (te_cpop) { // the combo list: a key row ticks or unticks it; Done (two keys or more) sets them
		const int key = te_ckey(row);
		if (key >= 0) {
			te_cmask = has_keys(te_cmask, key) ? te_cmask & ~rbx_key_bits(key) : te_cmask | rbx_key_bits(key);
			return;
		}
		if (row != COMBO_PICKS || te_ccount() < 2)
			return;
		if (a) {
			a->key = RBX_TKEY_OF_COMBO(te_cmask);
			rbx_touch_changed();
		}
		te_cpop = 0;
		te_pop = -1;
		return;
	}
	if (row == TE_ROW_COMBO) { // the combo list (entered from the key window), the button's keys ticked if it has a combo
		te_cpop = 1;
		te_cpop_sel = 0;
		te_cmask = a && RBX_TKEY_IS_COMBO(a->key) ? RBX_TKEY_COMBO_MASK(a->key) : 0;
		return;
	}
	if (row == TE_ROW_CMD) {   // the command list, at the button's command if it has one
		te_cpop = 2;
		te_cpop_sel = 0;
		for (int i = 0; a && RBX_TKEY_IS_CMD(a->key) && i < g_settings.ncmd_shown; i++)
			if (g_settings.cmd[i].id == a->key - RBX_TKEY_CMD)
				te_cpop_sel = i;
		return;
	}
	if (row == TE_ROW_DUP) { // a copy beside it (same size and key), then the copy's key
		if (a) {
			const int w = a->w, h = a->h, key = a->key;
			int nx = a->x + 24, ny = a->y + 24;
			if (nx + w > SCREEN_W)
				nx = a->x >= 24 ? a->x - 24 : 0;
			if (ny + h > SCREEN_H)
				ny = a->y >= 24 ? a->y - 24 : 0;
			const int i = rbx_touch_add(nx, ny, w, h, key);
			if (i >= 0) {
				te_sel = i;
				te_pop_open(i);
				return;
			}
		}
		te_pop = -1;
		return;
	}
	if (row == TE_ROW_DEL) { // Delete
		rbx_touch_remove(te_pop);
		te_sel = -1;
	} else if (a && row >= 0 && row < RBX_TKEY_COUNT) {
		a->key = (int8_t)row;
		rbx_touch_changed();
	}
	te_pop = -1;
}
static void tedit_leave(void)
{
	rbx_touch_save();
	rbx_touch_edit_layout(0);
	te_pop = -1;
	page_back();
	s_drawn_h = 0;
	s_dirty = 1;
}
static void tedit_update(uint32_t pressed)
{
	const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
	const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
	int x[6], y[6];
	const int n = rbx_touch_read(x, y);
	const int down = n > 0 && te_prev_n == 0, held = n > 0, up = n == 0 && te_prev_n > 0;
	te_prev_n = n;
	if (te_pop >= 0) { // key window: touch a row, or up/down and confirm; back or a touch outside closes it
		int *sel = te_cpop ? &te_cpop_sel : &te_pop_sel;
		const int rows = te_cpop ? te_cpop_rows() : TE_POP_N, rh = te_cpop ? TE_CPOP_RH : TE_POP_RH;
		if (te_cpop) {
			if (pressed & SCE_CTRL_UP) *sel = wrap(*sel - 1, rows);
			if (pressed & SCE_CTRL_DOWN) *sel = wrap(*sel + 1, rows);
		} else {
			if (pressed & SCE_CTRL_UP) *sel = te_item_step(*sel, 0, -1);
			if (pressed & SCE_CTRL_DOWN) *sel = te_item_step(*sel, 0, 1);
			if (pressed & (SCE_CTRL_LEFT | SCE_CTRL_RIGHT)) *sel = te_item_step(*sel, 1, 0);
		}
		if (pressed & ok)
			te_pop_apply(*sel);
		else if (pressed & (back | SCE_CTRL_START)) {
			if (te_cpop)
				te_cpop = 0; // (back to the key window)
			else
				te_pop = -1;
		} else if (down) {
			int wx, wy, ww, wh;
			te_pop_rect(&wx, &wy, &ww, &wh);
			const int row = (y[0] - wy - 60) / rh + (te_cpop ? te_cmd_top() : 0);
			const int it = te_cpop ? row : te_item_at(x[0] >= wx + ww / 2, row);
			if (x[0] >= wx && x[0] < wx + ww && y[0] >= wy + 60 && row >= 0 && row < rows && it >= 0)
				te_pop_apply(it);
			else if (!(x[0] >= wx && x[0] < wx + ww && y[0] >= wy && y[0] < wy + wh)) {
				te_cpop = 0;
				te_pop = -1;
			}
		}
		if (pressed || down)
			s_dirty = 1;
		return;
	}
	if (te_test) { // the test view: only the header works; any key but SELECT ends the test
		if (down && te_done_hit(x[0], y[0]))
			tedit_leave();
		else if (down && te_switch_hit(x[0], y[0]) >= 0)
			te_show_layout(te_switch_hit(x[0], y[0]));
		else if ((down && te_test_hit(x[0], y[0])) || (pressed & ~SCE_CTRL_SELECT)) {
			te_test = 0;
			te_rear_n = -1;
			s_dirty = 1;
		} else if (pressed & SCE_CTRL_SELECT)
			te_show_layout(0);
		if (!te_test)
			return;
	}
	if (!te_test && (pressed & (back | SCE_CTRL_START))) {
		tedit_leave();
		return;
	}
	if (!te_test && (pressed & SCE_CTRL_SELECT)) {
		te_show_layout(!rbx_touch_editing_rear());
		return;
	}
	if (rbx_touch_editing_rear()) { // (the rear pad's touches are drawn: again when they change)
		int rx[4], ry[4];
		const int rn = rbx_touch_rear_read(rx, ry);
		static int lx, ly;
		if (rn != te_rear_n || (rn && (rx[0] != lx || ry[0] != ly))) {
			te_rear_n = rn;
			lx = rn ? rx[0] : 0;
			ly = rn ? ry[0] : 0;
			s_dirty = 1;
		}
	}
	if (te_test)
		return;
	if (down && te_test_hit(x[0], y[0])) {
		te_test = 1;
		te_sel = -1;
		te_mode = TE_IDLE;
		te_rear_n = -1;
		s_dirty = 1;
		return;
	}
	if (down && te_switch_hit(x[0], y[0]) >= 0) {
		te_show_layout(te_switch_hit(x[0], y[0]));
		return;
	}
	if (pressed & SCE_CTRL_SQUARE) { // a new button in the middle, then its key
		const int i = rbx_touch_add(SCREEN_W / 2 - 50, SCREEN_H / 2 - 50, 100, 100, RBX_KEY_CROSS);
		if (i >= 0) {
			te_sel = i;
			te_pop_open(i);
		}
	}
	if ((pressed & SCE_CTRL_TRIANGLE) && te_sel >= 0)
		te_pop_open(te_sel);
	if (down) {
		if (te_done_hit(x[0], y[0])) {
			tedit_leave();
			return;
		}
		te_sx = x[0];
		te_sy = y[0];
		te_moved = 0;
		int hit = -1, edges = 0;
		// an edge or corner of the selected button first (its grab zone reaches outside it), then any button on top
		if (te_sel >= 0 && rbx_touch_area(te_sel)) {
			edges = te_edges_at(rbx_touch_area(te_sel), x[0], y[0]);
			if (edges)
				hit = te_sel;
		}
		for (int i = rbx_touch_count() - 1; i >= 0 && hit < 0; i--) { // (the last drawn is on top)
			const ReiTouchArea *a = rbx_touch_area(i);
			if (x[0] >= a->x && x[0] < a->x + a->w && y[0] >= a->y && y[0] < a->y + a->h) {
				hit = i;
				edges = te_edges_at(a, x[0], y[0]);
			}
		}
		if (hit >= 0) {
			const ReiTouchArea *a = rbx_touch_area(hit);
			te_sel = hit;
			te_edges = edges;
			te_mode = edges ? TE_SIZE : TE_MOVE;
			te_ox = a->x;
			te_oy = a->y;
			te_ow = a->w;
			te_oh = a->h;
		} else {
			te_mode = TE_NEW;
			te_sel = -1;
			te_nx = x[0];
			te_ny = y[0];
			te_nw = te_nh = 0;
		}
		s_dirty = 1;
	} else if (held && te_mode != TE_IDLE) {
		const int dx = x[0] - te_sx, dy = y[0] - te_sy;
		if (dx > 8 || dx < -8 || dy > 8 || dy < -8)
			te_moved = 1;
		ReiTouchArea *a = rbx_touch_area(te_sel);
		if (te_mode == TE_NEW) { // (from the first touch, in TE_STEP steps)
			te_nw = (dx < 0 ? -dx : dx) / TE_STEP * TE_STEP;
			te_nh = (dy < 0 ? -dy : dy) / TE_STEP * TE_STEP;
			te_nx = dx < 0 ? te_sx - te_nw : te_sx;
			te_ny = dy < 0 ? te_sy - te_nh : te_sy;
		} else if (a && te_moved && te_mode == TE_MOVE) { // (in TE_STEP steps too, as the size; as ReST-V)
			const int nx = te_ox + dx / TE_STEP * TE_STEP, ny = te_oy + dy / TE_STEP * TE_STEP;
			a->x = (int16_t)(nx < 0 ? 0 : nx > SCREEN_W - a->w ? SCREEN_W - a->w : nx);
			a->y = (int16_t)(ny < 0 ? 0 : ny > SCREEN_H - a->h ? SCREEN_H - a->h : ny);
			rbx_touch_changed();
		} else if (a && te_mode == TE_SIZE) { // the grabbed edges follow the finger, the others stay; TE_STEP steps
			int x0 = te_ox, x1 = te_ox + te_ow, y0 = te_oy, y1 = te_oy + te_oh;
			if (te_edges & TE_L) {
				const int lim = x0 + dx < 0 ? -x0 : dx;
				x0 = x1 - te_snap(te_ow - lim);
				if (x0 < 0)
					x0 = x1 - (x1 / TE_STEP * TE_STEP < TE_MIN ? TE_MIN : x1 / TE_STEP * TE_STEP);
			} else if (te_edges & TE_R) {
				x1 = x0 + te_snap(te_ow + dx);
				if (x1 > SCREEN_W)
					x1 = x0 + (SCREEN_W - x0) / TE_STEP * TE_STEP;
			}
			if (te_edges & TE_T) {
				const int lim = y0 + dy < 0 ? -y0 : dy;
				y0 = y1 - te_snap(te_oh - lim);
				if (y0 < 0)
					y0 = y1 - (y1 / TE_STEP * TE_STEP < TE_MIN ? TE_MIN : y1 / TE_STEP * TE_STEP);
			} else if (te_edges & TE_B) {
				y1 = y0 + te_snap(te_oh + dy);
				if (y1 > SCREEN_H)
					y1 = y0 + (SCREEN_H - y0) / TE_STEP * TE_STEP;
			}
			a->x = (int16_t)x0;
			a->y = (int16_t)y0;
			a->w = (int16_t)(x1 - x0);
			a->h = (int16_t)(y1 - y0);
			rbx_touch_changed();
		}
		s_dirty = 1;
	} else if (up) {
		if (te_mode == TE_NEW && te_nw >= TE_MIN && te_nh >= TE_MIN) {
			const int i = rbx_touch_add(te_nx, te_ny, te_nw, te_nh, RBX_KEY_CROSS);
			if (i >= 0) {
				te_sel = i;
				te_pop_open(i);
			}
		} else if (te_mode == TE_MOVE && !te_moved)
			te_pop_open(te_sel); // a tap: its key
		te_mode = TE_IDLE;
		s_dirty = 1;
	}
}

// Back out of a page (the back button or the Back row): leaving Controls itself, first the restart the chosen input
// engine needs, if any (its window: restart, or back to Native)
static void back_out(void)
{
	if (s_page == PAGE_CONTROLS && (s_vc_ask = engine_restart_ask()) != 0)
		s_drawn_h = 0;
	else
		page_back();
}

// the game's own settings and its board's: saved or deleted (Settings' rows)
static void cfg_action(int k)
{
	switch (k) {
	case M_GAME_SAVE: // this game only (the global settings file is not written)
		if (rbx_settings_save_game())
			rbx_osd_show(T("Saved settings for %s"), s_set);
		else
			rbx_osd_show("Could not save game settings");
		break;
	case M_GAME_DEL:
		if (rbx_settings_delete_game()) {
			apply_video(); // (global values right away)
			rbx_osd_show(T("Deleted settings for %s"), s_set);
		} else
			rbx_osd_show("Could not delete game settings");
		break;
	case M_BOARD_SAVE: // every game of the board without settings of its own (the global settings file is not written)
		if (rbx_settings_save_board())
			rbx_osd_show(T("Saved board settings for %s"), rbx_settings_board_name());
		else
			rbx_osd_show("Could not save board settings");
		break;
	case M_BOARD_DEL:
		if (rbx_settings_delete_board()) {
			apply_video(); // (global values right away)
			rbx_osd_show(T("Deleted board settings for %s"), rbx_settings_board_name());
		} else
			rbx_osd_show("Could not delete board settings");
		break;
	}
}
static rbx_menu_result confirm(void)
{
	switch (s_page) {
	case PAGE_MAIN:
		switch (main_kind(s_sel)) {
		case M_RESUME: return RBX_MENU_CLOSE;
		case M_RESET:
			if (!s_reset_armed) {
				s_reset_armed = 1;
				return RBX_MENU_STAY;
			}
			return RBX_MENU_RESET;
		case M_STATES: go_page(PAGE_STATES); break;
		case M_DISPLAY: go_page(PAGE_DISPLAY); break;
		case M_SETTINGS: go_page(PAGE_SETTINGS); break;
		case M_CONTENT: go_page(PAGE_CONTENT); break;
		case M_SOUND: go_page(PAGE_SOUND); break;
		case M_CONTROLS: go_page(PAGE_CONTROLS); break;
		case M_DIPS:
			if (dips_open())
				go_page(PAGE_DIPS);
			else
				rbx_osd_show(T("No DIP switches for %s"), s_set);
			break;
		case M_CHEATS:
			if (any_cheats())
				go_page(PAGE_CHEATS);
			else if (rbx_core_cheat_unsupported())
				rbx_osd_show(T("Cheats are not supported for %s"), s_set);
			else
				rbx_osd_show(T("No cheats: put %s.xml in cheats/"), s_set);
			break;
		case M_GAME_SAVE: case M_GAME_DEL: case M_BOARD_SAVE: case M_BOARD_DEL:
			cfg_action(main_kind(s_sel));
			break;
		case M_ABOUT:
			go_page(PAGE_ABOUT);
			s_about_scroll = 0;
			break;
		case M_SELECT_GAME: return RBX_MENU_SELECT_GAME;
		case M_SHOT: return RBX_MENU_SHOT;
		case M_REFRESH: return RBX_MENU_REFRESH;
		case M_GROUP: change(+1); break;
		case M_SORT: change(+1); break;
		case M_CLONES: change(+1); break;
		case M_EXIT: return RBX_MENU_EXIT;
		case M_BACK: return RBX_MENU_CLOSE;
		}
		break;
	case PAGE_DISPLAY:
		if (disp_kind(s_sel) == D_BACK) go_page(PAGE_MAIN);
		else change(+1);
		break;
	case PAGE_CONTROLS:
	case PAGE_TURBO:
	case PAGE_STICK:
	case PAGE_TOUCH:
	case PAGE_AIM:
	case PAGE_PORT: {
		int act;
		const int k = row_kind(s_sel, &act);
		if (k == CK_PORT1 || k == CK_PORT2) {
			s_kp = k == CK_PORT2;
			go_page(PAGE_PORT);
			break;
		}
		if (k == CK_GENERAL) {
			go_page(PAGE_GENERAL);
			break;
		}
		if (k == CK_BIND_ALL) { // every key row in turn, from button 1
			s_sel = port_row_of_act(RBX_ACT_ATTACK);
			bind_begin(1);
			break;
		}
		if (k == CK_RESET_PORT) {
			rbx_settings_default_port(re_pad_player_profile(s_kp)); // (the device's controls)
			s_changed = 1;
			rbx_osd_show(T("%dP controls reset"), s_kp + 1);
			break;
		}
		if (k == CK_T_EDIT) {
			go_page(PAGE_TEDIT);
			tedit_open();
			break;
		}
		if (k == CK_T_CLEAR) {
			if (!s_reset_armed) {
				s_reset_armed = 1; // (press again to clear)
				break;
			}
			s_reset_armed = 0;
			rbx_touch_clear();
			rbx_touch_save();
			rbx_osd_show("Touch layout cleared");
			break;
		}
		if (k == CK_AIM) go_page(PAGE_AIM);
		else if (k == CK_TOUCH) go_page(PAGE_TOUCH);
		else if (k == CK_BACK) back_out();
		else if (k == CK_TURBO) go_page(PAGE_TURBO);
		else if (k == CK_STICK) go_page(PAGE_STICK);
		else if (k == CK_COMBO) go_page(PAGE_COMBO);
		else if (k == CK_CMDKEYS) go_page(PAGE_CMDKEYS);
		else if (k == CK_CMDS) go_page(PAGE_CMDS);
		else if (k == CK_DEFAULTS) {
			rbx_settings_default_keys();
			s_changed = 1;
		} else if (k == CK_GLOBAL) {
			if (!s_reset_armed) {
				s_reset_armed = 1; // (press again: the game's own controls are deleted)
				break;
			}
			s_reset_armed = 0;
			if (rbx_settings_keys_global())
				rbx_osd_show(T("%s uses the global controls"), s_set);
		} else change(+1);
		break;
	}
	case PAGE_GENERAL:
		if (gen_of(s_sel) < 0)
			page_back();
		else {   // (the key: pressed on any device, s_bind's PAGE_GENERAL part)
			s_gb_keys = 0;
			s_gb_add = -1;
			bind_begin(0);
		}
		break;
	case PAGE_DIPS:
		if (s_sel == dip_items() - 1) go_page(PAGE_MAIN);
		else if (s_sel == dip_test_row()) {
			rbx_core_test_pulse();   // (back to the game with the test switch pressed for a few frames)
			return RBX_MENU_CLOSE;
		} else if (s_sel == dip_items() - 2) {
			rbx_core_dip_defaults();
			save_dips();
			s_changed = 1;
		} else change(+1);
		break;
	case PAGE_CHEATS: {
		int ci = 0;
		if (cheat_kind(s_sel, &ci) == HK_BACK) go_page(PAGE_MAIN);
		else change(+1);
		break;
	}
	case PAGE_ABOUT:
		if (s_about_direct)
			s_close_now = 1;
		else
			go_page(PAGE_MAIN);
		break;
	case PAGE_COMBO:
		if (s_sel == COMBO_ROWS - 1) page_back();
		else change(+1);
		break;
	case PAGE_CMDKEYS:
		if (s_sel == COMBO_ROWS - 1) page_back();
		else change(+1);
		break;
	case PAGE_CMDS:
		if (s_sel < g_settings.ncmd_shown) {
			s_cmd_i = s_sel;
			go_page(PAGE_CMDEDIT);
		} else if (s_sel == g_settings.ncmd_shown)   // (New macro: its window)
			change(+1);
		else if (s_sel <= g_settings.ncmd_shown + cmd_key_rows()) {   // (a player's macro keys)
			s_kp = s_sel - g_settings.ncmd_shown - 1;
			go_page(PAGE_CMDKEYS);
		} else
			page_back();
		break;
	case PAGE_CMDSTEPS: {   // Add step (its window at once: the pad or lists), Add wait, Back
		rbx_cmd_step st[RBX_CMD_STEPS];
		const int n = steps_get(st);
		if (s_sel > n + 1)
			page_back();
		else if (s_sel >= n && n < RBX_CMD_STEPS) {
			st[n] = (rbx_cmd_step){ 0, 0, RBX_CMD_FRAMES_DEF };
			if (steps_set(st, n + 1)) {
				s_changed = 1;
				s_drawn_h = 0;
				if (s_sel == n) {
					s_pop = 1;
					s_pop_sel = 0;
					s_pop_top = -1;
				} else
					s_sel = n;   // (the wait: its ticks next)
			}
		}
		break;
	}
	case PAGE_CMDEDIT: {
		rbx_cmd *cm = cmd_at(s_cmd_i);
		char t[RBX_CMD_SEQ];
		if (!cm || s_sel == CE_BACK)
			page_back();
		else if (s_sel == CE_NAME) {
			char lb[RBX_CMD_NAME + 16];
			if (rbx_ime_input("Macro name", cm->name[0] ? cm->name : cmd_label(cm, lb, sizeof(lb)), t, RBX_CMD_NAME)) {
				snprintf(cm->name, sizeof(cm->name), "%s", t);
				s_changed = 1;
			}
			s_drawn_h = 0;
		} else if (s_sel == CE_RECORD)
			rec_begin();
		else if (s_sel == CE_PICK)
			go_page(PAGE_CMDSTEPS);
		else if (s_sel == CE_TEXT)
			cmd_type(cm);
		else if (s_sel == CE_DELETE) {   // (press again to delete)
			if (!s_reset_armed)
				s_reset_armed = 1;
			else {
				rbx_cmd_remove(s_cmd_i);
				s_changed = 1;
				page_back();
				s_drawn_h = 0;
			}
		} else
			change(+1);
		break;
	}
	case PAGE_SETTINGS:
		if (set_kind(s_sel) == SET_GAMECFG) cfg_action(rbx_settings_has_game() ? M_GAME_DEL : M_GAME_SAVE);
		else if (set_kind(s_sel) == SET_BOARDCFG) cfg_action(rbx_settings_has_board() ? M_BOARD_DEL : M_BOARD_SAVE);
		else if (set_kind(s_sel) == SET_BACK) go_page(PAGE_MAIN);
		else if (set_kind(s_sel) == SET_FOLDERS) go_page(PAGE_FOLDERS);
		else if (set_kind(s_sel) == SET_BIOS) go_page(PAGE_BIOS);
		else if (set_kind(s_sel) == SET_REFRESH) return RBX_MENU_REFRESH;
		else if (set_kind(s_sel) == SET_THEME) go_page(PAGE_THEME);
		else if (set_kind(s_sel) == SET_HOTKEYS) go_page(PAGE_HOTKEYS);
		else change(+1);
		break;
	case PAGE_THEME:   // (Theme, Music volume, Title scrolling: their dropdowns, item_choices)
		if (th_kind(s_sel) == TH_BACK) page_back();
		else if (th_kind(s_sel) == TH_STORE) theme_store();
		else change(+1);
		break;
	case PAGE_FOLDERS:
		if (s_sel == FD_BACK) page_back();
		else {
			s_fd_kind = s_sel;
			go_page(PAGE_FOLDER_LIST);
		}
		break;
	case PAGE_FOLDER_LIST:
		if (s_sel == FL_BACK) page_back();
		else {   // (a folder: changed; Add: one more. The cursor on the folder set, else where it was)
			const int r = folder_browse(s_fd_kind, s_sel);
			if (r != -2)
				s_changed = 1;
			if (r >= 0)
				s_sel = r;
			if (s_sel >= page_items())
				s_sel = page_items() > 0 ? page_items() - 1 : 0;
		}
		break;
	case PAGE_BIOS:   // (the Neo Geo row: its dropdown, item_choices)
		if (s_sel == BI_BACK) page_back();
		break;
	case PAGE_HOTKEYS:
		if (s_sel < RBX_HK_COUNT) {   // (its keys: the next press)
			s_hk_bind = s_sel + 1;
			s_hk_ready = 0;
			s_hk_mask = 0;
			s_hk_t = rbx_time_us();
		} else if (s_sel == HK_DEFAULTS) {
			g_settings.hotkey[RBX_HK_MENU] = SCE_CTRL_SELECT | SCE_CTRL_START;
			g_settings.hotkey[RBX_HK_SAVE] = SCE_CTRL_SELECT | SCE_CTRL_LTRIGGER;
			g_settings.hotkey[RBX_HK_LOAD] = SCE_CTRL_SELECT | SCE_CTRL_RTRIGGER;
			s_changed = 1;
		} else
			page_back();
		break;
	case PAGE_SOUND:
		if (s_sel == SO_BACK) page_back();
		else if (s_sel == SO_NORM) change(+1);
		break;
	case PAGE_CONTENT:
		if (s_sel == CT_BACK) page_back();
		else if (s_sel == CT_STORE) theme_store();
		else
			content_get(s_sel);
		break;
	case PAGE_STATES:
		if (s_sel == S_SAVE) return RBX_MENU_SAVE;
		if (s_sel == S_LOAD) {
			if (s_slot_used[s_state_slot])
				return RBX_MENU_LOAD;
			rbx_osd_show(T("Slot %d is empty"), s_state_slot);
		}
		if (s_sel == S_BACK) go_page(PAGE_MAIN);
		if (s_sel == S_SLOT) change(+1);
		break;
	}
	return RBX_MENU_STAY;
}

// the touch panel drops a report now and then near its top and bottom edges: there a finger counts as gone 60 ms after the
// last one (elsewhere at once: a tap acts when it leaves). s_touch_held: this read is such a kept point, not a real one
static int s_touch_held;
static int touch_read(int *x, int *y)
{
	static uint64_t seen;
	static int lx, ly;
	const int n = rbx_touch_read(x, y);
	const uint64_t now = rbx_time_us();
	s_touch_held = 0;
	if (n) {
		seen = now;
		lx = x[0];
		ly = y[0];
		return n;
	}
	if (seen && (ly < 40 || ly >= 490) && now - seen < 60000) {
		x[0] = lx;
		y[0] = ly;
		s_touch_held = 1;
		return 1;
	}
	return 0;
}
// a flick's speed at the finger's end, per frame: faster flicks go on more than in proportion
static float flick_boost(float v)
{
	const float a = fabsf(v);
	return v * (1.0f + (a > 1.5f ? 1.5f : a) * 1.2f);
}

// the touch effect in the game list and the menus: a soft light and a thin ring of the theme's colour under the finger,
// fading slowly when it leaves. Light added to the picture, from two small textures scaled by the video output: nothing is
// drawn again on the canvases
#define FX_GLOW 64
#define FX_RING 128
#define FX_HOLD 10 // frames
#define FX_FADE 20
static ReiTex *s_fx_glow, *s_fx_ring;
// a texture of light: f = strength by distance from the centre (0-1), white = how far towards white, by distance too
static void fx_fill(ReiTex *x, int size, uint32_t rgb, float (*f)(float), float (*white)(float))
{
	const unsigned r = rgb & 0xFF, g = rgb >> 8 & 0xFF, b = rgb >> 16 & 0xFF;
	for (int y0 = 0; y0 < size; y0++)
		for (int x0 = 0; x0 < size; x0++) {
			const float dx = (x0 + 0.5f) / (size / 2) - 1.0f, dy = (y0 + 0.5f) / (size / 2) - 1.0f, d = sqrtf(dx * dx + dy * dy);
			const float a = d < 1.0f ? f(d) : 0.0f, w = white(d);
			const float cr = r + (255 - r) * w, cg = g + (255 - g) * w, cb = b + (255 - b) * w;
			x->data[(size_t)y0 * x->stride + x0] = (uint32_t)(cr * a) | (uint32_t)(cg * a) << 8 | (uint32_t)(cb * a) << 16 | (uint32_t)(255 * a) << 24;   // (premultiplied: the corners add nothing)
		}
}
static float fx_glow_f(float d) // (no edge: a blur, brightest in the middle)
{
	const float a = 1.0f - d * d;
	return a * a * a;
}
static float fx_glow_w(float d) { return d < 0.5f ? 0.55f * (1.0f - 2.0f * d) : 0.0f; }
static float fx_ring_f(float d) // (a thin line, soft on both sides, and a faint trail inside it)
{
	float a = 1.0f - fabsf(d - 0.9f) / 0.07f;
	a = a < 0.0f ? 0.0f : a * a * (3.0f - 2.0f * a);
	const float tr = d < 0.9f ? 0.16f * d * d * d : 0.0f;
	return a > tr ? a : tr;
}
static float fx_ring_w(float d) { (void)d; return 0.35f; }
static void fx_make(void)
{
	static int gen = -1;
	theme();
	if (gen == s_theme_gen)
		return;
	if (!s_fx_glow)
		s_fx_glow = rbx_video_tex(FX_GLOW, FX_GLOW);
	if (!s_fx_ring)
		s_fx_ring = rbx_video_tex(FX_RING, FX_RING);
	if (!s_fx_glow || !s_fx_ring)
		return;
	gen = s_theme_gen;
	fx_fill(s_fx_glow, FX_GLOW, COL_SEL, fx_glow_f, fx_glow_w);
	fx_fill(s_fx_ring, FX_RING, COL_SEL, fx_ring_f, fx_ring_w);
}
static float ease_out(float t) { return t * (2.0f - t); }
// once a frame, with the touches now
static void touch_fx(int tn, int x, int y)
{
	static int down, age, fade;
	static float fx, fy;
	fx_make();
	if (tn) {
		if (!down)
			age = 0;
		down = 1;
		fade = 0;
		fx = (float)x;
		fy = (float)y;
		if (age < FX_HOLD)
			age++;
		const float e = ease_out((float)age / FX_HOLD);
		rbx_video_touch_fx(0, s_fx_glow, fx, fy, 24.0f + 14.0f * e, 0.3f + 0.3f * e);
		rbx_video_touch_fx(1, s_fx_ring, fx, fy, 19.0f + 10.0f * e, 0.45f * e);
		return;
	}
	if (down) {
		down = 0;
		fade = 1;
	}
	if (!fade)
		return;
	const float e = ease_out((float)age / FX_HOLD), l = 1.0f - (float)fade / FX_FADE; // (as it was, only fainter)
	rbx_video_touch_fx(0, s_fx_glow, fx, fy, 24.0f + 14.0f * e, (0.3f + 0.3f * e) * l);
	rbx_video_touch_fx(1, s_fx_ring, fx, fy, 19.0f + 10.0f * e, 0.45f * e * l);
	fade = fade < FX_FADE ? fade + 1 : 0;
}

// the options' touch: the last paint's panel, rows (text baselines) and choice window; s_mdrag: the rows scrolled by a
// drag (the selected row may leave the screen until a button)
#define MT_ROWS 512   // (rows a tap can pick: a long folder list too)
static float s_mscr, s_mtgt; // menu rows scroll (px): drawn, target
static int s_mt_px, s_mt_py, s_mt_h, s_mt_ra, s_mt_rb, s_mt_lh, s_mt_n, s_mt_ty[MT_ROWS];
static int s_mt_wx, s_mt_wy, s_mt_ww, s_mt_wh, s_mt_plh, s_mt_nc;
static int s_mdrag;
static float s_mvel; // the rows' flick: px a frame
static uint64_t s_mt_block; // the finger that opened them is not read until this time
static int s_touch_add = -1; // a key row's Add was tapped: the action
static int s_touch_gen = -1; // a general input row's Add / Delete was tapped: the row
// the 2P Controller row added (its device None) or deleted (back to Auto); the 1P row selected after a Delete
static void p2_add_del(int add)
{
	g_settings.p2_added = add;
	g_settings.pad_src[1] = add ? RE_PAD_SRC_NONE : RE_PAD_SRC_AUTO;
	re_pad_set_source(1, g_settings.pad_src[1]);   // (the device row reads it from here: None, and Left / Right pick another)
	re_pad_set_added_players(add ? 2 : 0);
	rbx_settings_save();
	s_sel = ctrl_row_of(add ? CK_PORT2 : CK_PORT1);
	s_dirty = 1;
	s_drawn_h = 0;
}
#define ROW_BTN_TOUCH 110 // (the touch area of a key row's button, from the row's end)
// a tap over the options: SCE_CTRL bits it stands for (and the row it selects); a drag scrolls a long page
static uint32_t menu_touch(int o_ok)
{
	static int down, x0, y0, last, moved, stopped;
	int tx[6], ty[6];
	const int tn = touch_read(tx, ty);
	const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
	if (rbx_time_us() < s_mt_block) {
		down = 0;
		return 0;
	}
	if (s_mt_wait_up) { // (Done goes on the press: the same finger is still there)
		down = 0;
		s_mt_wait_up = tn != 0;
		return 0;
	}
	if (tn) {
		if (!down) {
			down = 1;
			x0 = tx[0];
			y0 = last = ty[0];
			moved = 0;
			stopped = s_mvel != 0.0f || (s_pop && s_pop_vel != 0.0f); // (a touch that stops the rows is not a tap)
			s_mvel = 0;
			s_pop_vel = 0;
		} else {
			if (abs(ty[0] - y0) > 12 || abs(tx[0] - x0) > 12)
				moved = 1;
			if (moved && s_pop && x0 >= s_mt_wx && x0 < s_mt_wx + s_mt_ww && y0 >= s_mt_wy + 60 && y0 < s_mt_wy + s_mt_wh) {
				const float d = (float)(ty[0] - last);   // (the dropdown follows the finger)
				s_pop_tgt -= d;
				s_pop_pos = s_pop_tgt;
				s_pop_vel = s_pop_vel * 0.5f - d * 0.5f;
				s_pop_drag = 1;
				s_dirty = 1;
			}
			if (moved && !s_pop && x0 >= s_mt_px && x0 < s_mt_px + PANEL_W && y0 >= s_mt_ra && y0 < s_mt_rb) {
				const float d = (float)(ty[0] - last);
				s_mtgt -= d;
				if (!s_touch_held)
					s_mvel = s_mvel * 0.5f - d * 0.5f;
				s_mdrag = 1;
				s_dirty = 1;
			}
			last = ty[0];
		}
		return 0;
	}
	if (!down) {
		if (s_pop_vel != 0.0f) {   // the dropdown after a flick
			s_pop_tgt += s_pop_vel;
			s_pop_vel *= 0.95f;
			if (fabsf(s_pop_vel) < 0.6f)
				s_pop_vel = 0;
			s_dirty = 1;
		}
		if (s_mvel != 0.0f) { // after a flick the rows go on, slowing down
			s_mtgt += s_mvel;
			s_mvel *= 0.95f;
			if (fabsf(s_mvel) < 0.6f)
				s_mvel = 0;
			s_dirty = 1;
		}
		return 0;
	}
	down = 0;
	if (moved) {
		s_mvel = flick_boost(s_mvel / LINE_H) * LINE_H;
		if (s_pop_drag)
			s_pop_vel = flick_boost(s_pop_vel / LINE_H) * LINE_H;
		s_pop_drag = 0;
		return 0;
	}
	if (stopped)
		return 0;
	s_dirty = 1;
	if (s_pop) { // the choice window: a value picks it, outside closes
		if (x0 < s_mt_wx || x0 >= s_mt_wx + s_mt_ww || y0 < s_mt_wy || y0 >= s_mt_wy + s_mt_wh)
			return back;
		const int i = s_mt_plh > 0 ? (int)floorf(((float)(y0 - (s_mt_wy + 60)) + s_pop_pos) / s_mt_plh) : -1;
		if (y0 >= s_mt_wy + 60 && i >= 0 && i < s_mt_nc) {
			s_pop_sel = i;
			return ok;
		}
		return 0;
	}
	if (x0 >= MENU_X && x0 < MENU_X + SIDE_W && y0 >= s_mt_py && y0 < s_mt_py + s_mt_h) {   // the side bar: a category
		const int i = (y0 - s_side_y0) / SIDE_LH;
		if (y0 >= s_side_y0 && i < s_side_n) {
			if (s_side_cat[i] != page_cat(s_page))
				cat_go(s_side_cat[i]);
			s_side = 1;
		}
		return 0;
	}
	if (x0 < s_mt_px || x0 >= s_mt_px + PANEL_W || y0 < s_mt_py || y0 >= s_mt_py + s_mt_h)
		return back; // (outside the panel: back, as the back button)
	if (s_page == PAGE_ABOUT)
		return back;
	if (y0 < s_mt_ra || y0 >= s_mt_rb)
		return 0;
	for (int i = 0; i < s_mt_n && i < MT_ROWS; i++) {
		const int top = s_mt_ty[i] - 7 - s_mt_lh / 2;
		if (y0 >= top && y0 < top + s_mt_lh) {
			s_mdrag = 0;
			if (s_side) {   // (the side bar had the focus: the row tapped takes it)
				s_side = 0;
				s_sel = i;
				return 0;
			}
			int a;
			const int rk = (s_page == PAGE_PORT || s_page == PAGE_CONTROLS) && x0 >= s_mt_px + PANEL_W - ROW_BTN_TOUCH ?
			               row_kind(i, &a) : -1;
			if (s_page == PAGE_CONTROLS && ((rk == CK_PORT1 && !p2_shown()) || (rk == CK_PORT2 && p2_deletable()))) {
				p2_add_del(rk == CK_PORT1);
				return 0;
			}
			if (rk == CK_ACT && act_extras(a) < RBX_KEY_EXTRA) { // (the Add button at the row's right)
				s_sel = i;
				s_touch_add = a;
				return 0;
			}
			if (s_page == PAGE_GENERAL && x0 >= s_mt_px + PANEL_W - ROW_BTN_TOUCH && gen_of(i) >= 0 &&
			    (gen_slot(i) || gen_extras(gen_of(i)) + 1 < RBX_GEN_KEYS)) { // (a general input's Add / Delete)
				s_sel = i;
				s_touch_gen = i;
				return 0;
			}
			if (rk == CK_ACT2) { // (its Delete)
				act_remove(ACT2_ACT(a), ACT2_X(a));
				s_sel = port_row_of_act(ACT2_ACT(a));
				s_changed = 1;
				return 0;
			}
			if (i == s_sel)
				return ok; // (the selected row again: as the confirm button)
			s_sel = i;
			s_reset_armed = 0;
			return 0;
		}
	}
	return 0;
}

rbx_menu_result rbx_menu_update(uint32_t buttons)
{
	if (s_close_now) {   // (About from the list's footer closed)
		s_close_now = s_about_direct = 0;
		s_prev_buttons = buttons;
		return RBX_MENU_CLOSE;
	}
	int ps_closed = ps_poll();
	if (ps_closed)
		s_pop = 0;
	if (ps_closed && s_page == PAGE_ABOUT && s_about_direct) {   // (About from the footer: the PS button opens the
		s_about_direct = 0;                                      // options there, user 11-29: "PS always the menu")
		go_page(PAGE_MAIN);
		s_dirty = 1;
		ps_closed = 0;
		s_prev_buttons = buttons;
		return RBX_MENU_STAY;
	}
	static uint32_t rec_held;   // (keys held when a recording ended: not menu keys until let go, nor their repeats)
	if (s_rec) {   // recording a command (rec_step): every key is a step; START done, SELECT the last step away
		const uint32_t edge = buttons & ~s_prev_buttons;
		s_prev_buttons = buttons;
		rec_held = buttons;
		if (ps_closed || s_page != (s_rec == 2 ? PAGE_CMDSTEPS : PAGE_CMDEDIT))
			rec_end(0);
		else if (edge & SCE_CTRL_START)
			rec_end(s_rec != 2);
		else if (s_rec == 2) {   // one step: the keys held together, done when all are let go
			SceCtrlData pd;
			re_pad_read(0, &pd);
			const rbx_cmd_step st = rec_read(buttons | rbx_stick_bits(pd.lx, pd.ly, pd.rx, pd.ry));
			rbx_cmd_step *a = &s_rec_st[0];
			if (!s_rec_ready)
				s_rec_ready = !st.dirs && !st.btns;   // (the confirm press let go first)
			else if (st.dirs || st.btns) {
				if (!s_rec_n) {
					memset(a, 0, sizeof(*a));
					s_rec_t0 = rbx_time_us();
				}
				// (a diagonal let go one direction first: kept)
				if (__builtin_popcount(st.dirs) >= __builtin_popcount(a->dirs))
					a->dirs = st.dirs;
				a->btns |= st.btns;
				s_rec_n = 1;
				s_dirty = 1;
			} else if (s_rec_n) {   // (let go: held this many ticks)
				const int t = (int)((rbx_time_us() - s_rec_t0 + 8333) / 16667);
				a->hold = (uint8_t)(t < 1 ? 1 : t > RBX_CMD_HOLD_MAX ? RBX_CMD_HOLD_MAX : t);
				rec_end(1);
			}
		} else if (edge & SCE_CTRL_SELECT) {
			if (s_rec_n)
				s_rec_n--;
			s_rec_t0 = rbx_time_us();   // (the keys held now: from here)
			s_dirty = 1;
		} else {
			SceCtrlData pd;
			re_pad_read(0, &pd);
			rec_step(buttons | rbx_stick_bits(pd.lx, pd.ly, pd.rx, pd.ry));
		}
		return RBX_MENU_STAY;
	}
	rec_held &= buttons;
	buttons &= ~rec_held;
	static uint64_t rep_next;
	uint32_t pressed = key_repeat(buttons, buttons & ~s_prev_buttons, &rep_next);
	s_prev_buttons = buttons;
	if (pressed)
		s_dirty = 1;
	if (pressed)
		s_mdrag = 0;   // (the buttons bring the selected row back on screen)
	if (s_page != PAGE_TEDIT && !s_bind && !s_vc_ask)
		pressed |= menu_touch(g_settings.menu_confirm == RBX_CONFIRM_CIRCLE);
	if (s_touch_gen >= 0) {
		const int r = s_touch_gen;
		s_touch_gen = -1;
		gen_add_del(r);
		return RBX_MENU_STAY;
	}
	if (s_touch_add >= 0) {
		const int a = s_touch_add;
		s_touch_add = -1;
		key_add(a);
		return RBX_MENU_STAY;
	}
	if (!s_list_mode) { // (the list's loop has its own: one tick a frame)
		int fxx[6], fxy[6];
		const int fxn = touch_read(fxx, fxy);
		touch_fx(fxn, fxx[0], fxy[0]);
	}
	if (re_pad_changed()) { // a controller came or went: the Port pages and the Device list show them, the whole panel again
		s_dirty = 1;
		s_drawn_h = 0;
		if (s_kp && !p2_shown() && (s_page == PAGE_PORT || s_page == PAGE_TURBO || s_page == PAGE_COMBO || s_page == PAGE_CMDKEYS ||
			s_page == PAGE_STICK)) {
			// the device of this port went away (its row is gone): back to Controls
			s_pop = s_bind = 0;
			go_page(PAGE_CONTROLS);
			s_kp = 0;
		}
		if (s_sel >= page_items())
			s_sel = page_items() > 0 ? page_items() - 1 : 0;
	}
	rbx_menu_result r = RBX_MENU_STAY;
	if (s_page == PAGE_TEDIT && !ps_closed) { // touch layout editor: touch and its own buttons
		tedit_update(pressed);
		return RBX_MENU_STAY;
	}
	const int n = page_items();
	if (s_vc_ask) {
		// VitaControl off: confirm = its lines commented out in the plugin lists (copies kept), then the Vita restarts
		const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
		const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
		if ((pressed & ok) && !ps_closed) {
			const int kind = s_vc_ask;
			s_vc_ask = 0;
			const int r = kind == 1 ? re_pad_vitacontrol_off() : kind == 2 ? re_pad_vitacontrol_on() : 1;
			RBX_LOG("input engine restart %d: %d", kind, r);
			if (r > 0) {
				rbx_settings_save(); // (the chosen engine stays)
				scePowerRequestColdReset();
			} else
				rbx_osd_show(r < 0 ? "Could not change the plugin list (config.txt)" : "VitaControl is not in the plugin list");
		} else if ((pressed & (back | SCE_CTRL_START)) || ps_closed) {
			s_vc_ask = 0; // cancelled: Native again (the chosen engine cannot run without the restart), and on out of Controls
			g_settings.input_engine = RE_PAD_ENGINE_NATIVE;
			re_pad_engine_set(g_settings.input_engine);
			s_changed = 1;
			page_back();
		}
		if (!s_vc_ask) {
			s_dirty = 1;
			s_drawn_h = 0;
		}
		return RBX_MENU_STAY;
	}
	if (s_hk_bind) {   // a shortcut's keys: all let go first, then the keys pressed together, taken when let go
		const uint32_t b = buttons & RBX_HK_KEYS;
		int cancel = ps_closed, done = 0;
		if (!s_hk_ready)
			s_hk_ready = !b;
		else if (b)
			s_hk_mask |= b;
		else if (s_hk_mask)
			done = 1;
		if (!s_hk_mask && rbx_time_us() - s_hk_t > BIND_US)
			cancel = 1;
		if (done) {
			const int h = s_hk_bind - 1;
			int clash = -1;
			for (int j = 0; j < RBX_HK_COUNT; j++)
				if (j != h && g_settings.hotkey[j] == s_hk_mask)
					clash = j;
			if (__builtin_popcount(s_hk_mask) > 2)
				rbx_osd_show("One key, or two together");
			else if (clash >= 0)
				rbx_osd_show(T("Those keys are already: %s"), T(s_hk_name[clash]));
			else {
				g_settings.hotkey[h] = s_hk_mask;
				s_changed = 1;
			}
			cancel = 1;
		}
		if (cancel)
			s_hk_bind = 0;
		s_dirty = 1;
		s_prev_buttons = buttons;
		return RBX_MENU_STAY;
	}
	if (s_side && !s_pop && !s_bind) {   // the side bar: up / down the categories, right or confirm into the page
		const int so_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
		const uint32_t sok = so_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, sback = so_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
		if (pressed & (SCE_CTRL_UP | SCE_CTRL_LTRIGGER))
			cat_step(-1);
		else if (pressed & (SCE_CTRL_DOWN | SCE_CTRL_RTRIGGER))
			cat_step(+1);
		else if ((pressed & sok) && s_list_mode && page_cat(s_page) == CAT_QUICK)
			r = RBX_MENU_EXIT;   // (the list's Close the app row: at once)
		else if (pressed & (SCE_CTRL_RIGHT | sok)) {
			s_side = 0;
			if (s_page == PAGE_ABOUT)
				s_mtgt = 0;
		} else if ((pressed & sback) && !ps_closed)
			r = RBX_MENU_CLOSE;
		pressed &= ~(REPEAT_KEYS | SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER | sok | sback);
		goto side_done;
	}
	if ((pressed & (SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER)) && !s_pop && !s_bind && s_page != PAGE_ABOUT) {
		cat_step(pressed & SCE_CTRL_LTRIGGER ? -1 : +1);   // (L / R: the categories, the page's focus kept)
		pressed &= ~(SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER);
		s_dirty = 1;
		return RBX_MENU_STAY;
	}
	if (s_bind && s_page == PAGE_GENERAL) {
		// a general input's key: every button of every device up first (the confirm press), then the first device a key
		// goes down on. One key: taken when it is let go (a second key may still come while it is held); two keys down
		// together: taken at once. The d-pad, the PS button or 5 s without a key cancel
		const int g = gen_of(s_sel), gs = gen_slot(s_sel);
		int cancel = ps_closed || g < 0, done = 0;
		uint32_t any = 0, dpad = buttons & REPEAT_KEYS, cur = 0, first = 0;
		int first_prof = -1;
		for (int pl = 0; pl < RE_PAD_PLAYERS; pl++) {
			SceCtrlData pd;
			if (re_pad_port(pl) < 0 || !re_pad_read(pl, &pd))
				continue;
			const uint32_t k = rbx_keys_of((pd.buttons & ~RBX_STICK_BITS) | rbx_stick_bits(pd.lx, pd.ly, pd.rx, pd.ry) |
				(re_pad_port(pl) == 0 ? rbx_touch_rear_peek() : 0));   // (the Vita's own: its rear touch quarters too)
			const int prof = re_pad_player_profile(pl);
			any |= k;
			dpad |= pd.buttons & REPEAT_KEYS;
			if (s_gb_keys && prof == s_gb_prof)
				cur |= k;
			else if (!s_gb_keys && k && first_prof < 0) {
				first_prof = prof;
				first = k;
			}
		}
		if (rbx_testpad_last()) {   // (log builds: the test input script's keys, as the first player's device)
			const uint32_t k = rbx_keys_of(rbx_testpad_last() & ~RBX_STICK_BITS);
			const int prof = re_pad_player_profile(0);
			any |= k;
			if (s_gb_keys && prof == s_gb_prof)
				cur |= k;
			else if (!s_gb_keys && k && first_prof < 0) {
				first_prof = prof;
				first = k;
			}
		}
		if (!s_bind_ready) {
			if (!any && !dpad)
				s_bind_ready = 1;
		} else if (!s_gb_keys) {
			if (first) {
				s_dirty = 1;   // (the row shows the key held)
				s_gb_prof = first_prof;
				s_gb_keys = first & (0u - first);   // (the lowest; two or more at once: the two lowest, at once)
				if (bits_n(first) >= 2) {
					const uint32_t rest = first & ~s_gb_keys;
					s_gb_keys |= rest & (0u - rest);
					done = 1;
				}
			} else if (dpad & ~s_bind_prev)
				cancel = 1;
		} else if (!(cur & s_gb_keys))
			done = 1;   // (the one key let go: it alone)
		else if (cur & ~s_gb_keys) {
			const uint32_t rest = cur & ~s_gb_keys;   // (a second key while the first is held: the two)
			s_gb_keys |= rest & (0u - rest);
			done = 1;
		}
		s_bind_prev = dpad;
		if (!done && !s_gb_keys && rbx_time_us() - s_bind_t > BIND_US)
			cancel = 1;
		if (done && !cancel) {
			// the shortcut keys stay theirs (the menu, quick save, quick load)
			int hk_clash = 0;
			for (int h = 0; h < RBX_HK_COUNT; h++)
				hk_clash |= g_settings.hotkey[h] && s_gb_keys == rbx_keys_of(g_settings.hotkey[h]);
			if (hk_clash)
				rbx_osd_show("Those keys are a shortcut (Settings > Shortcut keys)");
			else {
				g_settings.gen[g][gs].prof = s_gb_prof;
				g_settings.gen[g][gs].keys = s_gb_keys;
				s_changed = 1;
			}
			cancel = 1;
		}
		if (cancel) {
			s_bind = 0;
			s_gb_keys = 0;
			if (s_gb_add >= 0) {   // (a more key not given: its row goes)
				const int a = s_gb_add;
				s_gb_add = -1;
				s_sel = gen_row_of(g_settings.gen[a / RBX_GEN_KEYS][a % RBX_GEN_KEYS].keys ? a : a / RBX_GEN_KEYS * RBX_GEN_KEYS);
			}
			s_dirty = 1;
		}
		return RBX_MENU_STAY;
	}
	if (s_bind) {
		// key binding: wait until every button is up (the confirm press), then the first button pressed is the key.
		// The d-pad, the PS button or 5 s without a button cancel
		int act, key = -1, cancel = ps_closed || !CTRL_PAGE;
		const int k = row_kind(s_sel, &act);
		uint32_t keys = 0;
		for (int i = 0; i < RBX_KEY_LANY; i++) // (a whole stick is not a press)
			keys |= rbx_key_mask(i);
		// a player's own page: its own device alone (another controller's buttons are not taken). Keys are looked for
		// from the last: a controller's L2 / R2 is also L / R in the menus, the key is L2 / R2
		uint32_t bb = buttons, bp = pressed;
		SceCtrlData pd;
		if (s_page == PAGE_PORT || s_page == PAGE_TURBO || s_page == PAGE_AIM) {
			re_pad_read(s_kp, &pd);
			bb = (pd.buttons & ~RBX_STICK_BITS) | rbx_stick_bits(pd.lx, pd.ly, pd.rx, pd.ry);
			if (re_pad_port(s_kp) == 0)   // (the Vita's own: its rear touch quarters too)
				bb |= rbx_touch_rear_peek();
			bp = bb & ~s_bind_prev;
			s_bind_prev = bb;
		} else {
			re_pad_read(0, &pd);
			const uint32_t sb = rbx_stick_bits(pd.lx, pd.ly, pd.rx, pd.ry) | rbx_touch_rear_peek();
			bb = buttons | sb;
			bp = pressed | (sb & ~s_bind_prev);
			s_bind_prev = sb;
		}
		if (!s_bind_ready) {
			if (!((buttons | bb) & (keys | REPEAT_KEYS)))
				s_bind_ready = 1;
		} else {
			for (int i = RBX_KEY_LANY - 1; i >= 0 && key < 0; i--)
				if (bp & rbx_key_mask(i))
					key = i;
			if (key < 0 && ((pressed | bp) & REPEAT_KEYS))
				cancel = 1;
		}
		if (key < 0 && rbx_time_us() - s_bind_t > BIND_US)
			cancel = 1;
		int ck, cf;
		if (!row_key(k, act, &ck, &cf))
			cancel = 1;
		if (key >= 0 && !cancel) {
			row_set_key(k, act, key);
			s_changed = 1;
			warn_clash(key, cf);
			if (s_bind_all && k == CK_ACT && act != RBX_ACT_START) { // Set all controls: the next key row
				int a2;
				s_sel++;
				while (row_kind(s_sel, &a2) == CK_ACT2)
					s_sel++;
				s_bind_ready = 0;
				s_bind_t = rbx_time_us();
			} else
				s_bind = 0;
			s_dirty = 1;
		} else if (cancel) {
			if (k == CK_ACT2 && s_page == PAGE_PORT) { // a more key not given (or not given again): it goes
				act_remove(ACT2_ACT(act), ACT2_X(act));
				s_sel = port_row_of_act(ACT2_ACT(act));
				s_changed = 1;
			}
			s_bind = 0;
			s_dirty = 1;
		}
		return RBX_MENU_STAY;
	}
	{
		const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
		const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
		const char *names[MAX_CHOICES], *title;
		int cur;
		const int nc = item_choices(names, &cur, &title);
		if (s_pop && !ps_closed) { // choice window: up/down, confirm sets, back closes
			if (s_pop_sel >= nc) // (the Device list got shorter)
				s_pop_sel = nc > 0 ? nc - 1 : 0;
			if (!nc)
				s_pop = 0;
			else if (pressed & SCE_CTRL_UP)
				s_pop_sel = wrap(s_pop_sel - 1, nc);
			else if (pressed & SCE_CTRL_DOWN)
				s_pop_sel = wrap(s_pop_sel + 1, nc);
			else if (pressed & ok) {
				set_choice(s_pop_sel);
				if (s_rec)
					s_pop_keep = 0, s_pop = 0;
				else if (s_pop_keep) { // (the combo window's second key next; a step's buttons: the same row)
					s_pop_keep = 0;
					if (s_page == PAGE_COMBO)
						s_pop_sel = 0;
				} else
					s_pop = 0;
				if (s_page != PAGE_CHEATS) // (cheats are not saved)
					s_changed = 1;
			} else if (pressed & (back | SCE_CTRL_START)) {
				if (s_combo_mask) // combo window: keep the keys picked so far
					combo_done();
				s_pop = 0;
			}
			if (!s_pop) {
				s_drawn_h = 0; // the whole panel again (the window covered part of it)
				s_combo_mask = 0;
			}
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_SQUARE) && s_page == PAGE_FOLDER_LIST && s_sel < fl_count() && !ps_closed) { // Square: removed
			rbx_folder_remove(s_fd_kind, s_sel);
			if (s_sel >= page_items())
				s_sel = page_items() > 0 ? page_items() - 1 : 0;
			s_changed = 1;
			s_dirty = 1;
			s_drawn_h = 0;   // (a row less: the panel shorter)
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_SQUARE) && s_page == PAGE_HOTKEYS && s_sel > RBX_HK_MENU && s_sel < RBX_HK_COUNT && !ps_closed) {
			g_settings.hotkey[s_sel] = 0;   // (Square: none; the menu's keys always kept)
			s_changed = 1;
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_SQUARE) && s_page == PAGE_CMDKEYS && s_sel < RBX_COMBO_SRC && !ps_closed) { // Square: none
			prt()->cmdk[s_combo_order[s_sel]] = 0;
			s_changed = 1;
			s_dirty = 1;
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_SQUARE) && s_page == PAGE_CMDSTEPS && s_sel < page_rows_all() - 3 && !ps_closed) { // Square: deleted
			rbx_cmd_step st[RBX_CMD_STEPS];
			const int n = steps_get(st);
			memmove(st + s_sel, st + s_sel + 1, (size_t)(n - s_sel - 1) * sizeof(st[0]));
			steps_set(st, n - 1);
			s_changed = 1;
			s_dirty = 1;
			s_drawn_h = 0;
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_SQUARE) && s_page == PAGE_COMBO && s_sel < RBX_COMBO_SRC && !ps_closed) { // Square: no combo
			prt()->combo[s_combo_order[s_sel]] = 0;
			s_changed = 1;
			s_dirty = 1;
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_TRIANGLE) && s_page == PAGE_CONTROLS && !ps_closed) { // 1P row: Add a 2P; 2P row: Delete it
			int act;
			const int k = row_kind(s_sel, &act);
			if ((k == CK_PORT1 && !p2_shown()) || (k == CK_PORT2 && p2_deletable())) {
				p2_add_del(k == CK_PORT1);
				return RBX_MENU_STAY;
			}
		}
		if ((pressed & SCE_CTRL_TRIANGLE) && s_page == PAGE_PORT && !ps_closed) { // a key row: one more key
			int act;
			const int k = row_kind(s_sel, &act);
			if (k == CK_ACT) {
				key_add(act);
				return RBX_MENU_STAY;
			}
			if (k == CK_ACT2) { // (a more key: Triangle takes it away again)
				act_remove(ACT2_ACT(act), ACT2_X(act));
				s_sel = port_row_of_act(ACT2_ACT(act));
				s_changed = 1;
				s_dirty = 1;
				return RBX_MENU_STAY;
			}
		}
		if ((pressed & SCE_CTRL_SQUARE) && s_page == PAGE_GENERAL && gen_of(s_sel) >= 0 && !ps_closed) { // Square: no key
			const int g = gen_of(s_sel), s = gen_slot(s_sel);
			if (s) {   // (a more key: its row goes)
				gen_remove(g, s);
				s_sel = gen_row_of(g * RBX_GEN_KEYS);
			} else
				g_settings.gen[g][0].keys = 0;
			s_changed = 1;
			s_dirty = 1;
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_TRIANGLE) && s_page == PAGE_GENERAL && gen_of(s_sel) >= 0 && !ps_closed) {
			gen_add_del(s_sel);   // (an input's row: one more key; a more key's row: it goes)
			return RBX_MENU_STAY;
		}
		if ((pressed & SCE_CTRL_SQUARE) && CTRL_PAGE && !ps_closed) { // a key row that can be none: Square sets None
			int act, ck, cf;
			const int k = row_kind(s_sel, &act);
			if (row_key(k, act, &ck, &cf) && (k == CK_TURBO_KEY || k == CK_G_FIRE || k == CK_G_RELOAD ||
			    (k == CK_ACT && act >= RBX_ACT_B3))) {
				row_set_key(k, act, RBX_KEY_NONE);
				s_changed = 1;
				s_dirty = 1;
				return RBX_MENU_STAY;
			}
		}
		if ((pressed & ok) && CTRL_PAGE && !ps_closed) { // a key row: wait for the button (no choice window)
			int act, ck, cf;
			if (row_key(row_kind(s_sel, &act), act, &ck, &cf)) {
				bind_begin(0);
				return RBX_MENU_STAY;
			}
		}
		if ((pressed & ok) && nc && !ps_closed) {
			s_pop = 1;
			s_combo_mask = 0; // the combo window starts at its first step
			s_pop_sel = cur;
			s_pop_top = -1;
			s_drawn_h = 0;
			return RBX_MENU_STAY;
		}
	}
	if (s_page == PAGE_ABOUT) { // up/down: the text moves (eased; held keys repeat), L/R a page
		if (pressed & SCE_CTRL_UP) s_mtgt -= ABOUT_LH * 2;
		if (pressed & SCE_CTRL_DOWN) s_mtgt += ABOUT_LH * 2;
		if (pressed & SCE_CTRL_LTRIGGER) s_mtgt -= ABOUT_LH * (ABOUT_VISIBLE - 1);
		if (pressed & SCE_CTRL_RTRIGGER) s_mtgt += ABOUT_LH * (ABOUT_VISIBLE - 1);
		if (pressed & (SCE_CTRL_UP | SCE_CTRL_DOWN | SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER)) {
			s_mvel = 0;
			s_mdrag = 0;
			s_dirty = 1;
		}
		pressed &= ~REPEAT_KEYS;
	}
	if (pressed & SCE_CTRL_UP) {
		s_sel = wrap(s_sel - 1, n);
		s_reset_armed = 0;
	}
	if (pressed & SCE_CTRL_DOWN) {
		s_sel = wrap(s_sel + 1, n);
		s_reset_armed = 0;
	}
	if (top_page() && s_page != PAGE_TEDIT) {   // (a category's page: Left to the side bar, Right does nothing)
		if (pressed & SCE_CTRL_LEFT) {
			s_side = 1;
			s_reset_armed = 0;
			s_dirty = 1;
			pressed &= ~SCE_CTRL_LEFT;
		}
		pressed &= ~SCE_CTRL_RIGHT;
	}
	if (pressed & SCE_CTRL_LEFT)
		change(-1);
	if (pressed & SCE_CTRL_RIGHT)
		change(+1);
	// confirm/back follow the setting (Cross/Circle). If the setting changes during this input, use the setting at press time
	const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
	const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
	if (pressed & ok)
		r = confirm();
	else if (pressed & back) {
		if (s_page == PAGE_MAIN)
			s_side = 1;   // (Quick menu's page: back to the side bar; back there closes the menu)
		else
			back_out();
	}
side_done:
	if (pressed & SCE_CTRL_START) {
		r = RBX_MENU_CLOSE;
		s_keep_place = (buttons & MENU_OPEN_COMBO) == MENU_OPEN_COMBO && !s_list_mode;
	}
	if (ps_closed) { // PS closes the menu as SELECT+START does (opens again where it was)
		if (s_page == PAGE_TEDIT) {
			rbx_touch_save();
			page_back();
		}
		r = RBX_MENU_CLOSE;
		s_keep_place = !s_list_mode;
	}
	// memory card write only when the user changed something (no card I/O otherwise while a game is loaded)
	if (r != RBX_MENU_STAY && r != RBX_MENU_SAVE && s_changed) {
		rbx_settings_save();
		s_changed = 0;
	}
	return r;
}

// ================================ drawing ================================
// "Re" white + "BOX" in the brand colour (Re franchise naming rule, as the app art). Returns the width
static int draw_brand(UiCanvas *c, int x, int y, float scale)
{
	int w = ui_text(c, x, y, COL_TEXT, scale, "Re");
	w += ui_text(c, x + w, y, COL_BRAND, scale, "BOX");
	return w;
}

// one About line (heading lines start with '#'; the "ReBOX" heading uses the brand colours)
static void about_line(UiCanvas *c, int x, int y, const char *t)
{
	if (!t[0])
		return;
	if (!strncmp(t, "#ReBOX", 6)) {
		const int w = draw_brand(c, x, y, 1.0f);
		ui_text(c, x + w, y, COL_TEXT, 1.0f, t + 6);
		return;
	}
	const int head = t[0] == '#';
	ui_text(c, x, y, head ? COL_SEL : (t[0] == ' ' ? COL_DIM : COL_TEXT), head ? 1.0f : 0.85f, t + head);
}

#define VAL_ON "\x01on"   // item value: draw a toggle switch (two-state items only)
#define VAL_OFF "\x01off"
// the selected row: a soft bar with a shadow and a blinking outline (a steady one under the choice window)
static void sel_bar(UiCanvas *c, int x, int by, int w, int h)
{
	rrect(c, x, by, w, h, 8, theme()->pill);   // (a pill of the accent, its mark at the left)
	rrect(c, x + 6, by + 9, 3, h - 18, 1, COL_SEL);
	if (s_pop || s_rec) // the choice window or the recording is over it
		rrect_outline(c, x, by, w, h, 8, 2, COL_FOCUS_STILL);
	else
		focus_at(c, x, by, w, h);
}
// a toggle switch from x (TOGGLE_W wide), centred on cy: a pill with the knob on the right (on, accent colour) or left
#define TOGGLE_W 46
static void toggle_switch(UiCanvas *c, int x, int cy_i, int on)
{
	const float r = 10.0f, x0 = (float)x + r, x1 = x0 + 26.0f, cy = (float)cy_i;
	const uint32_t track = on ? theme()->toggle_on : theme()->toggle_off;
	ui_circle(c, x0, cy, r, track);
	ui_circle(c, x1, cy, r, track);
	ui_rect(c, (int)x0, (int)(cy - r), (int)(x1 - x0), (int)(2 * r), track);
	ui_circle(c, on ? x1 : x0, cy, r - 3.0f, UI_RGBA(0xF4, 0xF4, 0xF4, 0xFF));
}

// s (translated) cut to fit w pixels at scale sc, "..." at its end when cut (UTF-8: whole characters)
static const char *fit_text(const char *s, float sc, int w, char *buf, int n)
{
	s = T(s);
	if (ui_text_width(sc, s) <= w)
		return s;
	snprintf(buf, (size_t)n, "%s", s);
	for (int l = (int)strlen(buf); l > 0;) {
		do
			l--;
		while (l > 0 && ((unsigned char)buf[l] & 0xc0) == 0x80);
		memcpy(buf + l, "...", 4);
		if (ui_text_width(sc, buf) <= w)
			break;
	}
	return buf;
}

static void item(UiCanvas *c, int px, int ty, int i, int sel, const char *name, const char *value)
{
	if (i == sel)
		sel_bar(c, px + 12, ty - 7 - (LINE_H - 6) / 2, PANEL_W - 40, LINE_H - 6); // bar centred on the text
	char nb[160];
	// (user 11-25: a long name, a cheat's, ran over its value: cut before the value's column)
	ui_text(c, px + 40, ty, i == sel ? COL_TEXT : COL_ITEM, 1.0f,
	        value ? fit_text(name, 1.0f, VALUE_X - 40 - 16, nb, sizeof(nb)) : name);
	const uint32_t vcol = i == sel ? COL_SEL : COL_DIM;   // (values quieter than the names, the selected one in the accent)
	if (value && value[0] == 1)   // two-state item as a toggle switch
		toggle_switch(c, px + VALUE_X, ty - 7, value[2] == 'n');
	else if (value) {
		char buf[96], vb[96];   // (a long value, a cheat's option: cut at the panel's edge, the arrows kept)
		if (top_page())   // (a category's page: chosen with the confirm button, no Left / Right arrows)
			snprintf(buf, sizeof(buf), "%s%s", RBX_NO_TR, fit_text(value, 1.0f, PANEL_W - 40 - VALUE_X, vb, sizeof(vb)));
		else
			snprintf(buf, sizeof(buf), "< %s >", fit_text(value, 1.0f, PANEL_W - 40 - VALUE_X - ui_text_width(1.0f, "<  >"), vb, sizeof(vb)));
		ui_text(c, px + VALUE_X, ty, vcol, 1.0f, buf);
	}
}

static void thick_line(UiCanvas *c, float x0, float y0, float x1, float y1, uint32_t col)
{
	ui_line(c, x0, y0, x1, y1, 2.4f, col);
}

// a direction as an arrow centred on (cx, cy) (none: a dot)
static void draw_dir(UiCanvas *c, int cx, int cy, int dirs, uint32_t col)
{
	const float dx = (dirs & RBX_CMD_RIGHT) ? 1.0f : (dirs & RBX_CMD_LEFT) ? -1.0f : 0.0f;
	const float dy = (dirs & RBX_CMD_DOWN) ? 1.0f : (dirs & RBX_CMD_UP) ? -1.0f : 0.0f;
	if (dx == 0.0f && dy == 0.0f) {
		ui_circle(c, (float)cx, (float)cy, 4.0f, col);
		return;
	}
	const float l = (dx != 0.0f && dy != 0.0f) ? 0.7071f : 1.0f, ux = dx * l, uy = dy * l, r = 9.0f;
	const float tx = cx + ux * r, ty = cy + uy * r;
	thick_line(c, cx - ux * r, cy - uy * r, tx, ty, col);
	// the head: back from the tip, turned 45 degrees each way
	thick_line(c, tx, ty, tx + (-ux - uy) * 0.7071f * 6.0f, ty + (-uy + ux) * 0.7071f * 6.0f, col);
	thick_line(c, tx, ty, tx + (-ux + uy) * 0.7071f * 6.0f, ty + (-uy - ux) * 0.7071f * 6.0f, col);
}

// a macro's steps for the eye: an arrow for each direction, the buttons by name ("<arrow>+Button 1"). Past x1 it stops
// with "...", or with a line height (lh > 0) goes on below from x0. With c NULL it only measures: the first line's width
static int s_seq_lines;   // (the lines the last draw_seq took)
static int draw_seq(UiCanvas *c, int x0, int ty, uint32_t col, const char *seq, int x1, int lh)
{
	s_seq_lines = 1;
	rbx_cmd_step st[RBX_CMD_STEPS];
	const int n = rbx_cmd_parse(seq, st, RBX_CMD_STEPS);
	int x = x0, w = 0, line0 = 1;
	if (!n) {
		if (c)
			ui_text(c, x0, ty, col, 1.0f, "Empty");
		return ui_text_width(1.0f, "Empty");
	}
	for (int i = 0; i < n; i++) {
		char t[160];
		int o = snprintf(t, sizeof(t), RBX_NO_TR);
		const int arrow = st[i].dirs != 0;
		if (!st[i].dirs && !st[i].btns)   // (no keys: a wait)
			o += snprintf(t + o, sizeof(t) - (size_t)o, "%s", T("Wait"));
		for (int k = 0; k < RBX_CMD_BTNS && o < (int)sizeof(t); k++)
			if (st[i].btns & (1 << k))
				o += snprintf(t + o, sizeof(t) - (size_t)o, "%s%s", o > 1 || arrow ? "+" : "", T(s_step_btn[k]));
		char tk[32];   // (its ticks, as held: apart from the keys, dimmed)
		const int to = snprintf(tk, sizeof(tk), RBX_NO_TR);
		snprintf(tk + to, sizeof(tk) - (size_t)to, T("%d frames"), st[i].hold ? st[i].hold : RBX_CMD_FRAMES_DEF);
		const int kw = o > 1 ? ui_text_width(1.0f, t) + 5 : 0;
		const int gap = i ? 18 : 0, sw = (arrow ? 22 : 0) + kw + ui_text_width(1.0f, tk);
		if (x + gap + sw > x1) {
			if (lh > 0 && x > x0) {
				x = x0;
				ty += lh;
				line0 = 0;
				s_seq_lines++;
			} else {
				if (c)
					ui_text(c, x + gap, ty, col, 1.0f, RBX_NO_TR "...");
				if (line0)
					w = x + gap + ui_text_width(1.0f, RBX_NO_TR "...") - x0;
				break;
			}
		} else
			x += gap;
		if (c && arrow)
			draw_dir(c, x + 10, ty - 7, st[i].dirs, col);
		if (c && o > 1)
			ui_text(c, x + (arrow ? 22 : 0), ty, col, 1.0f, t);
		if (c)
			ui_text(c, x + (arrow ? 22 : 0) + kw, ty, COL_DIM, 1.0f, tk);
		x += sw;
		if (line0)
			w = x - x0;
	}
	return w;
}

// Draw a button symbol starting at (x, cy), vertically centered on cy, and return the width used. L, R, Select, Start, None as text
static int draw_key(UiCanvas *c, int x, int cy, int ty, int key, uint32_t text_col)
{
	const float r = 9.0f;
	const float cx = x + r + 1;
	switch (key) {
	case RBX_KEY_CROSS: {
		const uint32_t col = UI_RGBA(0x7C, 0xB4, 0xF0, 0xFF);
		thick_line(c, cx - r * 0.8f, cy - r * 0.8f, cx + r * 0.8f, cy + r * 0.8f, col);
		thick_line(c, cx - r * 0.8f, cy + r * 0.8f, cx + r * 0.8f, cy - r * 0.8f, col);
		return (int)(r * 2 + 2);
	}
	case RBX_KEY_CIRCLE:
		ui_circle(c, cx, cy, r, UI_RGBA(0xFF, 0x6E, 0x6E, 0xFF));
		ui_circle(c, cx, cy, r - 2.5f, COL_PANEL);
		return (int)(r * 2 + 2);
	case RBX_KEY_SQUARE: {
		const uint32_t col = UI_RGBA(0xF0, 0xA0, 0xD8, 0xFF);
		const float h = r * 0.85f;
		ui_rect(c, (int)(cx - h), (int)(cy - h), (int)(h * 2), 2, col);
		ui_rect(c, (int)(cx - h), (int)(cy + h - 2), (int)(h * 2), 2, col);
		ui_rect(c, (int)(cx - h), (int)(cy - h), 2, (int)(h * 2), col);
		ui_rect(c, (int)(cx + h - 2), (int)(cy - h), 2, (int)(h * 2), col);
		return (int)(r * 2 + 2);
	}
	case RBX_KEY_TRIANGLE: {
		const uint32_t col = UI_RGBA(0x50, 0xE0, 0xC0, 0xFF);
		const float top = cy - r, bot = cy + r * 0.75f, half = r;
		thick_line(c, cx, top, cx - half, bot, col);
		thick_line(c, cx, top, cx + half, bot, col);
		thick_line(c, cx - half, bot, cx + half, bot, col);
		return (int)(r * 2 + 2);
	}
	default: {
		const char *name = rbx_key_name(key);
		ui_text(c, x, ty, text_col, 1.0f, name);
		return ui_text_width(1.0f, name);
	}
	}
}

// a combo value: "None" or the key glyphs joined by "+". Returns the width
static int combo_key_at(int *m, int *i)   // the next key of a combo mask to show (the d-pad's diagonals first); -1 done
{
	for (; *i < 4 + RBX_COMBO_TGT; (*i)++) {
		const int key = *i < 4 ? RBX_KEY_DUL + *i : s_combo_order[*i - 4];
		if (has_keys(*m, key)) {
			*m &= ~rbx_key_bits(key);
			(*i)++;
			return key;
		}
	}
	return -1;
}
static int draw_combo(UiCanvas *c, int x, int ty, int mask, uint32_t col)
{
	if (!mask)
		return ui_text(c, x, ty, col, 1.0f, "None");
	const int x0 = x;
	int first = 1, m = mask, i = 0, key;
	while ((key = combo_key_at(&m, &i)) >= 0) {
		if (!first)
			x += ui_text(c, x + 4, ty, col, 1.0f, "+") + 10;
		x += draw_key(c, x, ty - 7, ty, key, col);
		first = 0;
	}
	return x - x0;
}
static int combo_width(int mask) // (draw_combo's width without drawing)
{
	int w = 0, n = 0, m = mask, i = 0, k;
	while ((k = combo_key_at(&m, &i)) >= 0) {
		w += k <= RBX_KEY_TRIANGLE ? 20 : ui_text_width(1.0f, rbx_key_name(k));
		n++;
	}
	return w + (n > 1 ? (n - 1) * (ui_text_width(1.0f, "+") + 10) : 0);
}

// a key row's button at its right. Selected row: no box of its own (the focus bar is the box), Triangle and the word in the
// row's colours. Others: a small soft key with a + or x, no outline
static void row_button(UiCanvas *c, int px, int ty, int selected, int del)
{
	const int right = px + PANEL_W - 36;
	if (selected) {
		const char *word = del ? "Delete" : "Add";
		const int ww = ui_text_width(0.85f, word), x = right - ww - 26;
		draw_key(c, x, ty - 7, ty, RBX_KEY_TRIANGLE, COL_SEL);
		ui_text(c, right - ww, ty, COL_SEL, 0.85f, word);
	} else {
		const int cx = right - 14, cy = ty - 7;
		rrect(c, cx - 15, cy - 13, 30, 26, 6, UI_RGBA(0xFF, 0xFF, 0xFF, 0x20));
		if (del)
			for (int k = -5; k < 5; k++) {
				ui_rect(c, cx + k, cy + k, 2, 1, COL_ITEM);
				ui_rect(c, cx - k - 1, cy + k, 2, 1, COL_ITEM);
			}
		else {
			ui_rect(c, cx - 6, cy - 1, 12, 2, COL_ITEM);
			ui_rect(c, cx - 1, cy - 6, 2, 12, COL_ITEM);
		}
	}
}

// clash: the key also does something else in this game (shown in the warning colour with "!")
static void item_key_w(UiCanvas *c, int px, int ty, int i, int sel, const char *name, int key, int clash)
{
	const uint32_t col = clash ? COL_WARN : (i == sel) ? COL_SEL : COL_TEXT;
	item(c, px, ty, i, sel, name, NULL);
	int x = px + VALUE_X;
	ui_text(c, x, ty, col, 1.0f, "<");
	x += ui_text_width(1.0f, "< ");
	x += draw_key(c, x, ty - 7, ty, key, col);
	x += 6 + ui_text(c, x + 6, ty, col, 1.0f, ">");
	if (clash)
		ui_text(c, x + 8, ty, COL_WARN, 1.0f, "! duplicate");
}

static void item_key(UiCanvas *c, int px, int ty, int i, int sel, const char *name, int key)
{
	item_key_w(c, px, ty, i, sel, name, key, 0);
}

// a General Key Mapping row: "< Vita ( [key] + [key] ) >", the keys as the button glyphs (Select / Start first, as the
// system keys are written); no key: "None"
static void item_gen_key(UiCanvas *c, int px, int ty, int i, int sel, const char *name, const rbx_gen_key *k)
{
	if (!k->keys) {
		item(c, px, ty, i, sel, name, "None");
		return;
	}
	static const int order[RBX_KEY_LANY] = { RBX_KEY_SELECT, RBX_KEY_START, RBX_KEY_L, RBX_KEY_R, RBX_KEY_L2, RBX_KEY_R2,
		RBX_KEY_L3, RBX_KEY_R3, RBX_KEY_CROSS, RBX_KEY_CIRCLE, RBX_KEY_SQUARE, RBX_KEY_TRIANGLE, RBX_KEY_LUP, RBX_KEY_LDOWN,
		RBX_KEY_LLEFT, RBX_KEY_LRIGHT, RBX_KEY_RUP, RBX_KEY_RDOWN, RBX_KEY_RLEFT, RBX_KEY_RRIGHT };
	const uint32_t col = (i == sel) ? COL_SEL : COL_TEXT;
	item(c, px, ty, i, sel, name, NULL);
	int x = px + VALUE_X;
	char pb[48];
	snprintf(pb, sizeof(pb), "< %s (", re_pad_profile_name(k->prof));
	x += ui_text(c, x, ty, col, 1.0f, pb) + 2;
	int first = 1;
	for (int j = 0; j < RBX_KEY_LANY; j++)
		if (k->keys & (1u << order[j])) {
			if (!first)
				x += ui_text(c, x + 2, ty, col, 1.0f, "+") + 6;
			x += draw_key(c, x, ty - 7, ty, order[j], col);
			first = 0;
		}
	ui_text(c, x + 2, ty, col, 1.0f, ") >");
}

// one line of text (size 0.8): symbol chars (0x10-0x13) drawn as button icons
// its width, as drawn below
static float s_keys_sc = 0.8f;   // (the footer's button text: the UI theme's size)
#define KEY_BOX_PAD 5   // (a boxed key name: the space each side inside its outline)
static int keys_width(const char *s)
{
	char run[512]; // (as text_keys)
	int k = 0, w = 0;
	for (const char *p = s;; p++) {
		const unsigned char ch = (unsigned char)*p;
		if ((ch >= 0x10 && ch <= 0x15) || !ch || k == (int)sizeof(run) - 1) {
			run[k] = 0;
			if (k)
				w += ch == 0x15 ? ui_text_width(s_keys_sc * 0.85f, run) + KEY_BOX_PAD * 2 : ui_text_width(s_keys_sc, run);
			k = 0;
			if (!ch)
				return w;
			if (ch >= 0x10 && ch <= 0x13) {
				w += 22;
				continue;
			}
			if (ch >= 0x14)
				continue;
		}
		run[k++] = (char)ch;
	}
}
// a footer button: a pill of dark glass with a thin light edge
static void foot_button(UiCanvas *c, int x, int y, int w, int h)
{
	rrect(c, x, y, w, h, h / 2, UI_RGBA(0, 0, 0, 0x48));
	rrect(c, x + 1, y + 1, w - 2, h / 2 - 1, h / 2 - 1, UI_RGBA(0xFF, 0xFF, 0xFF, 0x0C));
	rrect_outline(c, x, y, w, h, h / 2, 1, UI_RGBA(0xFF, 0xFF, 0xFF, 0x38));
}
static int text_keys(UiCanvas *c, int x, int ty, uint32_t col, const char *s) // (the x after it)
{
	char run[512]; // (a run is looked up whole: longer than this, it would be split and stay untranslated)
	int k = 0;
	for (const char *p = s;; p++) {
		const unsigned char ch = (unsigned char)*p;
		if ((ch >= 0x10 && ch <= 0x15) || !ch || k == (int)sizeof(run) - 1) {
			run[k] = 0;
			if (k && ch == 0x15) {   // (a key's name: in a rounded outline, the text's height)
				const int tw = ui_text_width(s_keys_sc * 0.85f, run), bh = (int)(22.0f * s_keys_sc + 0.5f);
				rrect_outline(c, x, ty - bh + (int)(5.0f * s_keys_sc), tw + 2 * KEY_BOX_PAD, bh, 5, 1, col);
				ui_text(c, x + KEY_BOX_PAD, ty - (int)(1.0f * s_keys_sc), col, s_keys_sc * 0.85f, run);
				x += tw + 2 * KEY_BOX_PAD;
			} else if (k) {
				ui_text(c, x, ty, col, s_keys_sc, run);
				x += ui_text_width(s_keys_sc, run);
			}
			k = 0;
			if (!ch)
				break;
			if (ch == 0x14 || ch == 0x15)
				continue;
			if (ch >= 0x10 && ch <= 0x13) {
				static const int keys[4] = { RBX_KEY_TRIANGLE, RBX_KEY_CIRCLE, RBX_KEY_CROSS, RBX_KEY_SQUARE };
				x += draw_key(c, x, ty - 6, ty, keys[ch - 0x10], col) + 2;
				continue;
			}
		}
		run[k++] = (char)ch;
	}
	return x;
}

// ---- Content Download: the file downloaded with a progress window over the menu
static const char *s_ct_name;
static uint32_t *s_ct_under;
static void content_progress(const char *stage, int pct)
{
	UiCanvas *c = s_cv;
	const int mw = 640, mh = 130, mx = (SCREEN_W - mw) / 2, my = (SCREEN_H - mh) / 2;
	if (s_ct_under)   // (the menu under the window put back first: the shadow does not darken)
		ui_blit(c, s_ct_under);
	window_box(c, mx, my, mw, mh, COL_SEL, COL_PANEL);
	char t[96];
	if (pct >= 0)
		snprintf(t, sizeof(t), "%s %s  %d%%", T(stage), T(s_ct_name), pct);
	else
		snprintf(t, sizeof(t), "%s %s ...", T(stage), T(s_ct_name));
	ui_text(c, mx + 24, my + 46, COL_TEXT, 1.0f, t);
	rrect(c, mx + 24, my + 70, mw - 48, 14, 6, UI_RGBA(0xFF, 0xFF, 0xFF, 0x20));
	if (pct > 0)
		rrect(c, mx + 24, my + 70, (mw - 48) * (pct > 100 ? 100 : pct) / 100, 14, 6, COL_SEL);
	ui_text(c, mx + 24, my + mh - 18, COL_DIM, 0.8f, "Do not turn the Vita off");
	ui_commit(c);
	rbx_video_present();
}
// the ROM list's scan with a progress window (user 12-02: a Refresh looked frozen; a folder of 40,848 zips takes
// minutes to read on the Vita)
static uint64_t s_sp_last;
static int s_sp_cancel;   // (Refresh: the back button stops the scan; 2: pressed before, waiting for its release)
static int scan_progress(int stage, int done, int total)
{
	ps_poll();   // (the PS button: a double press still goes home during a long scan, user 12-02)
	if (s_sp_cancel) {
		SceCtrlData pad;
		const uint32_t back = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
		const int down = sceCtrlPeekBufferPositive(0, &pad, 1) >= 0 && (pad.buttons & back);
		if (s_sp_cancel == 2 && !down)
			s_sp_cancel = 1;
		else if (s_sp_cancel == 1 && down)
			return 1;
	}
	const uint64_t now = sceKernelGetProcessTimeWide();
	static int last_stage = -1;
	if (stage != last_stage) {   // (the start's timing: each stage's start in the log)
		RBX_LOG("games: scan stage %d", stage);
		last_stage = stage;
	}
	if (now - s_sp_last < 100000 || !s_cv)   // (a window 10 times a second)
		return 0;
	s_sp_last = now;
	UiCanvas *c = s_cv;
	const int mw = 640, mh = 130, mx = (SCREEN_W - mw) / 2, my = (SCREEN_H - mh) / 2;
	if (s_ct_under)
		ui_blit(c, s_ct_under);
	window_box(c, mx, my, mw, mh, COL_SEL, COL_PANEL);
	static const char *const stages[3] = { "Reading the ROM folder", "Checking the ROMs", "Looking in the merged sets" };
	const char *st = T(stages[stage < 0 || stage > 2 ? 1 : stage]);
	int pct = total > 0 ? (int)((int64_t)done * 100 / total) : -1;
	if (pct > 99)
		pct = 99;
	char t[128];
	if (pct >= 0)
		snprintf(t, sizeof(t), "%s  %d%%", st, pct);
	else
		snprintf(t, sizeof(t), "%s  (%d)", st, done);
	ui_text(c, mx + 24, my + 46, COL_TEXT, 1.0f, t);
	rrect(c, mx + 24, my + 70, mw - 48, 14, 6, UI_RGBA(0xFF, 0xFF, 0xFF, 0x20));
	if (pct > 0)
		rrect(c, mx + 24, my + 70, (mw - 48) * pct / 100, 14, 6, COL_SEL);
	if (stage == 0)
		ui_text(c, mx + 24, my + mh - 18, COL_DIM, 0.8f, T("A big folder takes a while: it is kept for the next start"));
	if (s_sp_cancel) {
		const char *cl = T("Cancel");
		char h[64];
		snprintf(h, sizeof(h), "%s %s", g_settings.menu_confirm == RBX_CONFIRM_CIRCLE ? "\xc3\x97" : "\xe2\x97\x8b", cl);
		ui_text(c, mx + mw - 24 - (int)(strlen(cl) * 9) - 30, my + 22, COL_DIM, 0.8f, h);
	}
	{   // (the window opaque: the theme's panel colour may be see-through, and the GPU's rows are behind the canvas)
		uint32_t *px = ui_pixels(c);
		for (int y = my; y < my + mh; y++)
			for (int x = mx; x < mx + mw; x++)
				px[y * SCREEN_W + x] |= 0xFF000000u;
	}
	ui_commit(c);
	rbx_video_present();
	return 0;
}
static int gl_scan(const char *const *dirs, int ndirs);
// gl_scan behind the progress window (the screen as it is under it)
// can_cancel: the back button stops it, the list as it was kept (-1 returned)
static int gl_scan_progress(const char *const *dirs, int ndirs, int can_cancel)
{
	ensure_canvases();
	s_ct_under = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
	if (s_ct_under) {   // the screen as shown (the list's rows are the GPU's, not on the canvas: user 12-02), opaque
		SceDisplayFrameBuf dfb;
		memset(&dfb, 0, sizeof(dfb));
		dfb.size = sizeof(dfb);
		const uint32_t *fb = sceDisplayGetFrameBuf(&dfb, SCE_DISPLAY_SETBUF_NEXTFRAME) >= 0 ? (const uint32_t *)dfb.base : NULL;
		if (fb)
			for (int y = 0; y < SCREEN_H; y++)
				for (int x = 0; x < SCREEN_W; x++)
					s_ct_under[y * SCREEN_W + x] = fb[y * (int)dfb.pitch + x] | 0xFF000000u;
		else
			memcpy(s_ct_under, ui_pixels(s_cv), (size_t)SCREEN_W * SCREEN_H * 4);
	}
	s_sp_last = sceKernelGetProcessTimeWide() - 60000;   // (the first window after 40 ms: not for a quick scan)
	rbx_video_strips_keep(1);   // (the list's GPU rows are drawn over the canvas: off under the window, user 12-02)
	s_sp_cancel = can_cancel ? 2 : 0;
	rbx_games_set_progress(scan_progress);
	const int r = gl_scan(dirs, ndirs);
	rbx_games_set_progress(NULL);
	s_sp_cancel = 0;
	rbx_video_strips_keep(0);
	free(s_ct_under);
	s_ct_under = NULL;
	return r;
}

// Cheat pack version. The content release has cheat.ver next to cheat.zip (the MAME cheat.7z release it was
// repacked from, e.g. "0.279"). A download writes it next to the zip, so the page can show what is installed and
// skip a download when that version is already the published one.
#define CHEAT_VER RBX_DATA_DIR "cheats/cheat.ver"
static char s_cv_local[16], s_cv_remote[16];
static volatile int s_cv_state;   // published version: 0 not asked, 1 asking, 2 known, 3 failed
static int s_cv_seen;             // state the menu last drew

static void cv_clean(char *v, size_t n)   // keep the first line, digits and dots only
{
	size_t k = 0;
	for (size_t i = 0; v[i] && k + 1 < n; i++) {
		if (v[i] == '\n' || v[i] == '\r')
			break;
		if ((v[i] >= '0' && v[i] <= '9') || v[i] == '.')
			v[k++] = v[i];
	}
	v[k] = 0;
}
static void cv_read_local(void)
{
	s_cv_local[0] = 0;
	FILE *f = fopen(CHEAT_VER, "rb");
	if (!f)
		return;
	const size_t n = fread(s_cv_local, 1, sizeof(s_cv_local) - 1, f);
	fclose(f);
	s_cv_local[n] = 0;
	cv_clean(s_cv_local, sizeof(s_cv_local));
}
static int cv_fetch(void)   // blocking; 1 when the published version is known
{
	char *buf = NULL;
	size_t len = 0;
	int ok = 0;
	if (rbx_http_fetch(RBX_CONTENT_URL "cheat.ver", &buf, &len, 15) && buf) {
		char v[16];
		snprintf(v, sizeof(v), "%s", buf);
		cv_clean(v, sizeof(v));
		if (v[0]) {
			memcpy(s_cv_remote, v, sizeof(v));
			ok = 1;
		}
	}
	free(buf);
	__sync_synchronize();
	s_cv_state = ok ? 2 : 3;
	return ok;
}
static int cv_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	cv_fetch();
	RBX_LOG("content: cheat.ver \"%s\" (state %d)", s_cv_remote, s_cv_state);
	sceKernelExitDeleteThread(0);
	return 0;
}
static void cv_check_start(void)   // once a run, when the Content page is first drawn
{
	if (s_cv_state)
		return;
	cv_read_local();
	s_cv_state = 1;
	const SceUID t = sceKernelCreateThread("rbx_cheatver", cv_thread, 0x10000100 + 30, 0x10000, 0,
		rbx_cpu3_mask_or(SCE_KERNEL_CPU_MASK_USER_1), NULL);
	if (t < 0 || sceKernelStartThread(t, 0, NULL) < 0)
		s_cv_state = 3;
}

static void content_get(int row)
{
	static const struct { const char *name, *file, *dest; } k_ct[] = {
		{ "Cheats", "cheat.zip", CHEAT_ZIP } };
	if (row < 0 || row >= (int)(sizeof(k_ct) / sizeof(k_ct[0])))
		return;
	const int cheat = !strcmp(k_ct[row].dest, CHEAT_ZIP);
	if (cheat) {
		cv_read_local();
		while (s_cv_state == 1)   // the page's check still running
			sceKernelDelayThread(20 * 1000);
		if (s_cv_state != 2)
			cv_fetch();
		SceIoStat st;
		if (s_cv_state == 2 && s_cv_local[0] && !strcmp(s_cv_local, s_cv_remote) && sceIoGetstat(CHEAT_ZIP, &st) >= 0) {
			snprintf(s_ct_msg, sizeof(s_ct_msg), T("Cheats are up to date (%s)"), s_cv_local);
			s_dirty = 1;
			return;
		}
	}
	ensure_canvases();
	focus_off();
	s_ct_name = k_ct[row].name;
	s_ct_under = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
	if (s_ct_under)
		memcpy(s_ct_under, ui_pixels(s_cv), (size_t)SCREEN_W * SCREEN_H * 4);
	char url[256];
	snprintf(url, sizeof(url), "%s%s", RBX_CONTENT_URL, k_ct[row].file);
	const char *err = rbx_content_download(url, k_ct[row].dest, content_progress);
	free(s_ct_under);
	s_ct_under = NULL;
	if (err)
		snprintf(s_ct_msg, sizeof(s_ct_msg), T("Download failed: %s"), T(err));
	else
		snprintf(s_ct_msg, sizeof(s_ct_msg), T("%s downloaded: %s"), T(k_ct[row].name), k_ct[row].dest);
	// cheats are read when a game starts: downloaded from a game's menu, the running game's are read now (only when it
	// had none, so cheats already switched on stay on)
	if (!err && cheat) {   // the version just installed (none known: the old file removed, shown as before)
		sceIoRemove(CHEAT_VER);
		if (s_cv_state == 2) {
			FILE *f = fopen(CHEAT_VER, "wb");
			if (f) {
				fprintf(f, "%s\n", s_cv_remote);
				fclose(f);
			}
		}
		cv_read_local();
	}
	if (!err && cheat && rbx_core_cheat_count() == 0) {
		const int n = rbx_core_cheats_load(RBX_DATA_DIR "cheats/");   // (not inside RBX_LOG: release drops it)
		RBX_LOG("core: cheats %d after download", n);
		(void)n;
	}
	s_drawn_h = 0;
	s_dirty = 1;
}

#ifdef RBX_ENABLE_LOG
// test (log builds): RBX_DATA_DIR "cheattest" runs the Cheats download twice at start and logs each result
void rbx_menu_cheat_test(void)
{
	SceIoStat st;
	if (sceIoGetstat(RBX_DATA_DIR "cheattest", &st) < 0)
		return;
	sceIoRemove(RBX_DATA_DIR "cheattest");
	for (int i = 0; i < 2; i++) {
		s_ct_msg[0] = 0;
		content_get(CT_CHEAT);
		const int have = sceIoGetstat(CHEAT_ZIP, &st) >= 0;
		RBX_LOG("cheattest %d: local \"%s\" remote \"%s\" state %d zip %lld: %s", i, s_cv_local, s_cv_remote, s_cv_state,
			have ? (long long)st.st_size : -1LL, s_ct_msg);
	}
}
#endif

// (declared here for the screens below: a full-screen page closed over the game list puts the dimmed list back whole,
// the menu then draws only round its window; user 12-07: the store left the screen bare round the menu)
static const uint32_t *s_under;
static void under_back(UiCanvas *c)
{
	if (s_under)
		ui_blit(c, s_under);
	else
		ui_clear(c);
}

#include "frontend/folderbrowse.inc"
#include "frontend/themestore.inc"

// Draw the menu panel to the canvas (caller uploads). overlay = over the game list (the dimmed list kept in s_under)
static int s_paint_x0, s_paint_y0, s_paint_x1, s_paint_y1;
// s_under (above): game list options: the dimmed list under the window (NULL: just drawn in full)
static int menu_anim(void) { return s_mscr != s_mtgt || (s_pop && (s_pop_pos != s_pop_tgt || s_pop_vel != 0.0f)); } // (the menu or its dropdown still moving: draw again)

// A footer help longer than its line scrolls: 1 s, then 60 px/s to its end, 1 s, from the start. Between paints of the
// menu only its band is drawn again: the band as the paint left it before the text (kept here), the text moved over it
// (painting and uploading the whole menu each frame took ~19 ms on the device)
#define HELP_BAND_H 40
static uint32_t s_help_bg[SCREEN_W * HELP_BAND_H];
static int s_help_bx, s_help_by, s_help_bw, s_help_tw, s_help_off = -1;
static uint32_t s_help_col;
static const char *s_help_text;
static int help_off(int w, int avail)
{
	const int over = w - avail, hold = 1000, travel = over * 1000 / 60, ms = (int)((rbx_time_us() - s_help_t0) / 1000);
	const int tm = ms % (hold + travel + hold);
	return tm < hold ? 0 : tm < hold + travel ? (tm - hold) * 60 / 1000 : over;
}
static void help_band(UiCanvas *c, int keep)
{
	uint32_t *px = ui_pixels(c);
	const int cw = SCREEN_W;
	for (int y = 0; y < HELP_BAND_H; y++) {
		uint32_t *row = px + (size_t)(s_help_by + y) * cw + s_help_bx;
		if (keep)
			memcpy(s_help_bg + y * s_help_bw, row, (size_t)s_help_bw * 4);
		else
			memcpy(row, s_help_bg + y * s_help_bw, (size_t)s_help_bw * 4);
	}
	if (!keep)
		ui_touch_rect(c, s_help_bx, s_help_by, s_help_bw, HELP_BAND_H);
}
static void help_draw(UiCanvas *c, int off)
{
	ui_text_clip(c, s_help_bx - off, s_help_by + HELP_BAND_H - 16, s_help_col, 0.8f, s_help_text, s_help_bx, s_help_bx + s_help_bw);
	s_help_off = off;
}
// a category's small picture, centred on (cx, cy)
// a ring from r0 to r1, its edges smoothed (the hole left as it is: no colour put over it, so it works on the glass)
static void ring(UiCanvas *c, float cx, float cy, float r0, float r1, uint32_t col)
{
	const unsigned a = col >> 24;
	for (int y = (int)floorf(cy - r1 - 1); y <= (int)ceilf(cy + r1 + 1); y++)
		for (int x = (int)floorf(cx - r1 - 1); x <= (int)ceilf(cx + r1 + 1); x++) {
			const float dx = x + 0.5f - cx, dy = y + 0.5f - cy, d = sqrtf(dx * dx + dy * dy);
			float k = (r1 - d + 0.5f), h = (d - r0 + 0.5f);
			k = k < 0 ? 0 : k > 1 ? 1 : k;
			h = h < 0 ? 0 : h > 1 ? 1 : h;
			const unsigned cov = (unsigned)(k * h * 255.0f);
			if (cov)
				ui_rect(c, x, y, 1, 1, (col & 0x00FFFFFFu) | ((a * cov / 255) << 24));
		}
}
static void cat_icon(UiCanvas *c, int cat, float cx, float cy, uint32_t col, uint32_t bg)
{
	(void)bg;
	switch (cat) {
	case CAT_QUICK:   // (play; the list: a power sign)
		if (s_list_mode) {
			for (int a = 0; a < 10; a++) {   // (an open ring, its gap at the top)
				const float t0 = 0.95f + a * 0.4f, t1 = t0 + 0.4f;
				ui_line(c, cx + 7 * sinf(t0), cy - 7 * cosf(t0), cx + 7 * sinf(t1), cy - 7 * cosf(t1), 2.2f, col);
			}
			ui_line(c, cx, cy - 9, cx, cy - 1, 2.4f, col);
			break;
		}
		ui_line(c, cx - 4, cy - 7, cx - 4, cy + 7, 2.4f, col);
		ui_line(c, cx - 4, cy - 7, cx + 7, cy, 2.4f, col);
		ui_line(c, cx - 4, cy + 7, cx + 7, cy, 2.4f, col);
		break;
	case CAT_STATES:   // (a memory card)
		rrect_outline(c, (int)cx - 7, (int)cy - 8, 14, 16, 2, 2, col);
		ui_rect(c, (int)cx - 3, (int)cy - 8, 6, 5, col);
		break;
	case CAT_DISPLAY:   // (a screen on its stand)
		rrect_outline(c, (int)cx - 9, (int)cy - 7, 18, 12, 2, 2, col);
		ui_rect(c, (int)cx - 4, (int)cy + 7, 8, 2, col);
		break;
	case CAT_SOUND:   // (a speaker and a wave)
		ui_rect(c, (int)cx - 8, (int)cy - 3, 4, 6, col);
		ui_line(c, cx - 4, cy - 3, cx + 1, cy - 7, 2.0f, col);
		ui_line(c, cx - 4, cy + 3, cx + 1, cy + 7, 2.0f, col);
		ui_line(c, cx + 1, cy - 7, cx + 1, cy + 7, 2.0f, col);
		ui_line(c, cx + 5, cy - 4, cx + 7, cy, 2.0f, col);
		ui_line(c, cx + 7, cy, cx + 5, cy + 4, 2.0f, col);
		break;
	case CAT_CONTROLS:   // (a pad)
		rrect_outline(c, (int)cx - 10, (int)cy - 6, 20, 12, 5, 2, col);
		ui_rect(c, (int)cx - 7, (int)cy - 1, 6, 2, col);
		ui_rect(c, (int)cx - 5, (int)cy - 3, 2, 6, col);
		ui_circle(c, cx + 5, cy - 1, 1.6f, col);
		ui_circle(c, cx + 3, cy + 2, 1.6f, col);
		break;
	case CAT_MACROS:   // (a bolt: keys in a row)
		ui_line(c, cx + 3, cy - 8, cx - 4, cy + 1, 2.4f, col);
		ui_line(c, cx - 4, cy + 1, cx + 4, cy - 1, 2.4f, col);
		ui_line(c, cx + 4, cy - 1, cx - 3, cy + 8, 2.4f, col);
		break;
	case CAT_DIPS:   // (switches)
		for (int k = 0; k < 3; k++) {
			rrect_outline(c, (int)cx - 9 + k * 7, (int)cy - 7, 5, 14, 1, 1, col);
			ui_rect(c, (int)cx - 8 + k * 7, (int)cy + (k == 1 ? -6 : 1), 3, 5, col);
		}
		break;
	case CAT_CHEATS:
		star(c, cx, cy, 9.0f, col);
		break;
	case CAT_SETTINGS:   // (a gear)
		for (int k = 0; k < 8; k++) {
			const float a = (float)k * 0.7854f;
			ui_line(c, cx + cosf(a) * 5.0f, cy + sinf(a) * 5.0f, cx + cosf(a) * 9.0f, cy + sinf(a) * 9.0f, 2.6f, col);
		}
		ring(c, cx, cy, 2.6f, 6.5f, col);
		break;
	case CAT_CONTENT:   // (down into a tray)
		ui_line(c, cx, cy - 8, cx, cy + 3, 2.4f, col);
		ui_line(c, cx - 4, cy - 1, cx, cy + 3, 2.4f, col);
		ui_line(c, cx + 4, cy - 1, cx, cy + 3, 2.4f, col);
		ui_rect(c, (int)cx - 8, (int)cy + 6, 16, 2, col);
		break;
	default:   // (About: an i in a ring)
		ring(c, cx, cy, 7.0f, 9.0f, col);
		ui_rect(c, (int)cx - 1, (int)cy - 1, 2, 6, col);
		ui_rect(c, (int)cx - 1, (int)cy - 5, 2, 2, col);
		break;
	}
}
// the side bar: the brand, then the categories; the page's own category marked (a bar while the side bar has the focus)
// the side bar's category row i (its background first when drawn over a kept one)
static void side_row(UiCanvas *c, int x, int by, int cat, int on, int clear)
{
	const uint32_t fill = glass_col();
	uint32_t col = on ? COL_TEXT : COL_ITEM, bg = fill;
	if (clear)
		ui_set_rect(c, x + 8, by, SIDE_W - 10, SIDE_LH + 2, fill);   // (the glass again: set, not blended)
	if (on && s_side) {
		sel_bar(c, x + 10, by + 2, SIDE_W - 22, SIDE_LH - 4);
		col = COL_TEXT;
		bg = theme()->pill;
	} else if (on) {   // (the page's category: a faint pill and its mark)
		rrect(c, x + 10, by + 2, SIDE_W - 22, SIDE_LH - 4, 8, theme()->pill_dim);
		rrect(c, x + 16, by + 11, 3, SIDE_LH - 22, 1, COL_SEL);
		bg = theme()->pill_dim;
	}
	cat_icon(c, cat, (float)(x + 34), (float)(by + SIDE_LH / 2), on ? COL_SEL : COL_DIM, bg);
	char nb[64];
	ui_text(c, x + 54, by + SIDE_LH / 2 + 7, col, 1.0f, fit_text(CAT_NAME(cat), 1.0f, SIDE_W - 54 - 14, nb, sizeof(nb)));
}
// the side bar with no category marked (cur -1) or with its page's
static void side_draw(UiCanvas *c, int x, int y, int h, int cur)
{
	ui_rect(c, x + SIDE_W - 1, y + 22, 1, h - 44, theme()->line);   // (on the window's glass: a hairline to the page)
	int k[CAT_COUNT];
	const int n = cat_list(k);
	for (int i = 0; i < n; i++)
		side_row(c, x, y + 16 + i * SIDE_LH, k[i], k[i] == cur, 0);
}
// the side bar (its names and icons ~5 ms). keep: the canvas still has it as last shown (only its marked row drawn
// again when that changed); else copied from its unmarked picture (drawn and kept when there is none for it), its row
// drawn over that
static int s_side_kept;   // the last paint left the side bar in the canvas (no window over it)
static void side_paint(UiCanvas *c, int x, int y, int h, int keep)
{
	enum { SW = SIDE_W + 8, R = WIN_R + 1, NK = 20 };
	static uint32_t *plain;
	static uint32_t kplain[NK];
	static int shown_cur = -1, shown_side = -1;
	uint32_t k[NK] = { 0 };
	int cats[CAT_COUNT];
	const int n = cat_list(cats), cur = page_cat(s_page);
	s_side_y0 = y + 16;   // (for the touch)
	s_side_n = n;
	for (int i = 0; i < n; i++)
		s_side_cat[i] = cats[i];
	k[0] = (uint32_t)x | (uint32_t)y << 12 | (uint32_t)h << 20;
	k[1] = (uint32_t)n;
	for (int i = 0; i < n && i < 12; i++)
		k[2 + i / 4] |= (uint32_t)cats[i] << (i % 4 * 8);
	k[6] = glass_col(); k[7] = COL_TEXT; k[8] = COL_ITEM; k[9] = COL_SEL; k[10] = COL_DIM; k[11] = COL_PANEL; k[12] = COL_EDGE;
	k[13] = (uint32_t)(uintptr_t)T("Quick menu");   // (the language: its strings)
	snprintf((char *)&k[14], 16, "%s", g_settings.language);
	if (!plain)
		plain = (uint32_t *)malloc((size_t)SW * SCREEN_H * 4);
	if (!plain || h > SCREEN_H || x < 0 || y < 0 || x + SW > ui_canvas_w(c) || y + h > ui_canvas_h(c)) {
		side_draw(c, x, y, h, cur);
		shown_cur = -1;
		return;
	}
	const int same = memcmp(k, kplain, sizeof(k)) == 0;
	if (keep && same && shown_cur >= 0) {
		if (cur != shown_cur || s_side != shown_side)
			for (int i = 0; i < n; i++)
				if (cats[i] == shown_cur || cats[i] == cur)
					side_row(c, x, y + 16 + i * SIDE_LH, cats[i], cats[i] == cur, 1);
		shown_cur = cur;
		shown_side = s_side;
		return;
	}
	uint32_t *px = ui_pixels(c);
	const int cw = ui_canvas_w(c);
	if (!same) {
		side_draw(c, x, y, h, -1);
		for (int yy = 0; yy < h; yy++)
			memcpy(plain + (size_t)yy * SW, px + (size_t)(y + yy) * cw + x, SW * 4);
		memcpy(kplain, k, sizeof(k));
	} else {   // (the window's rounded corners as just drawn, the rest copied)
		for (int yy = 0; yy < h; yy++) {
			const int e = yy < R || yy >= h - R ? R : 0;
			memcpy(px + (size_t)(y + yy) * cw + x + e, plain + (size_t)yy * SW + e, (size_t)(SW - 2 * e) * 4);
		}
	}
	for (int i = 0; i < n; i++)
		if (cats[i] == cur)
			side_row(c, x, y + 16 + i * SIDE_LH, cur, 1, 1);
	shown_cur = cur;
	shown_side = s_side;
}
static void tedit_paint(UiCanvas *c);
#ifdef RBX_ENABLE_LOG
static uint64_t s_mp[8];   // (log builds: menu_paint's parts)
#define MP(i) (s_mp[i] = rbx_time_us())
#else
#define MP(i) ((void)0)
#endif
static void menu_paint(UiCanvas *c, int overlay)
{
	MP(0);
	if (s_page == PAGE_TEDIT) {
		s_side_kept = 0;
		tedit_paint(c);
		return;
	}
	const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
	const char *ok_name = o_ok ? G_CIR : G_CRO, *back_name = o_ok ? G_CRO : G_CIR;
	char foot_buf[128];
	const int n = page_items();
		if (s_mdrag)
			s_mscr = s_mtgt; // (the rows follow the finger)
	// group gaps on the main page (rows y move down by the gaps above them)
	int gap_at[M_COUNT + 1] = { 0 };
	if (s_page == PAGE_MAIN && !s_list_mode)
		for (int i = 1; i <= n && i <= M_COUNT; i++) {
			const int k = i < n ? main_kind(i) : -1;
			gap_at[i] = gap_at[i - 1] + ((k == M_GAME_SAVE || k == M_GAME_DEL || k == M_SELECT_GAME) ? GROUP_GAP : 0);
		}
	// rows need not fit. The row area is at most the screen minus a margin; taller pages scroll smoothly (the selected
	// row kept a row away from the edges), fading at a cut edge, with a scroll bar
	const int lh = s_page == PAGE_ABOUT ? ABOUT_LH : LINE_H;
	const int gmax = s_page == PAGE_MAIN && !s_list_mode && n > 0 ? gap_at[n - 1] : 0;
	// (the panel a fixed size: the side bar's categories left of the page's rows)
	const int content = n * lh + gmax, maxv = SCREEN_H - MENU_Y - TITLE_H - FOOT_H;
	const int view = maxv;
	const int h = TITLE_H + view + FOOT_H;
	const int px = MENU_X + SIDE_W, py = MENU_Y;
	{
		static int last_page = -1, last_n = -1;
		const float maxs = (float)(content - view);
		const int sy = s_sel * lh + (s_page == PAGE_MAIN && !s_list_mode && s_sel < n ? gap_at[s_sel] : 0);
		if (s_page == PAGE_ABOUT) {   // (no cursor: the keys and the finger move it; from its top when it opens)
			if (last_page != PAGE_ABOUT)
				s_mtgt = 0;
		}
		else if (!s_mdrag) {
			if (sy - lh < s_mtgt)
				s_mtgt = (float)(sy - lh);
			if (sy + 2 * lh > s_mtgt + view)
				s_mtgt = (float)(sy + 2 * lh - view);
		}
		if (s_mtgt > maxs) s_mtgt = maxs;
		if (s_mtgt < 0) s_mtgt = 0;
		if (s_page != last_page || n != last_n)
			s_mscr = s_mtgt; // another page: no animation
		last_page = s_page;
		last_n = n;
		if (s_mdrag)
			s_mscr = s_mtgt;   // (the rows follow the finger)
		s_mscr += (s_mtgt - s_mscr) * 0.3f;
		if (fabsf(s_mtgt - s_mscr) < 0.5f)
			s_mscr = s_mtgt;
	}
	const int q0 = s_paint_x0, q1 = s_paint_y0, q2 = s_paint_x1, q3 = s_paint_y1; // what the last paint covered
	// the side bar and the window's left part left as they are (not drawn nor sent again: ~10 ms) when the last paint
	// was the same window with nothing over it. KX: the first column drawn then (the side bar's rounded right edge
	// is 8 px into the page)
	const int keep = !overlay && s_drawn_h == h && s_side_kept && q0 == 0 && q1 == 0 && q2 == SCREEN_W && q3 == SCREEN_H;
	const int KX = MENU_X + SIDE_W + 8;
	s_paint_x0 = 0; // area this paint covers (the whole screen; the choice window is inside it)
	s_paint_y0 = 0;
	s_paint_x1 = SCREEN_W;
	s_paint_y1 = SCREEN_H;
	if (overlay) { // over the game list: it is already dimmed there
		s_drawn_h = 0;
		if (s_under) {
			// the last paint's area outside this window, from the kept list (the opaque window covers its inside;
			// its rounded corners come back too)
			const int ix0 = MENU_X + 8, iy0 = py + 8, ix1 = px + PANEL_W - 8, iy1 = py + h - 8;
			if (q1 < iy0) ui_blit_rect(c, s_under, q0, q1, q2 - q0, iy0 - q1);
			if (q3 > iy1) ui_blit_rect(c, s_under, q0, iy1, q2 - q0, q3 - iy1);
			const int m0 = q1 > iy0 ? q1 : iy0, m1 = q3 < iy1 ? q3 : iy1;
			if (m1 > m0) {
				if (q0 < ix0) ui_blit_rect(c, s_under, q0, m0, ix0 - q0, m1 - m0);
				if (q2 > ix1) ui_blit_rect(c, s_under, ix1, m0, q2 - ix1, m1 - m0);
			}
		}
	} else
		s_drawn_h = h;   // (the glass below is set over the whole screen: nothing to clear first)
	MP(1);
	s_win_solid = overlay;
	if (keep) {   // (the header and the side bar kept: the page's glass alone)
		ui_clip_x(c, KX, SCREEN_W);
		glass_box(c, MENU_X, py, SIDE_W + PANEL_W, h);
		ui_clip_x(c, 0, SCREEN_W);
	} else {
		glass_box(c, 0, 0, SCREEN_W, SCREEN_H);
		header_draw(c);
	}
	MP(6);
	side_paint(c, MENU_X, py, h, keep);
	MP(2);

	const char *title = "OPTIONS";
	if (top_page())
		snprintf(foot_buf, sizeof(foot_buf), T("Up/Down: select   %s: change   Left: categories   %s: back"), ok_name, back_name);
	else
		snprintf(foot_buf, sizeof(foot_buf), T("Up/Down: select   Left/Right/%s: change   %s: back"), ok_name, back_name);
	const char *foot = foot_buf;
	switch (s_page) {
	case PAGE_DISPLAY:
		title = "DISPLAY";
		if (s_list_mode)
			foot = "These settings apply to every game";
		break;
	case PAGE_TURBO:
		title = s_kp ? "2P TURBO" : "1P TURBO";
		foot = "Hold the turbo key: the turbo button repeats";
		break;
	case PAGE_STICK:
		title = s_kp ? "2P ANALOG STICKS" : "1P ANALOG STICKS";
		foot = "Each stick is set on its own";
		break;
	case PAGE_AIM:
		title = aim_title();
		break;
	case PAGE_TOUCH:
		title = "TOUCH CONTROLS";
		foot = s_reset_armed ? "Press again to clear every touch button" : "Touch buttons on the screen press the keys you give them";
		break;
	case PAGE_PORT: {
		// connected controllers
		int m = snprintf(foot_buf, sizeof(foot_buf), T("Connected: %s"), re_pad_port_name(0));
		for (int i = 1; i < RE_PAD_PORTS && m < (int)sizeof(foot_buf); i++)
			if (re_pad_connected(i))
				m += snprintf(foot_buf + m, sizeof(foot_buf) - m, ", %s (%d)", re_pad_port_name(i), i);
		{ // with the device whose controls these are
			static char tb[48];
			snprintf(tb, sizeof(tb), T("%dP CONTROLLER  (%s)"), s_kp + 1, port_none() ? T("no device") :
				re_pad_profile_name(re_pad_player_profile(s_kp)));
			title = tb;
		}
		foot = foot_buf;
		break;
	}
	case PAGE_CONTROLS:
		// (in a game: the buttons, stick, turbo, combo keys and touch buttons set here are that game's, issue #25)
		title = s_list_mode ? "CONTROLS" : "CONTROLS (THIS GAME)";
		foot = s_list_mode ? "Each player: its device, buttons, stick, turbo, combo keys   (global settings)"
			: "Buttons, stick, turbo and combo keys set here are kept for this game only";
		break;
	case PAGE_GENERAL:
		title = "GENERAL KEY MAPPING";
		foot = gen_rows() > 1 ? "The cabinet's switches and controls: a key, or two together, of any controller   (every game)"
			: "This game has no general inputs";
		break;
	case PAGE_CMDS:
		title = "MACRO INPUT";
		foot = "A macro key plays its macro: set the keys in 1P / 2P Controller > Macro keys";
		break;
	case PAGE_CMDEDIT:
		title = "MACRO";
		break;
	case PAGE_CMDSTEPS:
		title = "MACRO STEPS";
		break;
	case PAGE_CMDKEYS:
		title = s_kp ? "2P MACRO KEYS" : "1P MACRO KEYS";
		snprintf(foot_buf, sizeof(foot_buf), "A key plays a macro   Left/Right: change   %s: list   " G_SQU ": none", ok_name);
		break;
	case PAGE_COMBO:
		title = s_kp ? "2P COMBO KEYS" : "1P COMBO KEYS";
		snprintf(foot_buf, sizeof(foot_buf), "A key presses several keys together   Left/Right: change   %s: list   " G_SQU ": none",
			ok_name);
		break;
	case PAGE_DIPS:
		title = "DIP SWITCHES";
		foot = "Some settings take effect after Reset game";
		break;
	case PAGE_CHEATS:
		title = "CHEATS";
		foot = rbx_core_has_cheats() ? "Start stage applies when a new game starts" : "Cheat files: cheats/<set>.xml";
		break;
	case PAGE_SETTINGS:
		title = "SETTINGS";
		break;
	case PAGE_FOLDERS:
		title = "FOLDERS";
		break;
	case PAGE_THEME:
		title = "THEME";
		break;
	case PAGE_FOLDER_LIST: {
		static const char *const t[RBX_FOLDER_KINDS] = { "ROM FOLDERS", "SNAP FOLDERS", "MARQUEE FOLDERS", "BOX ART FOLDERS", "ARTWORK FOLDERS" };
		title = t[s_fd_kind];
		break;
	}
	case PAGE_BIOS:
		title = "BIOS";
		break;
	case PAGE_HOTKEYS:
		title = "SHORTCUT KEYS";
		foot = s_hk_bind ? "Press one key, or two together   (5 s: cancel)" : "The keys work in every game";
		break;
	case PAGE_CONTENT:
		title = "CONTENT DOWNLOAD";
		break;
	case PAGE_SOUND:
		title = "SOUND";
		break;
	case PAGE_STATES:
		title = "SAVE / LOAD STATE";
		{
			char ks[48], kl[48];
			hk_text(g_settings.hotkey[RBX_HK_SAVE], ks, sizeof(ks));
			hk_text(g_settings.hotkey[RBX_HK_LOAD], kl, sizeof(kl));
			snprintf(foot_buf, sizeof(foot_buf), T("Quick save: %s   Quick load: %s"), ks, kl);
			foot = foot_buf;
		}
		break;
	case PAGE_ABOUT:
		title = "ABOUT";
		snprintf(foot_buf, sizeof(foot_buf), T("Up/Down: scroll (%d/%d)   %s: back"), (int)(s_mscr / ABOUT_LH + 0.5f) + 1,
			ABOUT_LINES > ABOUT_VISIBLE ? ABOUT_LINES - ABOUT_VISIBLE + 1 : 1, back_name);
		break;
	default:
		if (!s_list_mode && rbx_settings_has_game())
			foot = "This game uses its own settings (Delete game settings to undo)";
		else if (!s_list_mode && rbx_settings_has_board())
			foot = "This board's games use its settings (Delete board settings to undo)";
		break;
	}
	if (s_side) {
		snprintf(foot_buf, sizeof(foot_buf), T("Up/Down: category   Right/%s: open   %s: close"), ok_name, back_name);
		foot = foot_buf;
	} else if (s_bind && s_page == PAGE_GENERAL) {
		snprintf(foot_buf, sizeof(foot_buf), T("Press a key, or two together, for %s   (D-pad or 5 s: cancel)"),
			gen_of(s_sel) >= 0 ? T(rbx_general_name(gen_of(s_sel))) : "");
		foot = foot_buf;
	} else if (s_bind) {
		int act;
		const int k = row_kind(s_sel, &act);
		snprintf(foot_buf, sizeof(foot_buf), T("%sPress the button for %s   (D-pad or 5 s: cancel)"),
			s_bind_all ? "Set all controls: " : "", row_key_name(k, act));
		foot = foot_buf;
	} else if (s_page == PAGE_PORT || s_page == PAGE_TURBO) {
		int act, ck, cf;
		if (row_key(row_kind(s_sel, &act), act, &ck, &cf)) {
			snprintf(foot_buf, sizeof(foot_buf), "%s: press a button to set it   " G_SQU ": none   Left/Right: change%s", ok_name,
				s_page == PAGE_PORT ? "   " G_TRI ": one more" : "");
			foot = foot_buf;
		}
	}
	{
		// title: cut with "..." when it overflows the panel (long game titles)
		char tbuf[128];
		snprintf(tbuf, sizeof(tbuf), "%s", s_page == PAGE_MAIN && !s_list_mode ? T("Quick menu") : title);
		int len = (int)strlen(tbuf);
		while (len > 4 && ui_text_width(1.1f, tbuf) > PANEL_W - 48) {
			len--;
			memcpy(tbuf + len - 3, "...", 4);
		}
		ui_text(c, px + 24, py + 36, COL_TEXT, 1.1f, tbuf);
		rrect(c, px + 24, py + 44, 28, 3, 1, COL_SEL);   // (an accent under the title's start)
		ui_rect(c, px + 60, py + 45, PANEL_W - 84, 1, theme()->line);
		ui_rect(c, px + 24, py + h - FOOT_H + 4, PANEL_W - 48, 1, theme()->line);   // (above the footer)
	}

	const int ra = py + TITLE_H, rb = ra + view, scr = (int)floorf(s_mscr + 0.5f);
	s_mt_px = px;
	s_mt_py = py;
	s_mt_h = h;
	s_mt_ra = ra;
	s_mt_rb = rb;
	s_mt_lh = lh;
	s_mt_n = n;
	s_mt_nc = 0;
	for (int i = 0; i < n && i < MT_ROWS; i++)
		s_mt_ty[i] = ra + i * lh + (s_page == PAGE_MAIN && !s_list_mode ? gap_at[i] : 0) - scr + lh / 2 + 7;
	s_mt_px = px;
	s_mt_py = py;
	s_mt_h = h;
	s_mt_ra = ra;
	s_mt_rb = rb;
	s_mt_lh = lh;
	s_mt_n = n;
	s_mt_nc = 0;
	for (int i = 0; i < n && i < MT_ROWS; i++)
		s_mt_ty[i] = ra + i * lh + (s_page == PAGE_MAIN && !s_list_mode ? gap_at[i] : 0) - scr + lh / 2 + 7;
	MP(3);
	ui_clip_y(c, ra, rb);
	s_focus_cy0 = ra;
	s_focus_cy1 = rb;
	const int sel_keep = s_sel;
	if (s_side)
		s_sel = -1;   // (the side bar has the focus: no row marked)
	for (int i = 0; i < n; i++) {
		const int g = s_page == PAGE_MAIN && !s_list_mode ? gap_at[i] : 0;
		const int ty = ra + i * lh + g - scr + lh / 2 + 7;
		if (ty + lh < ra || ty - lh > rb)
			continue;
		switch (s_page) {
		case PAGE_MAIN: {
			static const char *const names[M_COUNT] = { "Resume game", "Reset game", "Save / Load state  >", "Display  >",
				"Controls  >", "DIP switches  >", "Cheats  >", "Save game settings", "Delete game settings", "Save board settings",
				"Delete board settings", "About  >",
				"Select game", "Exit", "Back", "Refresh ROM list", "Group games by", "Settings  >", "Content Download  >", "Sound  >", "Sort games", "Clones", "Take screenshot" };
			const int k = main_kind(i);
			const char *name = k == M_EXIT && s_list_mode ? "Close the app" : names[k];
			char rbuf[64];
			if (k == M_RESET && s_reset_armed) {
				snprintf(rbuf, sizeof(rbuf), T("Reset game - press %s again"), o_ok ? "Circle" : "Cross");
				name = rbuf;
			}
			if (k == M_CHEATS && !any_cheats())
				name = rbx_core_cheat_unsupported() ? "Cheats (not supported)" : "Cheats (none for this game)";
			if (k == M_DIPS && !dips_open())
				name = "DIP switches (none)";
			item(c, px, ty, i, s_sel, name, k == M_GROUP ? s_group_name[g_settings.list_group] : k == M_SORT ? s_sort_name[g_settings.list_sort]
				: k == M_CLONES ? s_clones_name[g_settings.list_clones] : NULL);
			break;
		}
		case PAGE_DISPLAY: {
			static const char *const names[D_NEON] = { "Show FPS", "Frame buffer", "Frame skip", "Screen", "Rotate", "Monitor", "Crop", "Filter",
				"Scanlines", "Scanline strength", "Border (4:3 / 2x)", "Border color", "Artwork opacity", "Menu colors", "Layout" };
			const int d = disp_kind(i);
			static char nn[48];
			if (d == D_NEONGAP)
				snprintf(nn, sizeof(nn), "List neon: Gap");
			else if (d >= D_NEON && d < D_BACK)
				snprintf(nn, sizeof(nn), T("List neon: %s"), rbx_neon_params[d - D_NEON].name);
			const char *v = NULL, *name = d < D_NEON ? names[d] : d == D_BACK ? "Back" : nn;
			static char nv[16];
			if (d == D_NEONGAP) {
				snprintf(nv, sizeof(nv), T("%d px"), g_settings.neon_list_gap);
				v = nv;
			} else if (d >= D_NEON && d < D_BACK) {
				rbx_neon_value_text(d - D_NEON, g_settings.neon_list[d - D_NEON], nv, sizeof(nv));
				v = nv;
			}
			switch (d) {
			case D_FPS: v = g_settings.show_fps ? VAL_ON : VAL_OFF; break;
			case D_ASPECT: v = aspect[aspect_pos(g_settings.aspect)]; break;
			case D_ROTATE: v = rotate[g_settings.rotate]; break;
			case D_MONITOR: v = monitor_name(g_settings.screen_sel); break;
			case D_CROP: v = crop_name(g_settings.crop); break;
			case D_FRAMEBUF: v = framebuf_text(); break;
			case D_FRAMESKIP: v = frameskip[g_settings.frame_skip]; break;
			case D_FILTER: v = filter[g_settings.filter]; break;
			case D_SCAN: v = scan[g_settings.scan_type]; break;
			case D_SCAN_STR: v = scan_str[g_settings.scan_strength]; break;
			case D_BORDER: v = border[g_settings.border]; break;
			case D_BORDER_COL: v = border_col[g_settings.border_color]; break;
			case D_ART_OP: v = art_op_name(g_settings.art_opacity); break;
			case D_THEME: v = s_theme_name[g_settings.theme]; break;
			case D_LAYOUT: {
				const char *lv[RBX_LT_MAX];
				int cur;
				lt_names(lv, &cur);
				v = lv[cur];
				break;
			}
			}
			item(c, px, ty, i, s_sel, name, v);
			break;
		}
		case PAGE_GENERAL: {
			const int g = gen_of(i), gs = gen_slot(i);
			const char *name = g < 0 ? NULL : gs ? "    +" : rbx_general_name(g);
			if (g < 0)
				item(c, px, ty, i, s_sel, "Back", NULL);
			else if (s_bind && i == s_sel) {
				const rbx_gen_key held = { s_gb_prof, s_gb_keys };
				if (s_gb_keys)
					item_gen_key(c, px, ty, i, s_sel, name, &held);
				else
					item(c, px, ty, i, s_sel, name, "Press a key...");
			} else {
				item_gen_key(c, px, ty, i, s_sel, name, &g_settings.gen[g][gs]);
				if (gs || gen_extras(g) + 1 < RBX_GEN_KEYS)   // (Add one more key, or Delete this one)
					row_button(c, px, ty, i == s_sel, gs != 0);
			}
			break;
		}
		case PAGE_CONTROLS:
		case PAGE_TURBO:
		case PAGE_STICK:
		case PAGE_TOUCH:
		case PAGE_AIM:
		case PAGE_PORT: {
			int act, rk, rf;
			const int k = row_kind(i, &act);
			const int is_key = row_key(k, act, &rk, &rf);
			const int clash = is_key && key_clash(rk, rf) != NULL;
			if (is_key && s_bind && i == s_sel)
				item(c, px, ty, i, s_sel, k == CK_ACT2 ? "    +" : row_key_name(k, act), "Press a button...");
			else if (k == CK_ACT) {
				item_key_w(c, px, ty, i, s_sel, act_name(act), prt()->keymap[act], clash);
				if (act_extras(act) < RBX_KEY_EXTRA)
					row_button(c, px, ty, i == s_sel, 0);
			} else if (k == CK_ACT2) {
				item_key_w(c, px, ty, i, s_sel, "    +", prt()->keyx[ACT2_ACT(act)][ACT2_X(act)], clash);
				row_button(c, px, ty, i == s_sel, 1);
			}
			else if (k == CK_PORT1 || k == CK_PORT2) {
				char pbuf[48], lbuf[24];
				snprintf(lbuf, sizeof(lbuf), T("%dP Controller  >"), k == CK_PORT2 ? 2 : 1);
				item(c, px, ty, i, s_sel, lbuf, re_pad_player_text(k == CK_PORT2, pbuf, sizeof(pbuf)));
				if (k == CK_PORT1 ? !p2_shown() : p2_deletable())   // (Add a 2P, or Delete the added one)
					row_button(c, px, ty, i == s_sel, k == CK_PORT2);
			} else if (k == CK_ENGINE)
				item(c, px, ty, i, s_sel, "Input engine", re_pad_engine_text(g_settings.input_engine));
			else if (k == CK_GENERAL)
				item(c, px, ty, i, s_sel, "General Key Mapping  >", NULL);
			else if (k == CK_DEVICE) {
				char pbuf[48];
				item(c, px, ty, i, s_sel, "Device", re_pad_player_text(s_kp, pbuf, sizeof(pbuf)));
			} else if (k == CK_BIND_ALL)
				item(c, px, ty, i, s_sel, "Set all controls", NULL);
			else if (k == CK_RESET_PORT)
				item(c, px, ty, i, s_sel, "Reset to default controls", NULL);
			else if (k == CK_TURBO_KEY)
				item_key_w(c, px, ty, i, s_sel, "Turbo key", prt()->turbo_key, clash);
			else if (k == CK_TURBO)
				item(c, px, ty, i, s_sel, "Turbo  >", NULL);
			else if (k == CK_TOUCH)
				item(c, px, ty, i, s_sel, "Touch controls  >", NULL);
			else if (k == CK_AIM) {
				char ab[48];
				snprintf(ab, sizeof(ab), "%s  >", T(aim_name()));
				item(c, px, ty, i, s_sel, ab, NULL);
			} else if (k == CK_G_TOUCH)
				item(c, px, ty, i, s_sel, "Touch gun", aimc()->touch_gun ? VAL_ON : VAL_OFF);
			else if (k == CK_G_FIRE)
				item_key_w(c, px, ty, i, s_sel, "Gun trigger", aimc()->gun_fire, clash);
			else if (k == CK_G_RELOAD)
				item_key_w(c, px, ty, i, s_sel, "Reload", aimc()->gun_reload, clash);
			else if (k == CK_G_STICK || k == CK_W_STICK || k == CK_L_STICK) {
				const int v = k == CK_G_STICK ? aimc()->aim_stick : k == CK_W_STICK ? aimc()->wheel_stick :
					aimc()->lever_stick;
				item(c, px, ty, i, s_sel, k == CK_G_STICK ? "Aim stick" : k == CK_W_STICK ? "Wheel stick" : "Lever stick",
					v == RBX_AIM_RIGHT ? "Right stick" : "Left stick");
			} else if (k == CK_G_MODE)
				item(c, px, ty, i, s_sel, "Aim mode", aimc()->aim_mode == RBX_AIM_MOVE ? "Move" : "Position");
			else if (k == CK_G_SENS) {
				char sb[8];
				snprintf(sb, sizeof(sb), "%d", aimc()->gun_sens);
				item(c, px, ty, i, s_sel, "Gun sensitivity", sb);
			} else if (k == CK_G_CROSS)
				item(c, px, ty, i, s_sel, "Crosshair", aimc()->crosshair ? VAL_ON : VAL_OFF);
			else if (k == CK_T_ON)
				item(c, px, ty, i, s_sel, "Touch buttons", g_settings.touch_keys ? VAL_ON : VAL_OFF);
			else if (k == CK_T_SHOW)
				item(c, px, ty, i, s_sel, "Show touch buttons", g_settings.touch_show ? VAL_ON : VAL_OFF);
			else if (k == CK_R_ON)
				item(c, px, ty, i, s_sel, "Rear touch", g_settings.rear.on ? VAL_ON : VAL_OFF);
			else if (k == CK_T_EDIT) {
				char eb[48];
				snprintf(eb, sizeof(eb), T("Edit touch layout  >   (%d)"), rbx_touch_count());
				item(c, px, ty, i, s_sel, eb, NULL);
			} else if (k == CK_T_CLEAR)
				item(c, px, ty, i, s_sel, s_reset_armed && i == s_sel ? "Clear touch layout - press again" : "Clear touch layout", NULL);
			else if (k == CK_TURBO_BTN) {
				char bbuf[16];
				snprintf(bbuf, sizeof(bbuf), T("Button %d"), prt()->turbo_btn);
				item(c, px, ty, i, s_sel, "Turbo button", bbuf);
			} else if (k == CK_TURBO_SPEED)
				item(c, px, ty, i, s_sel, "Turbo speed", turbo_speed[prt()->turbo_speed]);
			else if (k == CK_STICK)
				item(c, px, ty, i, s_sel, "Analog sticks  >", NULL);
			else if (k == CK_SMAP_SET)
				item(c, px, ty, i, s_sel, act / STICK_ROWS ? "Right stick" : "Left stick", stick_state(act / STICK_ROWS));
			else if (k == CK_SMAP_DIR) {
				char sb[24];
				const int st = act / STICK_ROWS, d = act % STICK_ROWS - 1;
				const char *v = stick_tgt[prt()->smap[st][d]];
				for (int a = 0; a < RBX_ACT_COUNT; a++) // (set as a key on the player's page: that wins)
					if (act_used(a) && rbx_act_bits(prt(), a) & rbx_key_mask(RBX_KEY_LUP + st * RBX_SDIR_COUNT + d))
						v = act_name(a);
				snprintf(sb, sizeof(sb), "    %s", stick_dir[d]);
				item(c, px, ty, i, s_sel, sb, v);
			}
			else if (k == CK_CONFIRM)
				item_key(c, px, ty, i, s_sel, "Menu confirm button", o_ok ? RBX_KEY_CIRCLE : RBX_KEY_CROSS);
			else if (k == CK_COMBO)
				item(c, px, ty, i, s_sel, "Combo keys  >", NULL);
			else if (k == CK_CMDKEYS)
				item(c, px, ty, i, s_sel, "Macro keys  >", NULL);
			else if (k == CK_CMDS)
				item(c, px, ty, i, s_sel, "Macro input  >", NULL);
			else if (k == CK_GLOBAL)
				item(c, px, ty, i, s_sel, s_reset_armed && i == s_sel ? "Use global controls - press again" :
					"Use global controls", NULL);
			else
				item(c, px, ty, i, s_sel, k == CK_DEFAULTS ? "Restore defaults (every player)" : "Back", NULL);
			break;
		}
		case PAGE_CMDS:
			if (i == g_settings.ncmd_shown)
				item(c, px, ty, i, s_sel, "+ New macro", NULL);
			else if (i > g_settings.ncmd_shown && i <= g_settings.ncmd_shown + cmd_key_rows())
				item(c, px, ty, i, s_sel, i == g_settings.ncmd_shown + 1 ? "1P macro keys  >" : "2P macro keys  >", NULL);
			else if (i > g_settings.ncmd_shown)
				item(c, px, ty, i, s_sel, "Back", NULL);
			else {
				char lb[RBX_CMD_NAME + 16];
				item(c, px, ty, i, s_sel, cmd_label(&g_settings.cmd[i], lb, sizeof(lb)), NULL);   // (its steps beside)
				draw_seq(c, px + VALUE_X, ty, i == s_sel ? COL_SEL : COL_TEXT, g_settings.cmd[i].seq, px + PANEL_W - 44, 0);
			}
			break;
		case PAGE_CMDSTEPS: {   // Step N: its direction (an arrow) and buttons; Add step; Back
			rbx_cmd_step st[RBX_CMD_STEPS];
			const int n = steps_get(st);
			if (i > n + 1) {
				item(c, px, ty, i, s_sel, "Back", NULL);
				break;
			}
			if (i >= n) {
				item(c, px, ty, i, s_sel, i == n ? "+ Add step" : "+ Add wait", NULL);
				break;
			}
			char nb[32], sb[160], tb[32];
			snprintf(nb, sizeof(nb), T("Step %d"), i + 1);
			item(c, px, ty, i, s_sel, nb, NULL);
			const uint32_t vc = i == s_sel ? COL_SEL : COL_TEXT;
			int vx = px + VALUE_X - 90;   // (the arrow when a direction, the keys, then the ticks to change)
			if (st[i].dirs) {
				draw_dir(c, vx + 10, ty - 7, st[i].dirs, vc);
				vx += 30;
			}
			ui_text_clip(c, vx, ty, vc, 1.0f, step_text(&st[i], sb, sizeof(sb)), vx, px + PANEL_W - 150);
			const int to = snprintf(tb, sizeof(tb), RBX_NO_TR "< ");
			snprintf(tb + to, sizeof(tb) - (size_t)to, T("%d frames"), step_ticks(&st[i]));
			strncat(tb, " >", sizeof(tb) - strlen(tb) - 1);
			ui_text(c, px + PANEL_W - 40 - ui_text_width(1.0f, tb), ty, vc, 1.0f, tb);
			break;
		}
		case PAGE_CMDEDIT: {
			const rbx_cmd *cm = cmd_at(s_cmd_i);
			char lb[RBX_CMD_NAME + 16];
			const uint32_t vc = i == s_sel ? COL_SEL : COL_TEXT;
			if (!cm) {
				item(c, px, ty, i, s_sel, "Back", NULL);
				break;
			}
			switch (i) {
			case CE_NAME:   // (Name, Steps: confirm opens the keyboard, no arrows)
				item(c, px, ty, i, s_sel, "Name", NULL);
				ui_text(c, px + VALUE_X, ty, vc, 1.0f, cmd_label(cm, lb, sizeof(lb)));
				break;
			case CE_RECORD: item(c, px, ty, i, s_sel, "Record keys", NULL); break;
			case CE_PICK: item(c, px, ty, i, s_sel, "Pick keys from lists  >", NULL); break;
			case CE_TEXT:
				item(c, px, ty, i, s_sel, "Steps", NULL);
				draw_seq(c, px + VALUE_X, ty, vc, cm->seq, px + PANEL_W - 44, 0);
				break;
			case CE_DELETE:
				item(c, px, ty, i, s_sel, s_reset_armed && i == s_sel ? "Delete - press again" : "Delete", NULL);
				break;
			default: item(c, px, ty, i, s_sel, "Back", NULL); break;
			}
			break;
		}
		case PAGE_CMDKEYS:
			if (i == COMBO_ROWS - 1)
				item(c, px, ty, i, s_sel, "Back", NULL);
			else {
				const int key = s_combo_order[i], ci = cmd_index(prt()->cmdk[key]);
				char lb[RBX_CMD_NAME + 16], vb[RBX_CMD_NAME + 24];
				item(c, px, ty, i, s_sel, "", NULL);
				draw_key(c, px + 40, ty - 7, ty, key, i == s_sel ? COL_TEXT : COL_ITEM);
				const char *nm = ci >= 0 ? cmd_label(&g_settings.cmd[ci], lb, sizeof(lb)) : T("None");
				snprintf(vb, sizeof(vb), RBX_NO_TR "< %s >", nm + (nm[0] == RBX_NO_TR[0]));   // (already in its language)
				ui_text(c, px + VALUE_X, ty, i == s_sel ? COL_SEL : COL_TEXT, 1.0f, vb);
			}
			break;
		case PAGE_COMBO:
			if (i == COMBO_ROWS - 1) {
				item(c, px, ty, i, s_sel, "Back", NULL);
			} else {
				// row: the key itself (glyph), value: < its combo >
				const int key = s_combo_order[i];
				const uint32_t col = (i == s_sel) ? COL_SEL : COL_TEXT;
				item(c, px, ty, i, s_sel, "", NULL);
				draw_key(c, px + 40, ty - 7, ty, key, i == s_sel ? COL_TEXT : COL_ITEM);
				int x = px + VALUE_X;
				x += ui_text(c, x, ty, col, 1.0f, "< ");
				x += draw_combo(c, x, ty, prt()->combo[key], col);
				ui_text(c, x + 6, ty, col, 1.0f, ">");
			}
			break;
		case PAGE_DIPS:
			if (i < rbx_core_dip_count()) {
				const int o = rbx_core_dip_get(i);
				item(c, px, ty, i, s_sel, rbx_core_dip_name(i), o < 0 ? "?" : rbx_core_dip_option_name(i, o));
			} else
				item(c, px, ty, i, s_sel, i == dip_test_row() ? "Test mode" : i == dip_items() - 2 ? "Restore defaults" : "Back", NULL);
			break;
		case PAGE_CHEATS: {
			int ci = 0;
			const int k = cheat_kind(i, &ci);
			if (k == HK_STAGE)
				item(c, px, ty, i, s_sel, "Start stage", stages[g_settings.start_stage]);
			else if (k == HK_HEALTH)
				item(c, px, ty, i, s_sel, "Infinite health (1P)", g_settings.cheat_health ? VAL_ON : VAL_OFF);
			else if (k == HK_FILE) {
				// (user 11-25: a switch at the window's right edge, the name in all the width before it; a cheat with
				// values shows the one chosen, small, before its switch: its dropdown on the button)
				const int o = rbx_core_cheat_get(ci), sx = px + PANEL_W - 40 - TOGGLE_W;
				if (i == s_sel)
					sel_bar(c, px + 12, ty - 7 - (LINE_H - 6) / 2, PANEL_W - 40, LINE_H - 6);
				toggle_switch(c, sx, ty - 7, o > 0);
				int nx1 = sx - 16;
				if (o > 0 && rbx_core_cheat_options(ci) > 2) {
					char vb[64];
					const char *v = fit_text(rbx_core_cheat_option_name(ci, o), 0.85f, 200, vb, sizeof(vb));
					const int vw = ui_text_width(0.85f, v);
					ui_text(c, nx1 - vw, ty, i == s_sel ? COL_SEL : COL_DIM, 0.85f, v);
					nx1 -= vw + 16;
				}
				char nb[160];
				ui_text(c, px + 40, ty, i == s_sel ? COL_TEXT : COL_ITEM, 1.0f,
				        fit_text(rbx_core_cheat_name(ci), 1.0f, nx1 - (px + 40), nb, sizeof(nb)));
			} else
				item(c, px, ty, i, s_sel, "Back", NULL);
			break;
		}
		case PAGE_STATES:
			if (i == S_SLOT) {
				char sbuf[64];
				const int k = s_state_slot;
				if (s_slot_used[k]) { // file times are UTC
					SceDateTime lt;
					SceRtcTick tick;
					sceRtcGetTick(&s_slot_time[k], &tick);
					sceRtcConvertUtcToLocalTime(&tick, &tick);
					sceRtcSetTick(&lt, &tick);
					snprintf(sbuf, sizeof(sbuf), T("%d   used  %02d-%02d %02d:%02d"), k, lt.month, lt.day, lt.hour, lt.minute);
				} else
					snprintf(sbuf, sizeof(sbuf), T("%d   empty"), k);
				item(c, px, ty, i, s_sel, "Slot", sbuf);
			} else {
				static const char *const names[S_COUNT] = { "", "Save state", "Load state", "Back" };
				item(c, px, ty, i, s_sel, names[i], NULL);
			}
			break;
		case PAGE_SETTINGS: {
			const int li = rbx_lang_index(g_settings.language);
			const int sk = set_kind(i);
			if (sk == SET_GAMECFG)
				item(c, px, ty, i, s_sel, rbx_settings_has_game() ? "Delete game settings" : "Save game settings", NULL);
			else if (sk == SET_BOARDCFG)
				item(c, px, ty, i, s_sel, rbx_settings_has_board() ? "Delete board settings" : "Save board settings", NULL);
			else if (sk == SET_LANG)
				item(c, px, ty, i, s_sel, "Language", li >= 0 ? rbx_lang_at(li)->name : "English");
			else if (sk == SET_THEME)
				item(c, px, ty, i, s_sel, "Theme  >", NULL);
			else if (sk == SET_HOTKEYS)
				item(c, px, ty, i, s_sel, "Shortcut keys  >", NULL);
			else if (sk == SET_GROUP)
				item(c, px, ty, i, s_sel, "Group games by", s_group_name[g_settings.list_group]);
			else if (sk == SET_SORT)
				item(c, px, ty, i, s_sel, "Sort games", s_sort_name[g_settings.list_sort]);
			else if (sk == SET_LR)
				item(c, px, ty, i, s_sel, "L/R in the list", s_lr_name[g_settings.list_lr]);
			else if (sk == SET_CLONES)
				item(c, px, ty, i, s_sel, "Clones", s_clones_name[g_settings.list_clones]);
			else if (sk == SET_CLONE_PICK)
				item(c, px, ty, i, s_sel, "Clone picker", g_settings.clone_pick ? "On" : "Off");
			else if (sk == SET_FOLDERS)
				item(c, px, ty, i, s_sel, "Folders  >", NULL);
			else if (sk == SET_BIOS)
				item(c, px, ty, i, s_sel, "BIOS  >", NULL);
			else if (sk == SET_REFRESH)
				item(c, px, ty, i, s_sel, "Refresh ROM list", NULL);
			else
				item(c, px, ty, i, s_sel, "Back", NULL);
			break;
		}
		case PAGE_THEME:
			switch (th_kind(i)) {
			case TH_LAYOUT: {
				const char *lv[RBX_LT_MAX];
				int cur;
				lt_names(lv, &cur);
				item(c, px, ty, i, s_sel, "Theme", lv[cur]);
				break;
			}
			case TH_COLOR:
				if (!TH_OWN_PAL)
					item(c, px, ty, i, s_sel, "Menu colors", s_thcolor_name[g_settings.theme_color + 1]);
				else {   // (the theme's own palette: greyed)
					char vb[48];
					snprintf(vb, sizeof(vb), "< %s >", T("Theme"));
					item(c, px, ty, i, s_sel, "", NULL);
					ui_text(c, px + 40, ty, COL_DIM, 1.0f, T("Menu colors"));
					ui_text(c, px + VALUE_X, ty, COL_DIM, 1.0f, vb);
				}
				break;
			case TH_MUSIC: item(c, px, ty, i, s_sel, "Theme music", g_settings.theme_music ? VAL_ON : VAL_OFF); break;
			case TH_MVOL: {
				char v[16];
				snprintf(v, sizeof(v), "%d%%", th_music_vol());
				if (TH_HAS_MUSIC)
					item(c, px, ty, i, s_sel, "Music volume", v);
				else {   // (the theme has no music: greyed)
					char vb[24];
					snprintf(vb, sizeof(vb), "< %s >", v);
					item(c, px, ty, i, s_sel, "", NULL);
					ui_text(c, px + 40, ty, COL_DIM, 1.0f, "Music volume");
					ui_text(c, px + VALUE_X, ty, COL_DIM, 1.0f, vb);
				}
				break;
			}
			case TH_SFX: item(c, px, ty, i, s_sel, "Cursor sound", g_settings.theme_sfx ? VAL_ON : VAL_OFF); break;
			case TH_MARQ: item(c, px, ty, i, s_sel, "Title scrolling", s_marquee_name[g_settings.list_marquee]); break;
			case TH_SNAPFIT: item(c, px, ty, i, s_sel, "Snap display", s_snapfit_name[g_settings.snap_fit]); break;
			case TH_STORE: item(c, px, ty, i, s_sel, "Theme Store  >", NULL); break;
			default: item(c, px, ty, i, s_sel, "Back", NULL); break;
			}
			break;
		case PAGE_HOTKEYS:
			if (i < RBX_HK_COUNT) {
				char kb[48];
				if (s_hk_bind == i + 1)
					snprintf(kb, sizeof(kb), "%s", T("Press the keys"));
				else
					hk_text(g_settings.hotkey[i], kb, sizeof(kb));
				item(c, px, ty, i, s_sel, s_hk_name[i], kb);
			} else
				item(c, px, ty, i, s_sel, i == HK_DEFAULTS ? "Restore defaults" : "Back", NULL);
			break;
		case PAGE_BIOS:
			if (i == BI_NEOGEO)   // (a value row as the others: its dropdown on the button)
				item(c, px, ty, i, s_sel, "Neo Geo", rbx_bios_desc(rbx_bios_get()));
			else
				item(c, px, ty, i, s_sel, "Back", NULL);
			break;
		case PAGE_SOUND:
			if (i == SO_NORM)
				item(c, px, ty, i, s_sel, "Normalize", g_settings.snd_normalize ? VAL_ON : VAL_OFF);
			else if (i == SO_VOL) {
				char v[16];
				snprintf(v, sizeof(v), "%d%%", g_settings.snd_volume);
				item(c, px, ty, i, s_sel, "Volume", v);
			} else
				item(c, px, ty, i, s_sel, "Back", NULL);
			break;
		case PAGE_CONTENT:
			if (i == CT_CHEAT) {   // (installed: its size)
				SceIoStat st;
				char v[48];
				cv_check_start();
				const int installed = sceIoGetstat(CHEAT_ZIP, &st) >= 0;
				if (installed && s_cv_state == 2 && strcmp(s_cv_local, s_cv_remote))
					snprintf(v, sizeof(v), T("Update available: %s"), s_cv_remote);
				else if (installed && s_cv_local[0])
					snprintf(v, sizeof(v), "%s (%.1f MB)", s_cv_local, (double)st.st_size / (1024.0 * 1024.0));
				else if (installed)
					snprintf(v, sizeof(v), T("Installed (%.1f MB)"), (double)st.st_size / (1024.0 * 1024.0));
				else
					snprintf(v, sizeof(v), "%s", T("Not installed"));
				item(c, px, ty, i, s_sel, "Cheats", NULL);
				ui_text_clip(c, px + VALUE_X, ty, i == s_sel ? COL_SEL : COL_TEXT, 0.9f, v, px + VALUE_X, px + PANEL_W - 32);
			} else if (i == CT_STORE)
				item(c, px, ty, i, s_sel, "Theme Store  >", NULL);
			else
				item(c, px, ty, i, s_sel, "Back", NULL);
			break;
		case PAGE_FOLDERS: {
			static const char *const fname[RBX_FOLDER_KINDS] = { "ROM folders  >", "Snap folders  >", "Marquee folders  >", "Box art folders  >", "Artwork folders  >" };
			if (i < FD_BACK) {   // (how many the kind has, not a "< >" value)
				const int fc = rbx_folder_count(i);
				char v[32];
				if (fc == 1)
					snprintf(v, sizeof(v), "%s", T("1 folder"));
				else if (fc)
					snprintf(v, sizeof(v), T("%d folders"), fc);
				else
					snprintf(v, sizeof(v), "%s", T("None"));
				item(c, px, ty, i, s_sel, fname[i], NULL);
				ui_text_clip(c, px + VALUE_X, ty, i == s_sel ? COL_SEL : fc ? COL_TEXT : COL_DIM, 0.9f, v, px + VALUE_X,
				             px + PANEL_W - 32);
			} else
				item(c, px, ty, i, s_sel, "Back", NULL);
			break;
		}
		case PAGE_FOLDER_LIST:
			if (i < fl_count()) {   // (its number, then the folder over the row: its end when long)
				item(c, px, ty, i, s_sel, "", NULL);
				char num[8];
				snprintf(num, sizeof(num), "%d", i + 1);
				ui_text(c, px + 40, ty, COL_DIM, 0.9f, num);
				const int x0 = px + 84, x1 = px + PANEL_W - 32;
				const char *f = rbx_folder(s_fd_kind, i);
				char fb[176];
				snprintf(fb, sizeof(fb), "%s", f);
				for (size_t cut = 0; f[cut] && ui_text_width(0.9f, fb) > x1 - x0; ) {
					cut++;
					snprintf(fb, sizeof(fb), "...%s", f + cut);
				}
				ui_text_clip(c, x0, ty, i == s_sel ? COL_SEL : COL_TEXT, 0.9f, fb, x0, x1);
			} else
				item(c, px, ty, i, s_sel, i == FL_ADD ? "+  Add folder" : "Back", NULL);
			break;
		case PAGE_ABOUT:
			if (i < ABOUT_LINES)
				about_line(c, px + 24, ty, s_about[i]);
			break;
		}
	}
	if (content > view) { // fades where rows are cut (towards the panel colour)
		enum { FADE = 14 };
		for (int k = 0; k < FADE; k++) {
			const unsigned al = (unsigned)(0xE0 - k * 0xE0 / FADE);
			if (scr > 0)
				ui_rect(c, px + 2, ra + k, PANEL_W - 22, 1, UI_RGBA(theme()->glass_rgb[0], theme()->glass_rgb[1], theme()->glass_rgb[2], al));
			if (scr < content - view)
				ui_rect(c, px + 2, rb - 1 - k, PANEL_W - 22, 1, UI_RGBA(theme()->glass_rgb[0], theme()->glass_rgb[1], theme()->glass_rgb[2], al));
		}
	}
	s_sel = sel_keep;
	MP(4);
	ui_clip_y(c, 0, SCREEN_H);
	s_focus_cy0 = 0;
	s_focus_cy1 = SCREEN_H;
	if (s_page != PAGE_ABOUT && content > view) { // scroll bar (display only; none when the rows fit)
		const int tx = px + PANEL_W - 16, t0 = ra + 4, th = view - 8;
		int bh = content > 0 ? th * view / content : th, by = content > 0 ? t0 + (int)(th * s_mscr / content) : t0;
		if (bh < 16) bh = 16;
		if (by + bh > t0 + th) by = t0 + th - bh;
		rrect(c, tx, t0, 4, th, 2, UI_RGBA(0xFF, 0xFF, 0xFF, 0x18));
		rrect(c, tx, by, 4, bh, 2, COL_THUMB);
	}
	{
		// the footer: the selected row's help (it scrolls left when longer than the line: 1 s,
		// then 60 px/s to its end, 1 s, from the start), else the page's own line
		int act;
		const char *help = s_side || s_bind || s_pop || s_rec || s_vc_ask || s_page == PAGE_ABOUT ? NULL : CTRL_PAGE ?
			row_help(row_kind(s_sel, &act)) : page_row_help();
		s_help_scroll = 0;
		if (help) {
			const int x0 = px + 24, avail = PANEL_W - 48, w = ui_text_width(0.8f, help), key = s_page * 256 + s_sel;
			const uint64_t now = rbx_time_us();
			if (key != s_help_key) {
				s_help_key = key;
				s_help_t0 = now;
			}
			if (w > avail && avail <= PANEL_W && py + h - 18 + 16 <= SCREEN_H && py + h - 18 + 16 - HELP_BAND_H >= 0) {
				s_help_scroll = 1;   // (rbx_menu_draw moves it between paints)
				s_help_bx = x0;
				s_help_by = py + h - 18 + 16 - HELP_BAND_H;
				s_help_bw = avail;
				s_help_tw = w;
				s_help_col = s_page == PAGE_DIPS ? COL_WARN : COL_DIM;
				s_help_text = help;
				help_band(c, 1);
				help_draw(c, help_off(w, avail));
			} else
				ui_text_clip(c, x0, py + h - 18, s_page == PAGE_DIPS ? COL_WARN : COL_DIM, 0.8f, help, x0, x0 + avail);
		} else
			text_keys(c, px + 24, py + h - 18, s_page == PAGE_DIPS ? COL_WARN : COL_DIM, foot);
	}
	MP(5);
	s_side_kept = !overlay && !s_vc_ask && !s_pop && !s_rec;   // (the windows below cover it)
	if (s_vc_ask) { // the engine's restart? (over the panel)
		s_focus_want = 0; // (the row's blinking outline is a layer above the canvas: off while the window is up)
		const int ww = 560, wh = 170, wx = (SCREEN_W - ww) / 2, wy = (SCREEN_H - wh) / 2;
		ui_rect(c, px, py, PANEL_W, h, UI_RGBA(0x00, 0x00, 0x00, 0x80));
		window_box(c, wx, wy, ww, wh, COL_SEL, COL_PANEL);
		static const char *const head[3] = { "VitaControl keeps RePad out", "VitaControl is switched off",
			"VitaControl starts after a restart" };
		static const char *const line1[3] = { "Switch VitaControl off in the plugin list (config.txt, a copy is kept)",
			"Switch VitaControl on in the plugin list (config.txt, a copy is kept)", "It is in the plugin list but not running yet." };
		static const char *const act[3] = { "switch off and restart", "switch on and restart", "restart" };
		const int k = s_vc_ask - 1;
		ui_text(c, wx + 24, wy + 38, COL_TEXT, 1.0f, head[k]);
		ui_text(c, wx + 24, wy + 72, COL_TEXT, 0.8f, line1[k]);
		ui_text(c, wx + 24, wy + 96, COL_TEXT, 0.8f, k < 2 ? "and restart the Vita now?" : "Restart the Vita now?");
		char kb[80];
		snprintf(kb, sizeof(kb), T("%s: %s   %s: cancel (Native)"), ok_name, act[k], back_name);
		text_keys(c, wx + 24, wy + 140, COL_DIM, kb);
	}
	if (s_pop) { // choice window over the panel
		const char *names[MAX_CHOICES], *ptitle;
		int cur;
		const int nc = item_choices(names, &cur, &ptitle);
		if (nc) {
			// (user 11-25: a dropdown that scrolls: POP_VIS rows of LINE_H at most, the cursor kept in view, a scroll bar
			// when there are more; no longer shorter rows for long lists)
			const int plh = LINE_H, vis = nc < POP_VIS ? nc : POP_VIS;
			const float maxp = (float)((nc - vis) * plh);
			if (s_pop_top < 0) {   // (opened: the current value in the middle, no animation)
				s_pop_tgt = (float)((s_pop_sel - vis / 2) * plh);
				s_pop_tgt = s_pop_tgt < 0 ? 0 : s_pop_tgt > maxp ? maxp : s_pop_tgt;
				s_pop_pos = s_pop_tgt;
				s_pop_vel = 0;
				s_pop_drag = 0;
				s_pop_seen = s_pop_sel;
				s_pop_top = 0;
			}
			if (s_pop_sel != s_pop_seen) {   // the keys moved the cursor: the view eases to keep it a row inside
				const float sy = (float)(s_pop_sel * plh);
				if (sy - plh < s_pop_tgt) s_pop_tgt = sy - plh;
				if (sy + 2 * plh > s_pop_tgt + vis * plh) s_pop_tgt = sy + 2 * plh - vis * plh;
				s_pop_vel = 0;
				s_pop_seen = s_pop_sel;
			}
			if (!s_pop_drag) {   // (past an end: back inside softly)
				if (s_pop_tgt < 0) s_pop_tgt += (0 - s_pop_tgt) * 0.35f;
				if (s_pop_tgt > maxp) s_pop_tgt += (maxp - s_pop_tgt) * 0.35f;
				if (fabsf(s_pop_tgt) < 0.5f && s_pop_tgt < 0) s_pop_tgt = 0;
				if (s_pop_tgt > maxp && s_pop_tgt - maxp < 0.5f) s_pop_tgt = maxp;
				s_pop_pos += (s_pop_tgt - s_pop_pos) * 0.3f;
				if (fabsf(s_pop_tgt - s_pop_pos) < 0.5f)
					s_pop_pos = s_pop_tgt;
			}
			s_pop_n = nc;
			s_pop_vis = vis;
			const int ww = 520, wh = 64 + vis * plh + 12, wx = (SCREEN_W - ww) / 2, wy = (SCREEN_H - wh) / 2;
			s_mt_wx = wx;
			s_mt_wy = wy;
			s_mt_ww = ww;
			s_mt_wh = wh;
			s_mt_plh = plh;
			s_mt_nc = nc;
			if (wy - 8 < s_paint_y0) s_paint_y0 = wy - 8;
			if (wy + wh + 16 > s_paint_y1) s_paint_y1 = wy + wh + 16;
			ui_rect(c, px, py, PANEL_W, h, UI_RGBA(0x00, 0x00, 0x00, 0x80)); // dim the panel under it
			window_box(c, wx, wy, ww, wh, COL_SEL, COL_PANEL);
			char tb[64];
			snprintf(tb, sizeof(tb), "%s", ptitle);
			int tl = (int)strlen(tb);
			while (tl > 4 && ui_text_width(1.0f, tb) > ww - 48) { // (long DIP / cheat names)
				tl--;
				memcpy(tb + tl - 3, "...", 4);
			}
			const int tw = ui_text(c, wx + 24, wy + 38, COL_TEXT, 1.0f, tb);
			if (s_choice_kind == CH_CMD)   // "Macro for" the key
				draw_key(c, wx + 24 + tw + 8, wy + 31, wy + 38, s_combo_order[s_sel], COL_TEXT);
			if (s_choice_kind == CH_COMBO) // "Combo for" the key
			{
				int x = wx + 24 + tw + 8;
				x += draw_key(c, x, wy + 31, wy + 38, s_combo_order[s_sel], COL_TEXT);
				if (s_combo_mask) { // later steps show "= <keys picked> +"
					x += ui_text(c, x + 10, wy + 38, COL_TEXT, 1.0f, "=") + 20;
					x += draw_combo(c, x, wy + 38, s_combo_mask, COL_TEXT);
					ui_text(c, x + 6, wy + 38, COL_TEXT, 1.0f, "+");
				}
			}
			ui_rect(c, wx + 20, wy + 50, ww - 40, 1, COL_DIM);
			const float ts = 1.0f;
			if (nc > vis) {   // the scroll bar: its track, the part shown
				const int tx = wx + ww - 14, t0 = wy + 62, th = vis * plh - 4;
				rrect(c, tx, t0, 5, th, 2, theme()->bar_track);
				const float pp = s_pop_pos < 0 ? 0 : s_pop_pos > maxp ? maxp : s_pop_pos;
				const int bh = th * vis / nc < 16 ? 16 : th * vis / nc, by0 = t0 + (int)((float)(th - bh) * pp / maxp);
				rrect(c, tx, by0, 5, bh, 2, COL_THUMB);
			}
			const int ra = wy + 60, rb = wy + 60 + vis * plh, scr = (int)floorf(s_pop_pos + 0.5f);
			ui_clip_y(c, ra, rb);   // (the rows scroll under the title line and the window's bottom)
			for (int i = scr / plh - 1; i <= (scr + vis * plh) / plh && i < nc; i++) {
				if (i < 0)
					continue;
				const int ty = ra + i * plh - scr + plh / 2 + 7, by = ty - 7 - (plh - 6) / 2;
				const uint32_t col = i == s_pop_sel ? COL_SEL : COL_TEXT;
				if (i == s_pop_sel) {
					rrect(c, wx + 12, by + 3, ww - 24, plh - 6, 6, theme()->shade);
					rrect(c, wx + 12, by, ww - 24, plh - 6, 6, COL_HILITE);
					if (by >= ra && by + plh - 6 <= rb)   // (its outline only while the row is all in view)
						focus_at(c, wx + 12, by, ww - 24, plh - 6);
				}
				if (s_choice_kind == CH_KEYS) // button icons as in the item, not their names
					draw_key(c, wx + 44, ty - 7, ty, i, col);
				else if (s_choice_kind == CH_CMD && i > 0) {   // a command: its name, its steps on the right
					const char *sq = g_settings.cmd[i - 1].seq;
					const int pw = draw_seq(NULL, 0, 0, 0, sq, ww / 2, 0), rx = wx + ww - 24 - pw;
					ui_text_clip(c, wx + 44, ty, col, ts, names[i] ? names[i] : "?", wx + 44, rx - 12);
					draw_seq(c, rx, ty, i == s_pop_sel ? col : COL_DIM, sq, rx + pw + 1, 0);
				}
				else if (s_choice_kind == CH_TICK && i >= STEP_PAD && i < STEP_PAD + STEP_DIRS) {   // a direction: its arrow
					draw_dir(c, wx + 54, ty - 7, s_dir_cycle[i - STEP_PAD + 1], col);
					ui_text(c, wx + 76, ty, col, ts, names[i]);
				}
				else if (s_choice_kind == CH_TICK && i >= STEP_PAD + STEP_DIRS && i < STEP_PAD + STEP_DIRS + RBX_CMD_BTNS) {
					rbx_cmd_step st[RBX_CMD_STEPS];   // (a step's button: its tick box)
					const int sn = steps_get(st);
					rrect_outline(c, wx + 22, ty - 13, 13, 13, 3, 2, col);
					if (s_sel < sn && (st[s_sel].btns & (1 << (i - STEP_PAD - STEP_DIRS))))
						rrect(c, wx + 25, ty - 10, 7, 7, 2, col);
					ui_text(c, wx + 44, ty, col, ts, names[i]);
				}
				else if (s_choice_kind == CH_COMBO) {
					const int key = combo_pick(i);
					if (key < 0)
						ui_text(c, wx + 44, ty, col, 1.0f, "None");
					else
						draw_key(c, wx + 44, ty - 7, ty, key, col);
				}
				else
					ui_text_clip(c, wx + 44, ty, col, ts, names[i] ? names[i] : "?", wx + 44, wx + ww - 16);
				if (i == cur && (s_choice_kind != CH_TICK || (s_page == PAGE_CMDSTEPS && i >= STEP_PAD)))
					ui_circle(c, (float)(wx + 28), (float)(ty - 7), 5.0f, col);
			}
			ui_clip_y(c, 0, SCREEN_H);
		}
	}
	if (s_rec) {   // recording a command: the steps so far
		const int ww = PANEL_W - 60, wh = 230, wx = (SCREEN_W - ww) / 2, wy = (SCREEN_H - wh) / 2;
		if (wy - 8 < s_paint_y0) s_paint_y0 = wy - 8;
		if (wy + wh + 16 > s_paint_y1) s_paint_y1 = wy + wh + 16;
		ui_rect(c, px, py, PANEL_W, h, UI_RGBA(0x00, 0x00, 0x00, 0x80));
		window_box(c, wx, wy, ww, wh, COL_SEL, COL_PANEL);
		ui_text(c, wx + 24, wy + 38, COL_TEXT, 1.0f, s_rec == 2 ? "Press the step's keys together" : "Press the keys in order");
		ui_rect(c, wx + 20, wy + 50, ww - 40, 1, COL_DIM);
		char tb[RBX_CMD_SEQ * 2];
		int first = 0;   // (more than the window holds: the last steps, "..." before them)
		do {
			rbx_cmd_text(s_rec_st + first, s_rec_n - first, tb, sizeof(tb));
			draw_seq(NULL, wx + 24, wy + 96, COL_SEL, tb, wx + ww - 24, 30);
		} while (s_seq_lines > 3 && ++first < s_rec_n);
		if (first)
			ui_text(c, wx + 24, wy + 72, COL_DIM, 1.0f, RBX_NO_TR "...");
		if (s_rec_ready)
			draw_seq(c, wx + 24, wy + 96, COL_SEL, tb, wx + ww - 24, 30);
		else
			ui_text(c, wx + 24, wy + 96, COL_SEL, 1.0f, RBX_NO_TR "...");
		text_keys(c, wx + 24, wy + wh - 22, COL_DIM, s_rec == 2 ? "START: cancel" : "START: done   SELECT: erase the last step");
	}
}

// a touch button's key: the PlayStation symbols as icons, the others as names, centred on (cx, cy)
static void tkey_label(UiCanvas *c, int cx, int cy, int key, uint32_t col)
{
	if (key >= RBX_KEY_CROSS && key <= RBX_KEY_TRIANGLE)
		draw_key(c, cx - 10, cy, cy + 7, key, col);
	else if (RBX_TKEY_IS_COMBO(key))
		draw_combo(c, cx - combo_width(RBX_TKEY_COMBO_MASK(key)) / 2, cy + 7, RBX_TKEY_COMBO_MASK(key), col);
	else {
		const char *nm = rbx_touch_key_name(key);
		ui_text(c, cx - ui_text_width(1.0f, nm) / 2, cy + 7, col, 1.0f, nm);
	}
}
// one touch button: a translucent rounded box with its key (sel: the selected one in the editor)
static void tarea(UiCanvas *c, const ReiTouchArea *a, int sel, int edit)
{
	const int r = a->w < a->h ? a->w / 5 : a->h / 5;
	rrect(c, a->x, a->y, a->w, a->h, r, sel ? COL_HILITE : UI_RGBA(0xFF, 0xFF, 0xFF, edit ? 0x38 : 0x24));
	rrect_outline(c, a->x, a->y, a->w, a->h, r, 2, sel ? COL_SEL : UI_RGBA(0xFF, 0xFF, 0xFF, edit ? 0xB0 : 0x70));
	tkey_label(c, a->x + a->w / 2, a->y + a->h / 2, a->key, UI_RGBA(0xFF, 0xFF, 0xFF, edit ? 0xFF : 0xC0));
	if (edit) { // size handles: every corner, and the middle of every edge of the selected one
		const uint32_t hc = sel ? COL_SEL : UI_RGBA(0xFF, 0xFF, 0xFF, 0xB0);
		const int hs = sel ? 12 : 8;
		const int cx[3] = { a->x, a->x + a->w / 2, a->x + a->w }, cy[3] = { a->y, a->y + a->h / 2, a->y + a->h };
		for (int j = 0; j < 3; j++)
			for (int i = 0; i < 3; i++)
				if ((i != 1 || j != 1) && (sel || (i != 1 && j != 1)))
					ui_rect(c, cx[i] - hs / 2, cy[j] - hs / 2, hs, hs, hc);
		if (sel) { // its size (in TE_STEP steps) and place
			char sz[24];
			snprintf(sz, sizeof(sz), "%dx%d", a->w, a->h);
			ui_text(c, a->x + 4, a->y + a->h - 6, hc, 0.6f, sz);
			snprintf(sz, sizeof(sz), "%d,%d", a->x, a->y);
			ui_text(c, a->x + 4, a->y + 14, hc, 0.6f, sz);
		}
	}
}
static void tedit_paint(UiCanvas *c)
{
	// the whole screen: the dimmed list (game list options) or the game behind a light shade
	if (s_under)
		ui_blit(c, s_under);
	else
		ui_fill(c, 0, 0, SCREEN_W, SCREEN_H, UI_RGBA(0x00, 0x00, 0x00, 0x70));
	s_paint_x0 = s_paint_y0 = 0;
	s_paint_x1 = SCREEN_W;
	s_paint_y1 = SCREEN_H;
	s_drawn_h = 0;
	focus_off();
	const int rear = rbx_touch_editing_rear();
	if (rear) // (the rear pad's areas: a darker screen, as seen from the front)
		ui_fill(c, 0, 0, SCREEN_W, SCREEN_H, UI_RGBA(0x00, 0x00, 0x00, 0x90));
	int rx[4], ry[4], rn = rear ? rbx_touch_rear_read(rx, ry) : 0;
	char keys[96] = "";
	for (int i = 0; i < rbx_touch_count(); i++) {
		const ReiTouchArea *a = rbx_touch_area(i);
		int on = 0;
		for (int k = 0; k < rn && te_test; k++)
			on |= rx[k] >= a->x && rx[k] < a->x + a->w && ry[k] >= a->y && ry[k] < a->y + a->h;
		if (on) { // (a touched area: lit, with a thick outline)
			const int r = a->w < a->h ? a->w / 5 : a->h / 5;
			rrect(c, a->x, a->y, a->w, a->h, r, UI_RGBA(0xFF, 0xFF, 0xFF, 0x60));
			tarea(c, a, 0, 0);
			rrect_outline(c, a->x, a->y, a->w, a->h, r, 4, COL_SEL);
		} else
			tarea(c, a, !te_test && i == te_sel, !te_test);
		if (on) { // (the keys of the touched areas, each once)
			int seen = 0;
			for (int j = 0; j < i && !seen; j++) {
				const ReiTouchArea *b = rbx_touch_area(j);
				if (b->key != a->key)
					continue;
				for (int k = 0; k < rn; k++)
					seen |= rx[k] >= b->x && rx[k] < b->x + b->w && ry[k] >= b->y && ry[k] < b->y + b->h;
			}
			if (!seen)
				snprintf(keys + strlen(keys), sizeof(keys) - strlen(keys), "%s%s", keys[0] ? " + " : "", rbx_touch_key_name(a->key));
		}
	}
	for (int k = 0; k < rn; k++) { // the fingers on the rear pad now
		ui_circle(c, (float)rx[k], (float)ry[k], 22.0f, UI_RGBA(0xFF, 0xFF, 0xFF, 0x50));
		ui_circle(c, (float)rx[k], (float)ry[k], 8.0f, COL_SEL);
		if (te_test) {
			char pt[16];
			snprintf(pt, sizeof(pt), "%d,%d", rx[k], ry[k]);
			ui_text(c, rx[k] + 26, ry[k] - 14, COL_TEXT, 0.6f, pt);
		}
	}
	if (te_test) { // what the touches press now
		char t[128];
		if (!rn)
			snprintf(t, sizeof(t), "%s", T("Touch the rear pad"));
		else if (!keys[0])
			snprintf(t, sizeof(t), "%s", T("No area here"));
		else
			snprintf(t, sizeof(t), "%s %s", T("Pressed:"), keys);
		const int tw = ui_text_width(1.1f, t) + 40, ty = SCREEN_H - 52 - 64;
		rrect(c, (SCREEN_W - tw) / 2, ty, tw, 48, 8, UI_RGBA(0x00, 0x00, 0x00, 0xC0));
		ui_text(c, (SCREEN_W - tw) / 2 + 20, ty + 33, keys[0] ? COL_SEL : COL_TEXT, 1.1f, t);
	}
	if (te_mode == TE_NEW && te_nw > 2 && te_nh > 2)
		rrect_outline(c, te_nx, te_ny, te_nw, te_nh, 6, 2, te_nw >= TE_MIN && te_nh >= TE_MIN ? COL_SEL : COL_DIM);
	// header with Done, footer with the help
	ui_rect(c, 0, 0, SCREEN_W, 46, UI_RGBA(0x00, 0x00, 0x00, 0xA8));
	char t[64];
	if (rear)
		snprintf(t, sizeof(t), T("REAR TOUCH   (%d area%s)"), rbx_touch_count(), rbx_touch_count() == 1 || !rbx_lang_english() ? "" : "s");
	else
		snprintf(t, sizeof(t), T("TOUCH LAYOUT   (%d button%s)"), rbx_touch_count(), rbx_touch_count() == 1 || !rbx_lang_english() ? "" : "s");
	ui_text(c, 20, 31, COL_TEXT, 1.0f, t);
	if (rear) { // the Test button
		if (te_test)
			rrect(c, TE_TEST_X, 7, TE_SW_W, 32, 6, COL_SEL);
		else
			rrect_outline(c, TE_TEST_X, 7, TE_SW_W, 32, 6, 2, COL_DIM);
		ui_text(c, TE_TEST_X + (TE_SW_W - ui_text_width(0.9f, "Test")) / 2, 29, te_test ? COL_PANEL : COL_TEXT, 0.9f, "Test");
	}
	for (int k = 0; k < 2; k++) { // the Front / Rear switch
		const int sx = TE_SW_X + k * (TE_SW_W + 4), on = k == rear;
		const char *nm = k ? "Rear" : "Front";
		if (on)
			rrect(c, sx, 7, TE_SW_W, 32, 6, COL_SEL);
		else
			rrect_outline(c, sx, 7, TE_SW_W, 32, 6, 2, COL_DIM);
		ui_text(c, sx + (TE_SW_W - ui_text_width(0.9f, nm)) / 2, 29, on ? COL_PANEL : COL_TEXT, 0.9f, nm);
	}
	rrect(c, SCREEN_W - 120, 7, 108, 32, 6, COL_SEL);
	ui_text(c, SCREEN_W - 120 + (108 - ui_text_width(0.9f, "Done")) / 2, 29, COL_PANEL, 0.9f, "Done");
	ui_rect(c, 0, SCREEN_H - 52, SCREEN_W, 52, UI_RGBA(0x00, 0x00, 0x00, 0xA8));
	if (te_test) {
		text_keys(c, 20, SCREEN_H - 30, COL_DIM, "Test: the touched areas light up and their keys show");
		text_keys(c, 20, SCREEN_H - 10, COL_DIM, "Test or any button: back to editing   SELECT: front");
	} else {
		text_keys(c, 20, SCREEN_H - 30, COL_DIM, "Drag on an empty spot: new button   Tap a button: its key, Duplicate or Delete   Drag it: move   Drag an edge or corner: size (6px steps)");
		text_keys(c, 20, SCREEN_H - 10, COL_DIM, G_SQU ": new button   " G_TRI ": key of the selected one   SELECT: front / rear   START: done");
	}
	if (te_pop >= 0) {
		int wx, wy, ww, wh;
		te_pop_rect(&wx, &wy, &ww, &wh);
		const ReiTouchArea *a = rbx_touch_area(te_pop);
		window_box(c, wx, wy, ww, wh, COL_SEL, COL_PANEL);
		ui_text(c, wx + 24, wy + 38, COL_TEXT, 1.0f, te_cpop == 2 ? "Macro" : te_cpop ? "Combo keys (2 or more)" : "Button key");
		ui_rect(c, wx + 20, wy + 50, ww - 40, 1, COL_DIM);
		for (int r = 0, top = te_cmd_top(); te_cpop == 2 && r < TE_CMD_VIS && top + r < te_cmd_rows(); r++) {
			const int i = top + r;   // (a command: its name, its steps on the right)
			const int ty = wy + 60 + r * TE_CPOP_RH + TE_CPOP_RH / 2 + 7, by = ty - 7 - (TE_CPOP_RH - 4) / 2;
			const uint32_t col = i == te_cpop_sel ? COL_SEL : COL_TEXT;
			if (i == te_cpop_sel) {
				rrect(c, wx + 12, by, ww - 24, TE_CPOP_RH - 4, 6, COL_HILITE);
				rrect_outline(c, wx + 12, by, ww - 24, TE_CPOP_RH - 4, 6, 2, COL_FOCUS_STILL);
			}
			if (!g_settings.ncmd_shown) {
				ui_text(c, wx + 44, ty, COL_DIM, 1.0f, "No macros: make them in Controls > Macro input");
				continue;
			}
			char lb[RBX_CMD_NAME + 16];
			const char *sq = g_settings.cmd[i].seq;
			const int pw = draw_seq(NULL, 0, 0, 0, sq, ww / 2, 0), rx = wx + ww - 24 - pw;
			ui_text_clip(c, wx + 44, ty, col, 1.0f, cmd_label(&g_settings.cmd[i], lb, sizeof(lb)), wx + 44, rx - 12);
			draw_seq(c, rx, ty, i == te_cpop_sel ? col : COL_DIM, sq, rx + pw + 1, 0);
			if (a && a->key == RBX_TKEY_CMD + g_settings.cmd[i].id)
				ui_circle(c, (float)(wx + 28), (float)(ty - 7), 5.0f, col);
		}
		for (int r = 0, top = te_cmd_top(); te_cpop == 1 && r < TE_CMD_VIS && top + r < TE_CPOP_N; r++) {
			const int i = top + r, ty = wy + 60 + r * TE_CPOP_RH + TE_CPOP_RH / 2 + 7, by = ty - 7 - (TE_CPOP_RH - 4) / 2;
			const uint32_t col = i == te_cpop_sel ? COL_SEL : COL_TEXT;
			if (i == te_cpop_sel) {
				rrect(c, wx + 12, by, ww - 24, TE_CPOP_RH - 4, 6, COL_HILITE);
				rrect_outline(c, wx + 12, by, ww - 24, TE_CPOP_RH - 4, 6, 2, COL_FOCUS_STILL);
			}
			const int key = te_ckey(i);
			if (key < 0) { // Done: dim until two keys are ticked
				ui_text(c, wx + 44, ty, te_ccount() >= 2 ? col : COL_DIM, 1.0f, "Done");
				continue;
			}
			draw_key(c, wx + 44, ty - 7, ty, key, col);
			rrect_outline(c, wx + 22, ty - 13, 13, 13, 3, 2, col); // (its tick box)
			if (has_keys(te_cmask, key))
				rrect(c, wx + 25, ty - 10, 7, 7, 2, col);
		}
		for (int j = 0; !te_cpop && j < TE_POP_N * 2; j++) {
			const int cl = j & 1, r = j / 2, i = te_item_at(cl, r);
			if (i < 0 || (cl && r >= TE_GRID_ROWS))
				continue;
			// (the keys: half the width each; the rows below them: the whole width)
			const int bx = r < TE_GRID_ROWS ? wx + 12 + cl * (ww - 24) / 2 : wx + 12;
			const int bw = r < TE_GRID_ROWS ? (ww - 24) / 2 - (cl ? 0 : 4) : ww - 24;
			const int tx = bx + 32;
			const int ty = wy + 60 + r * TE_POP_RH + TE_POP_RH / 2 + 7, by = ty - 7 - (TE_POP_RH - 6) / 2;
			const uint32_t col = i == te_pop_sel ? COL_SEL : COL_TEXT;
			if (i == te_pop_sel) {
				rrect(c, bx, by, bw, TE_POP_RH - 6, 6, COL_HILITE);
				rrect_outline(c, bx, by, bw, TE_POP_RH - 6, 6, 2, COL_FOCUS_STILL);
			}
			if (i == TE_ROW_DEL)
				ui_text(c, tx, ty, COL_WARN, 1.0f, "Delete");
			else if (i == TE_ROW_DUP)
				ui_text(c, tx, ty, col, 1.0f, "Duplicate");
			else if (i == TE_ROW_CMD) {   // the button's command, if it has one
				ui_text(c, tx, ty, col, 1.0f, "Macro  >");
				if (a && RBX_TKEY_IS_CMD(a->key))
					ui_text_clip(c, tx + ui_text_width(1.0f, "Macro  >  "), ty, col, 1.0f, rbx_touch_key_name(a->key), tx,
						bx + bw - 8);
			}
			else if (i == TE_ROW_COMBO) { // the button's pair, if it has one
				int x = tx;
				ui_text(c, x, ty, col, 1.0f, "Combo  >");
				x += ui_text_width(1.0f, "Combo  >  ");
				if (a && RBX_TKEY_IS_COMBO(a->key))
					draw_combo(c, x, ty, RBX_TKEY_COMBO_MASK(a->key), col);
			}
			else if (i <= RBX_KEY_TRIANGLE)
				draw_key(c, tx, ty - 7, ty, i, col);
			else
				ui_text(c, tx, ty, col, 1.0f, rbx_touch_key_name(i));
			if (a && (i == a->key || (i == TE_ROW_COMBO && RBX_TKEY_IS_COMBO(a->key)) || (i == TE_ROW_CMD && RBX_TKEY_IS_CMD(a->key))))
				ui_circle(c, (float)(bx + 16), (float)(ty - 7), 5.0f, col);
		}
	}
}

// ---- touch buttons over the game (slot 4, under the other layers): drawn again only when the layout changes ----
static UiCanvas *s_touch_cv;
static int s_touch_drawn = -1, s_touch_vis, s_touch_theme = -1;
static uint64_t s_touch_pm; // (the presses drawn)
void rbx_touch_overlay_update(int hidden)
{
	const int want = !hidden && g_settings.touch_keys && g_settings.touch_show && rbx_touch_count() > 0;
	if (!want) {
		if (s_touch_vis)
			ui_hide(s_touch_cv);
		s_touch_vis = 0;
		return;
	}
	// (as ReST-V) a button shows its press in the theme's selection colours, as the editor's selected one; a press change
	// redraws only the buttons it changed. A new theme or layout draws them all again
	theme();
	const uint64_t pm = rbx_touch_pressed();
	if (s_touch_vis && s_touch_drawn == rbx_touch_gen() && s_touch_theme == s_theme_gen) {
		const uint64_t ch = pm ^ s_touch_pm;
		if (!ch)
			return;
		for (int i = 0; i < rbx_touch_count() && i < 64; i++)
			if (ch & (1ull << i)) {
				const ReiTouchArea *a = rbx_touch_area(i);
				ui_clear_rect(s_touch_cv, a->x, a->y, a->w, a->h);
				tarea(s_touch_cv, a, (pm >> i) & 1, 0);
			}
		ui_commit(s_touch_cv);
		s_touch_pm = pm;
		return;
	}
	if (!s_touch_cv)
		s_touch_cv = ui_canvas(4, 0, 0, SCREEN_W, SCREEN_H);
	if (!s_touch_cv)
		return;
	ui_clear(s_touch_cv);
	for (int i = 0; i < rbx_touch_count(); i++)
		tarea(s_touch_cv, rbx_touch_area(i), i < 64 && ((pm >> i) & 1), 0);
	ui_commit(s_touch_cv);
	s_touch_drawn = rbx_touch_gen();
	s_touch_theme = s_theme_gen;
	s_touch_pm = pm;
	s_touch_vis = 1;
}

void rbx_menu_draw(void)
{
	focus_tick(); // (the blink: the focus layer's opacity only)
	if (s_cv)
		shot_check(s_cv);
	if (menu_anim())
		s_dirty = 1;
	if (s_cv_seen != s_cv_state) {   // the cheat version check finished: the Content page shows it
		s_cv_seen = s_cv_state;
		s_dirty = 1;
	}
	if (!s_dirty && s_cv && s_help_scroll) {   // only the footer's help moving: its band alone
		const int off = help_off(s_help_tw, s_help_bw);
		if (off != s_help_off) {
			help_band(s_cv, 0);
			help_draw(s_cv, off);
			ui_commit(s_cv);
		}
		return;
	}
	if (!s_dirty || !s_cv) {
		rbx_lang_warm(4000);   // (idle: the letters of rows not shown yet)
		return;
	}
	s_dirty = 0;
	focus_begin();
	menu_paint(s_cv, 0);
#ifdef RBX_ENABLE_LOG
	const uint64_t e0 = rbx_time_us();
#endif
	focus_end();
	ui_commit(s_cv);
#ifdef RBX_ENABLE_LOG
	const uint64_t e1 = rbx_time_us();
	if (e1 - s_mp[0] > 20000)
		RBX_LOG("menu paint page %d: bg %llu box %llu (side %llu) title %llu rows %llu foot %llu rest %llu commit %llu us", s_page,
			(unsigned long long)(s_mp[1] - s_mp[0]), (unsigned long long)(s_mp[2] - s_mp[1]),
			(unsigned long long)(s_mp[2] - s_mp[6]), (unsigned long long)(s_mp[3] - s_mp[2]), (unsigned long long)(s_mp[4] - s_mp[3]),
			(unsigned long long)(s_mp[5] - s_mp[4]), (unsigned long long)(e0 - s_mp[5]), (unsigned long long)(e1 - e0));
#endif
}

#ifdef RBX_ENABLE_LOG
// (log builds: with ux0:data/rebox/menubench present, the in-game menu opened and its focus moved 120 times; the paint
// and upload times logged, the whole draw as the main loop does)
void rbx_menu_bench(void)
{
	SceIoStat st;
	if (sceIoGetstat(RBX_DATA_DIR "menubench", &st) < 0)
		return;
	rbx_menu_should_open(MENU_OPEN_COMBO);
	// (as a key held down: the focus one row on every 6th frame, the frames between as the main loop draws them)
	uint64_t sum = 0, mx = 0, fsum = 0, fmx = 0, ssum = 0;
	int slow = 0, nf = 0, ns = 0;
	float last_scr = s_mscr;
	const int n = page_items();
	for (int k = 0; k < 240; k++) {
		if (k % 6 == 5) {
			s_sel = (s_sel + 1) % (n > 0 ? n : 1);
			s_dirty = 1;
		}
		const uint64_t t0 = sceKernelGetProcessTimeWide();
		rbx_menu_draw();
		const uint64_t dt = sceKernelGetProcessTimeWide() - t0;
		vita2d_start_drawing();
		vita2d_clear_screen();
		rbx_video_draw_layers();
		vita2d_end_drawing();
		vita2d_swap_buffers();
		sum += dt;
		if (dt > mx && k > 0)
			mx = dt;
		slow += dt > 12000;
		if (k % 6 == 5) {
			const int scrolled = s_mscr != last_scr;
			last_scr = s_mscr;
			if (scrolled) { ssum += dt; ns++; } else { fsum += dt; nf++; if (dt > fmx) fmx = dt; }
		}
	}
	RBX_LOG("menubench: menu draw %.2f ms avg, max %.2f ms (the first frame left out), %d of 240 frames over 12 ms; focus moves %d in view %.2f ms avg (max %.2f), %d scrolling %.2f ms avg",
		sum / 240000.0, mx / 1000.0, slow, nf, nf ? fsum / 1000.0 / nf : 0.0, fmx / 1000.0, ns, ns ? ssum / 1000.0 / ns : 0.0);
	rbx_menu_hide();
}
#endif

void rbx_menu_hide(void)
{
	focus_off();
	if (s_cv)
		ui_hide(s_cv);
	s_dirty = 1;
	// (s_drawn_h kept: the panel stays in the canvas while the game runs, so the next open draws only what changed.
	// The canvas's other users, the list, the loading screen and the update window, set it to 0)
}

// a game started: the menu drawn once, not shown, so its first open is as quick as a move in it (the side bar's copy,
// the rows' letters and the panel made now, ~150 ms at the start of a game instead of at the open)
void rbx_menu_prepare(void)
{
	ensure_canvases();
	if (!s_cv)
		return;
	const int page = s_page, sel = s_sel, side = s_side;
	s_page = PAGE_MAIN;
	s_sel = 0;
	s_side = 0;
	focus_begin();
	menu_paint(s_cv, 0);
	ui_commit(s_cv);
	ui_hide(s_cv);
	s_focus_want = 0;
	focus_off();   // (the row's blinking outline is a layer of its own: hidden too)
	s_page = page;
	s_sel = sel;
	s_side = side;
	s_dirty = 1;
}

// ---- loading screen: the app's background art, the game name, the stage with its percentage, a spinner and a moving
// bar (same look as ReSys12 / ReST-V) ----
static char s_loading_title[96];
static uint64_t s_loading_us; // time spent drawing (logged at the end)
static uint32_t s_loading_gap_max; // longest time between two shown frames
static int s_loading_gaps, s_loading_gap_at; // frames over 40 ms apart; progress at the longest
static uint32_t s_loading_gap_draw; // draw + present time of that frame
static uint32_t s_loading_ps_max, s_loading_present_max; // longest PS button poll, longest present
static int s_loading_draws;
// The background and the game name are drawn once (kept in s_load_base); each later draw puts back and redraws only the
// band with the stage, the spinner and the bar, so only that band is uploaded.
// The ROM load runs on its own thread and only sets the value (rbx_loading_set); the main thread draws every frame
// (rbx_loading_frame), so the spinner and the bar move at 60 fps whatever the loader is doing (owner: the screen
// stuttered when the loader drew between its steps)
static uint32_t *s_load_base;
static int s_load_base_ok;
// the app's background art 20% darker (80% brightness): decoded and drawn once (rbx_loading_prepare), then copied
static uint32_t *s_load_bgpx;
static void loading_bg(UiCanvas *c)
{
	static int gen = -1;   // (made again for another UI theme)
	const rbx_ltheme *t = rbx_lt();
	if (gen != rbx_lt_gen()) {
		gen = rbx_lt_gen();
		free(s_load_bgpx);
		s_load_bgpx = NULL;
		s_load_base_ok = 0;
	}
	if (s_load_bgpx) {
		memcpy(ui_pixels(c), s_load_bgpx, (size_t)SCREEN_W * SCREEN_H * 4);
		ui_touch(c);
		return;
	}
	ui_clear(c);
	const rbx_lt_loading *l = &t->ld;
	const unsigned level = (unsigned)(l->bg_level * 255.0f + 0.5f);
	if (l->bg == 1)
		ui_rect(c, 0, 0, SCREEN_W, SCREEN_H, (lt_col(l->bg_color) & 0xFFFFFFu) | 0xFF000000u);
	else if (l->bg == 2) {   // (the theme's gradient, else the palette's top and bottom)
		if (t->ngrad >= 2) {
			uint32_t *px = ui_pixels(c);
			const float an = (float)t->grad_angle * 3.14159265f / 180.0f, dx = sinf(an), dy = cosf(an);
			float lo = 1e9f, hi = -1e9f;
			for (int k = 0; k < 4; k++) {
				const float v = ((k & 1) ? 960.0f : 0.0f) * dx + ((k & 2) ? 544.0f : 0.0f) * dy;
				lo = v < lo ? v : lo;
				hi = v > hi ? v : hi;
			}
			for (int y = 0; y < SCREEN_H; y++)
				for (int x = 0; x < SCREEN_W; x++) {
					float u;
					if (t->grad_radial) {
						const float ux = ((float)x - 480.0f) / 480.0f, uy = ((float)y - 272.0f) / 272.0f;
						u = sqrtf(ux * ux + uy * uy) / 1.41421356f;
					} else
						u = ((float)x * dx + (float)y * dy - lo) / (hi - lo > 1.0f ? hi - lo : 1.0f);
					u = u < 0.0f ? 0.0f : u > 1.0f ? 1.0f : u;
					const float f = u * (float)(t->ngrad - 1);
					int i = (int)f;
					if (i >= t->ngrad - 1)
						i = t->ngrad - 2;
					const float v = f - (float)i;
					const uint32_t c0 = t->grad[i], c1 = t->grad[i + 1];
					uint32_t o = 0xFF000000u;
					for (int k = 0; k < 24; k += 8)
						o |= (uint32_t)((float)(c0 >> k & 0xFF) + ((float)(c1 >> k & 0xFF) - (float)(c0 >> k & 0xFF)) * v + 0.5f) << k;
					px[(size_t)y * SCREEN_W + x] = o;
				}
			ui_touch(c);
		} else
			ui_fill_rows(c, theme_rows(1), 0, 0, SCREEN_W, SCREEN_H);
	} else {   // the app's picture, or the theme's
		int bg_w, bg_h;
		uint8_t *bg = NULL;
		if (l->bg == 3 && l->bg_image[0]) {
			char path[200];
			snprintf(path, sizeof(path), "%s%s", t->dir, l->bg_image);
			bg = rbx_video_load_png(path, &bg_w, &bg_h);
		}
		if (!bg)
			bg = rbx_video_load_bg(&bg_w, &bg_h);
		if (bg)
			ui_image(c, bg, bg_w, bg_h, level);
		else
			ui_rect(c, 0, 0, SCREEN_W, SCREEN_H, UI_RGBA(0x00, 0x00, 0x00, 0xFF));
		free(bg);
	}
	s_load_bgpx = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
	if (s_load_bgpx)
		memcpy(s_load_bgpx, ui_pixels(c), (size_t)SCREEN_W * SCREEN_H * 4);
}

void rbx_loading_prepare(void)
{
	ensure_canvases();
	s_drawn_h = 0;
	loading_bg(s_cv);
}

void rbx_loading_title(const char *title)
{
	snprintf(s_loading_title, sizeof(s_loading_title), "%s", title ? title : "");
	s_load_base_ok = 0;
}

static volatile int s_loading_target; // set by any thread
static int s_loading_shown;           // drawn value, eases toward the target
static const char *s_loading_stage;   // (ST-V's "Preparing shaders" while its GPU renderer starts)
void rbx_loading_stage(const char *text) { s_loading_stage = text; }
void rbx_loading_set(int permille)
{
	if (permille < 0) permille = 0;
	if (permille > 1000) permille = 1000;
	__atomic_store_n(&s_loading_target, permille, __ATOMIC_RELEASE);
}
void rbx_loading_progress(int permille)
{
	rbx_loading_set(permille);
	s_loading_shown = s_loading_target; // (jump: called at the start and the end)
	rbx_loading_frame();
}
void rbx_loading_frame(void)
{
	const uint64_t t_ps = rbx_time_us();
	ps_poll(); // (loading: a single PS press does nothing, a double press still goes home)
	const uint64_t now = rbx_time_us();
	if (now - t_ps > s_loading_ps_max)
		s_loading_ps_max = (uint32_t)(now - t_ps);
	const int target = __atomic_load_n(&s_loading_target, __ATOMIC_ACQUIRE);
	if (s_loading_shown < target)
		s_loading_shown += (target - s_loading_shown + 3) / 4; // (the bar glides instead of jumping between steps)
	else
		s_loading_shown = target;
	const int permille = s_loading_shown;
	s_loading_draws++;
	ensure_canvases();
	UiCanvas *c = s_cv;
	// the UI theme's loading screen (rbx_lt_loading): the background and the game's name drawn once (kept in s_load_base),
	// then each frame the rows of the stage, the spinner and the bar put back and drawn again
	const rbx_lt_loading *l = &rbx_lt()->ld;
	const int x = l->bar_x, w = l->bar_w, h = l->bar_h, y = l->bar_y;
	const int sb = l->stage.y + (int)(22.0f * l->stage.scale);   // (the stage's baseline)
	const float icon_r = (float)l->spin_r;   // (dots on this circle, 3 px each)
	int d0 = SCREEN_H, d1 = 0;   // (the rows drawn each frame)
	if (l->stage.show) { d0 = l->stage.y - 4; d1 = sb + 10; }
	if (l->bar_show) { d0 = y - 12 < d0 ? y - 12 : d0; d1 = y + h + 12 > d1 ? y + h + 12 : d1; }
	if (l->spin_show && !l->spin_auto) {
		const int s0 = l->spin_y - l->spin_r - 4, s1 = l->spin_y + l->spin_r + 4;
		d0 = s0 < d0 ? s0 : d0;
		d1 = s1 > d1 ? s1 : d1;
	}
	d0 = d0 < 0 ? 0 : d0;
	d1 = d1 > SCREEN_H ? SCREEN_H : d1;
	s_drawn_h = 0;
	if (!s_load_base_ok) {
		loading_bg(c);
		if (l->title.show) {
			const char *title = s_loading_title[0] ? s_loading_title : "Loading...";
			const int ttw = ui_text_width(l->title.scale, title);
			const int tx = l->title.align == RBX_LT_CENTER && ttw < l->title.w ? l->title.x + (l->title.w - ttw) / 2 :
				l->title.align == RBX_LT_RIGHT && ttw < l->title.w ? l->title.x + l->title.w - ttw : l->title.x;
			const uint32_t tc = l->title.color.kind == RBX_LT_C_NONE ? COL_DIM : lt_col(l->title.color);
			ui_text_clip(c, tx, l->title.y + (int)(22.0f * l->title.scale), tc, l->title.scale, title, l->title.x,
				l->title.x + l->title.w);
		}
		if (!s_load_base)
			s_load_base = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
		if (s_load_base) {
			memcpy(s_load_base, ui_pixels(c), (size_t)SCREEN_W * SCREEN_H * 4);
			s_load_base_ok = 1;
		}
	} else if (d1 > d0)
		ui_blit_rect(c, s_load_base, 0, d0, SCREEN_W, d1 - d0);
	// capsule bar with a vertical gradient and gloss, stripes moving inside the filled part, a glowing head
	const float r = h * 0.5f;
	const int fw = w * permille / 1000;
	const uint32_t trk = l->bar_track.kind == RBX_LT_C_NONE ? theme()->bar_track : lt_col(l->bar_track);
	const uint32_t ca = l->bar_top.kind == RBX_LT_C_NONE ? theme()->bar_top : lt_col(l->bar_top);
	const uint32_t cb = l->bar_bot.kind == RBX_LT_C_NONE ? theme()->bar_bot : lt_col(l->bar_bot);
	if (l->bar_show) {
		ui_rect(c, x - 3, y - 3, w + 6, h + 6, UI_RGBA(0x00, 0x00, 0x00, 0x70)); // shade under the bar
		for (int yy = 0; yy < h; yy++) { // track and fill row by row (rounded ends)
			const float dy = yy + 0.5f - r, in = r - sqrtf(r * r - dy * dy);
			const int t0 = x + (int)in, t1 = x + w - (int)in;
			ui_rect(c, t0, y + yy, t1 - t0, 1, trk);
			if (fw > 2) {
				const int f1 = x + fw - (fw > 2 * r ? (int)in : 0);
				const int g = yy * 255 / (h > 1 ? h - 1 : 1);
				const uint32_t col = UI_RGBA((int)(ca & 0xFF) + (((int)(cb & 0xFF) - (int)(ca & 0xFF)) * g >> 8),
					(int)((ca >> 8) & 0xFF) + (((int)((cb >> 8) & 0xFF) - (int)((ca >> 8) & 0xFF)) * g >> 8),
					(int)((ca >> 16) & 0xFF) + (((int)((cb >> 16) & 0xFF) - (int)((ca >> 16) & 0xFF)) * g >> 8), 0xFF);
				if (f1 > t0)
					ui_rect(c, t0, y + yy, f1 - t0, 1, col);
				if (yy < h / 3 && f1 > t0) // gloss
					ui_rect(c, t0, y + yy, f1 - t0, 1, UI_RGBA(0xFF, 0xFF, 0xFF, 0x38));
			}
		}
		if (l->bar_stripes && fw > 2 * r) { // stripes drifting to the right
			const int step = 22, off = (int)((now / 25000) % step);
			for (int sx = -h + off; sx < fw; sx += step) {
				const float x0 = (float)(x + sx), x1 = x0 + h - 4;
				if (x0 >= x + r && x1 <= x + fw - r)
					ui_line(c, x0, (float)(y + h - 2), x1, (float)(y + 2), 6.0f, UI_RGBA(0xFF, 0xFF, 0xFF, 0x30));
			}
		}
		if (l->bar_glow && fw > 0) { // glowing head
			const float hx = (float)(x + fw), hy = y + r;
			const float pulse = 0.5f + 0.5f * sinf((float)(now % 1000000) * 6.2832f / 1e6f);
			ui_circle(c, hx, hy, r + 7 + 2 * pulse, theme()->glow1);
			ui_circle(c, hx, hy, r + 3, theme()->glow2);
			ui_circle(c, hx, hy, r - 1, theme()->glow3);
		}
	}
	// the stage with its percentage, the loading icon after it (26 px apart, the two placed as one group) unless the theme
	// puts the icon elsewhere
	char stage[96];
	const char *stg = s_loading_stage ? T(s_loading_stage) : permille < 950 ? T(l->txt_load) : T(l->txt_start);
	if (l->percent)
		snprintf(stage, sizeof(stage), "%s   %d%%", stg, permille / 10);
	else
		snprintf(stage, sizeof(stage), "%s", stg);
	const int tw = ui_text_width(l->stage.scale, stage), gap = 26;
	const int with_icon = l->spin_show && l->spin_auto, gw = tw + (with_icon ? gap + (int)(2 * icon_r + 6) : 0);
	int gx0 = l->stage.x;
	if (l->stage.align == RBX_LT_CENTER)
		gx0 = l->stage.x + (l->stage.w - gw) / 2;
	else if (l->stage.align == RBX_LT_RIGHT)
		gx0 = l->stage.x + l->stage.w - gw;
	if (l->stage.show)
		ui_text(c, gx0, sb, l->stage.color.kind == RBX_LT_C_NONE ? COL_DIM : lt_col(l->stage.color), l->stage.scale, stage);
	if (l->spin_show) {
		const float scx = with_icon ? (float)(gx0 + tw + gap) + icon_r + 3.0f : (float)l->spin_x;
		const float scy = with_icon ? (float)(sb - 5) : (float)l->spin_y;
		const uint32_t spc = l->spin_color.kind == RBX_LT_C_NONE ? theme()->spinner : lt_col(l->spin_color);
		const int ph = (int)((now / 70000) % 12);
		for (int i = 0; i < 12; i++) {
			const float a = i * 6.2832f / 12.0f;
			const int age = (ph - i + 12) % 12, al = 0xFF - age * 0x14;
			ui_circle(c, scx + icon_r * sinf(a), scy - icon_r * cosf(a), 3.0f * icon_r / 11.0f,
				(spc & 0xFFFFFFu) | ((uint32_t)(al < 0x20 ? 0x20 : al) << 24));
		}
	}
	ui_commit(c);
	rbx_video_strips(NULL, 0, 0, 0); // (the game list's rows, left on the screen until this first frame)
	rbx_video_list_under(NULL);      // (and its background under a still preview)
	shot_check_as(c, RBX_DATA_DIR "shotload");
	if (s_loading_draws % 30 == 0)
		sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);
	const uint64_t t_pr = rbx_time_us();
	s_loading_us += t_pr - now;
	rbx_video_present();
	static uint64_t last_end;
	const uint64_t end = rbx_time_us();
	if (end - t_pr > s_loading_present_max)
		s_loading_present_max = (uint32_t)(end - t_pr);
	if (s_loading_draws > 1 && end - last_end > 40000) {
		s_loading_gaps++;
		if (end - last_end > s_loading_gap_max) {
			s_loading_gap_max = (uint32_t)(end - last_end);
			s_loading_gap_at = permille;
			s_loading_gap_draw = (uint32_t)(end - now);
		}
	}
	last_end = end;
}

void rbx_loading_done(void)
{
	RBX_LOG("loading screen: %d draws, %llu ms drawing, %d gaps over 40 ms, longest %u us at %d (its draw %u us), "
		"PS poll max %u us, present max %u us", s_loading_draws, (unsigned long long)(s_loading_us / 1000), s_loading_gaps,
		(unsigned)s_loading_gap_max, s_loading_gap_at, (unsigned)s_loading_gap_draw, (unsigned)s_loading_ps_max,
		(unsigned)s_loading_present_max);
	s_loading_ps_max = s_loading_present_max = 0;
	s_loading_us = 0;
	s_loading_gap_max = 0;
	s_loading_gaps = 0;
	s_loading_draws = 0;
	s_load_base_ok = 0;
	s_loading_shown = s_loading_target = 0;
	s_loading_stage = NULL;
	if (s_cv)
		ui_hide(s_cv);
}

// ---- notice (bottom center, 2 s) ----
static uint64_t s_osd_until;
static int s_osd_on;

static void osd_draw(const char *msg, uint64_t us);
void rbx_osd_show(const char *fmt, ...)
{
	char msg[128];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	osd_draw(msg, 2000000);
}
// the same notice held for seconds
void rbx_osd_show_for(int seconds, const char *fmt, ...)
{
	char msg[160];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(msg, sizeof(msg), fmt, ap);
	va_end(ap);
	osd_draw(msg, (uint64_t)seconds * 1000000);
}
static void osd_draw(const char *msg, uint64_t us)
{
	RBX_LOG("notice: %s", msg);
	ensure_canvases();
	UiCanvas *c = s_osd_cv;
	// (a line wider than the screen drawn smaller)
	const int tw = ui_text_width(1.0f, msg), room = SCREEN_W - 40 - 40;
	const float sc = tw > room ? (float)room / tw : 1.0f;
	const int w = (int)(tw * sc) + 40, h = 36;
	const int x = (SCREEN_W - w) / 2;
	ui_clear(c);
	ui_rect(c, x, 0, w, h, UI_RGBA(0x00, 0x00, 0x00, 0xC8));
	ui_rect(c, x, 0, w, 2, COL_SEL);
	ui_text(c, x + 20, 26, COL_TEXT, sc, msg);
	ui_canvas_move(c, 0, SCREEN_H - h - 16);
	ui_commit(c);
	s_osd_until = rbx_time_us() + us;
	s_osd_on = 1;
}

void rbx_osd_tick(void)
{
	if (s_osd_on && rbx_time_us() > s_osd_until) {
		ui_hide(s_osd_cv);
		s_osd_on = 0;
	}
}

// ---- FPS (box in the game picture's top-right corner; log builds with one decimal) ----
static int s_fps_shown;
static uint64_t s_fps_t0;
static int s_fps_frames;
static float s_fps;
static unsigned s_fps_count; // frames since the box was last drawn
// hidden while the menu is open (it covered Done of the touch layout editor); rbx_fps_tick draws it again
void rbx_fps_hide(void)
{
	if (s_fps_shown && s_fps_cv)
		ui_hide(s_fps_cv);
	s_fps_shown = 0;
}

static uint32_t s_fps_frame_no; // frames shown since the game started (test builds show it)
#ifdef RBX_ENABLE_LOG
static unsigned s_fps_samples, s_fps_nominal_samples;
static uint64_t s_fps_sample_us, s_fps_nominal_us;
#endif
void rbx_fps_reset_frames(void)
{
	s_fps_frame_no = 0;
#ifdef RBX_ENABLE_LOG
	s_fps_samples = s_fps_nominal_samples = 0;
	s_fps_sample_us = s_fps_nominal_us = 0;
#endif
}
void rbx_fps_tick(int ran, float target_hz)
{
	// game frames per second, over the last 0.5 s (a game slower than the display: its own rate, ADR-211)
	const uint64_t now = rbx_time_us();
	if (!s_fps_t0)
		s_fps_t0 = now;
	s_fps_frames += ran > 0 ? ran : 0;   // (the game's frames run, drawn or not)
	s_fps_frame_no += ran > 0 ? (uint32_t)ran : 0;
	if (now - s_fps_t0 >= 500000) {
		s_fps = s_fps_frames * 1000000.0f / (float)(now - s_fps_t0);
#ifdef RBX_ENABLE_LOG
		// Use the same half-second samples and rounding as the release FPS display.
		const uint64_t elapsed = now - s_fps_t0;
		++s_fps_samples;
		s_fps_sample_us += elapsed;
		if ((int)(s_fps + 0.5f) == 60) {
			++s_fps_nominal_samples;
			s_fps_nominal_us += elapsed;
		}
		if (s_fps_samples == 20) {
			RBX_LOG("fps samples: nominal %u/%u, time %llu/%llu us", s_fps_nominal_samples, s_fps_samples,
				(unsigned long long)s_fps_nominal_us, (unsigned long long)s_fps_sample_us);
			s_fps_samples = s_fps_nominal_samples = 0;
			s_fps_sample_us = s_fps_nominal_us = 0;
		}
#endif
		s_fps_frames = 0;
		s_fps_t0 = now;
	}
	if (!g_settings.show_fps) {
		rbx_fps_hide();
		return;
	}
	if (s_fps_shown && ++s_fps_count < 6) // (the box is drawn again every 0.1 s)
		return;
	s_fps_count = 0;
	const int was_shown = s_fps_shown;
	s_fps_shown = 1;
	ensure_canvases();
	UiCanvas *c = s_fps_cv;
	char buf[48];
#ifdef RBX_ENABLE_LOG
	snprintf(buf, sizeof(buf), "%.1f FPS  F%u", (double)s_fps, (unsigned)s_fps_frame_no); // (test builds: with the frame number)
#else
	snprintf(buf, sizeof(buf), T("%d FPS"), (int)(s_fps + 0.5f)); // release builds round (59.8 -> 60)
#endif
	const uint32_t col = s_fps >= (target_hz < 60.0f ? target_hz : 60.0f) - 1.0f ? UI_RGBA(0x60, 0xFF, 0x60, 0xFF) : UI_RGBA(0xFF, 0xC0, 0x40, 0xFF);
	{   // (ADR-181) the same text, colour and place as the box shown: not drawn and sent again (release builds: "60 FPS"
		// most of the time; test builds' frame number changes it every time)
		static char last[48];
		static uint32_t last_col;
		static int last_k[6];
		int k[6] = { 0, 0, SCREEN_W, SCREEN_H, rbx_input_rot, 1 };
		if (!rbx_video_picture_rect(&k[0], &k[1], &k[2], &k[3]))
			k[5] = 0;
		if (was_shown && col == last_col && !strcmp(buf, last) && !memcmp(k, last_k, sizeof(k)))
			return;
		memcpy(last, buf, sizeof(last));
		last_col = col;
		memcpy(last_k, k, sizeof(k));
	}
	int w = ui_text_width(1.0f, buf) + 16;
	if (w > 240)
		w = 240;
	ui_clear(c);
	ui_rect(c, 240 - w, 0, w, 30, UI_RGBA(0x00, 0x00, 0x00, 0xA0));
	ui_text(c, 240 - w + 8, 22, col, 1.0f, buf);
	// flush in the game picture's top-right corner, no margin (the whole screen before the first frame); held upright (Vertical L / R)
	// the reader's top-right corner, turned with the picture (the menu stays as it is)
	int px, py, pw, ph;
	if (!rbx_video_picture_rect(&px, &py, &pw, &ph)) {
		px = py = 0;
		pw = SCREEN_W;
		ph = SCREEN_H;
	}
	int cx, cy;
	if (rbx_input_rot == 90) {
		rbx_video_layer_rot(3, 1);
		cx = px + pw - 32; // (turned: canvas row 0 is the right edge)
		cy = py + ph - 240;
	} else if (rbx_input_rot == 270) {
		rbx_video_layer_rot(3, 3);
		cx = px;
		cy = py;
	} else {
		rbx_video_layer_rot(3, 0);
		cx = px + pw - 240;
		cy = py;
	}
	cx = cx < 0 ? 0 : cx > SCREEN_W - 32 ? SCREEN_W - 32 : cx;
	cy = cy < 0 ? 0 : cy > SCREEN_H - 30 ? SCREEN_H - 30 : cy;
	ui_canvas_move(c, cx, cy);
	ui_commit(c);
}

// ================================ game list ================================
// As RetroArch's: the makers as tabs (L/R), their systems in a column at the left, the system's games at the right;
// Left / Right move the focus between the columns, touch picks any of them and scrolls. SELECT = filter (Playable: games
// with ROMs / All: everything, games without ROMs grey, picking one shows a notice / Favorites). Square = favorite on/off
// (star), Triangle = search, START, PS or the gear button = options (Display, Controls, Refresh ROM list; global
// settings). The cursor starts on the last game; nothing starts on its own
#define COL_GREY     (theme()->grey)
#define COL_GREY_SEL (theme()->grey_sel)
#define MAX_TABS 1024   // (12-05: the Hardware grouping has every board, the ones not ported too)
static rbx_game_found s_found[RBX_GAMES_MAX];
static int s_gl_n;
// the game list's header and footer heights (the UI theme's)
#define GL_HDR  (LT->hdr_h)
#define GL_FOOT (LT->ft_h)
static uint32_t lt_col(rbx_lt_color c);
static const char *lt_value(const rbx_lt_text *e, int g, char *buf, int n);
static uint32_t op_col(uint32_t c, float op)   // (a colour's alpha times an opacity)
{
	if (op >= 1.0f)
		return c;
	return (c & 0xFFFFFFu) | (uint32_t)((float)(c >> 24) * (op < 0.0f ? 0.0f : op) + 0.5f) << 24;
}
static int gl_playable(int i) { return s_found[i].present && s_found[i].supported; }
// (a game of a board not ported yet: game -1, its list entry has "port", the MAME driver; never started)
static int gl_unported(int i) { return s_found[i].game < 0; }
static const char *gl_e_rom(int i);
static const char *gl_set(int i) { return gl_unported(i) ? gl_e_rom(i) : rbx_core_game_set(s_found[i].game); }
// the list's data of a game (gamelist/*.json); NULL with no list: the core's own
static const rbx_list_entry *s_gl_e[RBX_GAMES_MAX];
static const char *gl_e_rom(int i) { return s_gl_e[i] ? s_gl_e[i]->rom : ""; }
static const char *gl_title(int i) { return s_gl_e[i] && s_gl_e[i]->title ? s_gl_e[i]->title : rbx_core_game_title(s_found[i].game); }
// the tab of a game: a board system ("Taito B System") has its own tab, the single-game boards share one
// the list's search (triangle): every word of the text in the ROM name or the title (any order, any case, symbols and
// spaces ignored); its games in one tab of their own
static char s_search[32];
static char s_search_tab[48];

// text folded for the search: lower case letters and digits only (spaces, '-', ':', '&', '.' ... dropped), bytes of
// other scripts (UTF-8) kept; "Sando-R" and "sando r" both fold to "sandor"
static int search_fold(const char *s, char *out, int cap)
{
	int n = 0;
	for (; *s && n < cap - 1; s++) {
		const unsigned char c = (unsigned char)*s;
		if (c >= 'A' && c <= 'Z')
			out[n++] = (char)(c + 32);
		else if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c >= 0x80)
			out[n++] = (char)c;
	}
	out[n] = 0;
	return n;
}
// the search's words (split at spaces), folded; set when the text changes
static char s_search_w[8][32];
static int s_search_nw;
static char s_search_was[32];
static void search_words(void)
{
	if (!strcmp(s_search_was, s_search))
		return;
	snprintf(s_search_was, sizeof(s_search_was), "%s", s_search);
	s_search_nw = 0;
	const char *p = s_search;
	while (*p && s_search_nw < 8) {
		while (*p == ' ')
			p++;
		char w[32];
		int k = 0;
		while (*p && *p != ' ' && k < (int)sizeof(w) - 1)
			w[k++] = *p++;
		w[k] = 0;
		if (search_fold(w, s_search_w[s_search_nw], sizeof(s_search_w[0])) > 0)
			s_search_nw++;
	}
}
// every word of the search in the ROM name or the title (any order, any case, symbols and spaces ignored)
static int search_text_match(const char *set, const char *title)
{
	search_words();
	if (!s_search_nw)
		return 1;
	char a[48], b[192];
	search_fold(set ? set : "", a, sizeof(a));
	search_fold(title ? title : "", b, sizeof(b));
	for (int k = 0; k < s_search_nw; k++)
		if (!strstr(a, s_search_w[k]) && !strstr(b, s_search_w[k]))
			return 0;
	return 1;
}

static int gl_search_match(int i);

// the game's group (the left column) and maker (the tabs: a core module; searching, one tab for the results; grouped by
// anything but the machine, one tab). Each game's groups are found once after a scan (s_gl_key)
static const char *s_gl_key[5][RBX_GAMES_MAX];   // machine, genre, publisher, hardware (the machine with its maker), maker
static unsigned char s_gl_rate[RBX_GAMES_MAX];   // the rating in half stars (ratings.h), 0: none
#define MAX_PUBS 512
static char s_pub[MAX_PUBS][28];
static int s_npub;
// the grouping in use: a layout theme without the systems column has every game of the maker in one list (as All)
// (user 11-29: a theme without the systems column groups too: its group in a bar over the rows, Left / Right another
// group; Settings > Group tabs: Hide = every game in one list, in any theme)
static int gl_group(void)
{
	if (LT->grp_lock)   // (the theme's grouping, fixed: the options' Group row hidden)
		return LT->grp_mode == RBX_GROUP_HARDWARE ? RBX_GROUP_MACHINE : LT->grp_mode;
	return g_settings.list_group == RBX_GROUP_HARDWARE ? RBX_GROUP_MACHINE : g_settings.list_group;
}
// the theme's grouping put in use once when the theme is (at the start, or chosen in Settings > Theme). The user's own
// is kept and comes back with a theme that sets none (user 12-02: the last theme's settings stayed after another)
static void lt_apply_group(void)
{
	static int done_gen = -1;
	static char done_layout[sizeof(g_settings.layout)] = "\x01";   // (none yet: the first call is the app's start)
	if (done_gen == rbx_lt_gen())
		return;
	done_gen = rbx_lt_gen();
	// only when another theme is chosen, not at every start (user 12-07: Board Maker came back as Machine after each
	// restart, Midnight's "group": machine put in use again over the choice saved with that theme in use)
	const int first = done_layout[0] == '\x01';
	const int same = !strcmp(done_layout, g_settings.layout);
	snprintf(done_layout, sizeof(done_layout), "%s", g_settings.layout);
	if (first || same)
		return;
	if (LT->grp_mode >= 0 && !LT->grp_lock) {
		const int gm = LT->grp_mode == RBX_GROUP_HARDWARE ? RBX_GROUP_MACHINE : LT->grp_mode;   // (no Hardware: user 12-05)
		if (g_settings.list_group != gm) {
			if (g_settings.list_group_own < 0)
				g_settings.list_group_own = g_settings.list_group;
			g_settings.list_group = gm;
			rbx_settings_save();
		}
	} else if (LT->grp_mode < 0 && g_settings.list_group_own >= 0) {
		g_settings.list_group = g_settings.list_group_own;
		g_settings.list_group_own = -1;
		rbx_settings_save();
	}
}
static int s_gl_nmk;   // (the maker tabs' count: below)
// the maker tabs' row: more than one maker, and the theme shows it ("tabs": false, e.g. a picture there; L / R still work)
static int gl_tabs(void) { return s_gl_nmk > 1 && LT->tabs; }
// the UI theme's controls: each physical button pressed stands for the actions it was given; the list then reads the
// actions' own (built-in) bits. Buttons given to no action keep their built-in use (the d-pad's moves)
#define VK_PREV_GROUP 0x00080000u   // (actions without a built-in button: bits of their own)
#define VK_NEXT_GROUP 0x00040000u
#define VK_PAGE_UP    0x00020000u
#define VK_PAGE_DOWN  0x00100000u
static uint32_t lt_controls(uint32_t pressed, uint32_t ok, uint32_t back)
{
	static const uint32_t canon_fix[RBX_LT_A_COUNT] = { 0, 0, SCE_CTRL_SQUARE, SCE_CTRL_TRIANGLE, SCE_CTRL_SELECT, SCE_CTRL_START,
		0x20000000u /* FT_INFO */, 0x40000000u /* FT_ABOUT */, SCE_CTRL_LTRIGGER, SCE_CTRL_RTRIGGER, VK_PREV_GROUP, VK_NEXT_GROUP,
		VK_PAGE_UP, VK_PAGE_DOWN };
	uint32_t canon[RBX_LT_A_COUNT], phys[RBX_LT_A_COUNT], cmask = 0, pmask = 0;
	for (int a = 0; a < RBX_LT_A_COUNT; a++) {
		canon[a] = a == RBX_LT_A_PLAY ? ok : a == RBX_LT_A_BACK ? back : canon_fix[a];
		uint32_t m = LT->ctl[a];
		if (m & RBX_LT_K_CONFIRM) m = (m & ~RBX_LT_K_CONFIRM) | ok;
		if (m & RBX_LT_K_CANCEL) m = (m & ~RBX_LT_K_CANCEL) | back;
		phys[a] = m;
		cmask |= canon[a];
		pmask |= m;
	}
	uint32_t out = pressed & ~(cmask | pmask);
	for (int a = 0; a < RBX_LT_A_COUNT; a++)
		if (pressed & phys[a])
			out |= canon[a];
	return out;
}
static int s_lt_input;   // (this frame had a button or a touch: the UI faded over the background snap comes back)
static float s_uif;      // (that fade: 0 the UI shown .. 1 gone)
// the theme's font by its file or its name alone: in the theme's folder, then in ux0:data/rebox/fonts/ (fonts kept once for
// every theme), as written or with .ttf / .otf after it; 0 when none (the system's font then)
static int lt_font_path(const char *name, char *out, int n)
{
	static const char *const ext[3] = { "", ".ttf", ".otf" };
	SceIoStat st;
	for (int d = 0; d < 2; d++)
		for (int e = 0; e < 3; e++) {
			snprintf(out, (size_t)n, "%s%s%s", d ? RBX_DATA_DIR "fonts/" : LT->dir, name, ext[e]);
			if ((d || LT->dir[0]) && sceIoGetstat(out, &st) >= 0 && !SCE_S_ISDIR(st.st_mode))
				return 1;
		}
	return 0;
}
static int lt_objs(void)   // (pictures out of the rows: the snap, box art or marquee objects)
{
	return LT->obj[RBX_LT_O_SNAP].on || LT->obj[RBX_LT_O_BOXART].on || LT->obj[RBX_LT_O_MARQUEE].on || LT->bgs_on;
}
// the media the theme's objects look for: the snap's (video, snap, and its fallback), the box art's and marquee's
static void lt_snap_media(void)
{
	const rbx_lt_obj *so = &LT->obj[RBX_LT_O_SNAP];
	int m[2 + RBX_LT_MEDIA] = { RBX_MEDIA_VIDEO, RBX_MEDIA_SNAP }, nm = 2, ex[2], ne = 0;
	const rbx_lt_obj *src = so->on ? so : &LT->rsnap;   // (the snap object's, else the cursor row's snap)
	for (int i = 0; i < src->nfb; i++)
		m[nm++] = src->fb[i];
	if (LT->obj[RBX_LT_O_BOXART].on)
		ex[ne++] = RBX_MEDIA_BOXART;
	if (LT->obj[RBX_LT_O_MARQUEE].on)
		ex[ne++] = RBX_MEDIA_MARQUEE;
	rbx_snap_media(m, nm, ex, ne);
}
static int gl_bar(void) { return !LT->systems && gl_group() != RBX_GROUP_ALL; }
// no systems column (the list from the theme's x): All, or a theme without the column
static int gl_all(void) { return gl_group() == RBX_GROUP_ALL || !LT->systems; }
#define GB_H 36   // (the group bar's height at the band's top, when the theme does not place it)
// the rows' band: the layout theme's, else from under the header (and the maker tabs, tab_h) to the footer; the group
// bar at its top
// the maker tabs' row: its top (the theme's, else under the header)
#define TAB_Y (LT->tab_y >= 0 ? LT->tab_y : GL_HDR)
static int lt_la0(int tab_h) { return LT->list_h ? LT->list_y : GL_HDR + (LT->tab_y >= 0 ? 0 : tab_h); }
static int lt_la(int tab_h) { return lt_la0(tab_h) + (gl_bar() && !LT->gb_h ? GB_H + 6 : 0); }
static int lt_lb(void) { return LT->list_h ? LT->list_y + LT->list_h : SCREEN_H - GL_FOOT; }
// the board's name without the maker's in front ("Konami TMNT": "TMNT"); Seta's boards have only their maker's name
static const char *board_name(int game)
{
	const char *b = rbx_core_game_board(game), *mk = rbx_module_name(rbx_game_module(game));
	const size_t n = strlen(mk);
	return !strncmp(b, mk, n) && b[n] == ' ' && strcmp(mk, "Seta") ? b + n + 1 : b;
}
// the publisher, without its licensee or partner ("Konami (Centuri license)", "Banpresto / Allumer"): each name once
static const char *pub_name(int game)
{
	char n[28];
	snprintf(n, sizeof(n), "%s", rbx_game_maker(game));
	n[strcspn(n, "(/")] = 0;
	for (int k = (int)strlen(n) - 1; k >= 0 && n[k] == ' '; k--)
		n[k] = 0;
	if (n[0] >= 'a' && n[0] <= 'z')   // ("bootleg")
		n[0] = (char)(n[0] - 32);
	for (int k = 0; k < s_npub; k++)
		if (!strcmp(s_pub[k], n))
			return s_pub[k];
	if (s_npub == MAX_PUBS)
		return "Other";
	memcpy(s_pub[s_npub], n, sizeof(n));
	return s_pub[s_npub++];
}
// The Game Maker grouping (user 12-06): the game's own maker as the tabs (the list entry's publisher, else the core's),
// cleaned as tools/gen_gamelist.py publisher() (no licensee or partner after "(" or "/") and of the common company words
// ("Taito Corporation", "Data East USA", "Alpha Denshi Co.": Taito, Data East, Alpha Denshi), case ignored. A maker with
// fewer than GM_MIN games under the filter goes in one "Others" tab (hundreds of tabs otherwise: 571 makers in the lists,
// 12-06); more than MAX_MAKERS - 1 makers left: the fewest-games bar raised until they fit
#define GM_MAX 1024
#define GM_MIN 3
#define GM_BASE 0x10000               // (gl_maker's ids: GM_BASE + the maker's index; above the modules' and the lists' tabs)
#define GM_OTHERS (GM_BASE + GM_MAX)  // (the "Others" tab)
static char s_gm_nm[GM_MAX][32];
static int s_gm_n, s_gm_cnt[GM_MAX];
static unsigned char s_gm_small[GM_MAX];   // (gl_build: under the bar, in Others)
static short s_gl_gm[RBX_GAMES_MAX];       // each game's maker (-1: none, in Others)
static short s_gm_hash[2 * GM_MAX];
static void gm_clean(const char *src, char *n, size_t sz)
{
	static const char *const suf[] = { " corporation", " corp", " co", " ltd", " inc", " k.k", " u.s.a", " usa", " of america",
		" america", " europe", " japan", " gmbh", " s.a", " s.l", " s.r.l", " srl", " games" };
	snprintf(n, sz, "%s", src ? src : "");
	n[strcspn(n, "(/")] = 0;
	for (int again = 1; again;) {
		again = 0;
		size_t l = strlen(n);
		while (l && (n[l - 1] == ' ' || n[l - 1] == ',' || n[l - 1] == '.' || n[l - 1] == '?' || n[l - 1] == '>'))
			n[--l] = 0;
		for (size_t k = 0; k < sizeof(suf) / sizeof(suf[0]); k++) {
			const size_t ls = strlen(suf[k]);
			if (l > ls && !strcasecmp(n + l - ls, suf[k])) {
				n[l - ls] = 0;
				again = 1;
				break;
			}
		}
	}
	const char *b = n;
	while (*b == ' ' || *b == '<')   // ("<unknown>")
		b++;
	if (!*b)
		b = "Unknown";
	memmove(n, b, strlen(b) + 1);
	if (n[0] >= 'a' && n[0] <= 'z')
		n[0] = (char)(n[0] - 32);
}
static int gm_index(const char *pub)
{
	char n[32];
	gm_clean(pub, n, sizeof(n));
	unsigned h = 2166136261u;
	for (const char *q = n; *q; q++)
		h = (h ^ (unsigned char)(*q >= 'A' && *q <= 'Z' ? *q + 32 : *q)) * 16777619u;
	h &= 2 * GM_MAX - 1;
	int k;
	while ((k = s_gm_hash[h]) >= 0 && strcasecmp(s_gm_nm[k], n))
		h = (h + 1) & (2 * GM_MAX - 1);
	if (k >= 0)
		return k;
	if (s_gm_n >= GM_MAX)
		return -1;
	memcpy(s_gm_nm[s_gm_n], n, sizeof(n));
	s_gm_hash[h] = (short)s_gm_n;
	return s_gm_n++;
}
// board names more than one maker has (user 12-05: "Classic", "Standalone", and any name a list gives: the lists' names
// are the user's to change): shown "name (maker)" under the Machine grouping. Case ignored
#define BD_HASH 8192
static struct { const char *nm; int mk; unsigned char dup; } s_bd[BD_HASH];
static unsigned bd_slot(const char *nm)
{
	unsigned h = 2166136261u;
	for (const char *q = nm; *q; q++)
		h = (h ^ (unsigned char)(*q >= 'A' && *q <= 'Z' ? *q + 32 : *q)) * 16777619u;
	h &= BD_HASH - 1;
	while (s_bd[h].nm && strcasecmp(s_bd[h].nm, nm))
		h = (h + 1) & (BD_HASH - 1);
	return h;
}
static void bd_build(void)
{
	memset(s_bd, 0, sizeof(s_bd));
	int used = 0;
	for (int i = 0; i < s_gl_n; i++) {
		const char *nm = s_gl_key[0][i];
		if (!nm)
			continue;
		const int mk = s_gl_e[i] ? s_gl_e[i]->tab : rbx_game_module(s_found[i].game);
		const unsigned h = bd_slot(nm);
		if (!s_bd[h].nm) {
			if (used >= BD_HASH * 3 / 4)
				continue;
			used++;
			s_bd[h].nm = nm;
			s_bd[h].mk = mk;
		} else if (s_bd[h].mk != mk)
			s_bd[h].dup = 1;
	}
}
static int bd_dup(const char *nm) { return nm && s_bd[bd_slot(nm)].dup; }
static void gl_keys(void)
{
	s_npub = 0;
	s_gm_n = 0;
	memset(s_gm_hash, 0xff, sizeof(s_gm_hash));
	for (int i = 0; i < s_gl_n; i++) {
		const int g = s_found[i].game;
		const rbx_list_entry *e = s_gl_e[i];
		// (a ported game whose list entry still says "port", a list made before its board was ported: the core's
		// board, not the MAME driver's name, ADR-430)
		const int eb = e && e->board && (!e->port || g < 0);
		s_gl_key[0][i] = eb ? e->board : board_name(g);
		s_gl_key[1][i] = e && e->genre ? e->genre : "Other";
		s_gl_key[2][i] = e && e->publisher ? e->publisher : pub_name(g);
		s_gl_key[3][i] = eb ? e->board : rbx_core_game_board(g);
		s_gl_key[4][i] = e && rbx_gamelist_tabs() ? rbx_gamelist_tab(e->tab) : rbx_module_name(rbx_game_module(g));
		s_gl_gm[i] = (short)gm_index(e && e->publisher ? e->publisher : g >= 0 ? rbx_game_maker(g) : NULL);
		s_gl_rate[i] = (unsigned char)rbx_rating(gl_set(i));
	}
	bd_build();
}
static const char *gl_board(int i)
{
	if (s_search[0])
		return gl_unported(i) ? rbx_gamelist_tab(s_gl_e[i]->tab) : rbx_module_name(rbx_game_module(s_found[i].game));
	switch (gl_group()) {
	case RBX_GROUP_YEAR: return s_gl_e[i] && s_gl_e[i]->year ? s_gl_e[i]->year : gl_unported(i) ? "" : rbx_game_year(s_found[i].game);
	case RBX_GROUP_GENRE: return s_gl_key[1][i];
	case RBX_GROUP_RATING: return s_gl_rate[i] ? rbx_rating_text(s_gl_rate[i]) : "Not rated";
	case RBX_GROUP_PUBLISHER: return s_gl_key[2][i];
	case RBX_GROUP_ALL: return "All";
	case RBX_GROUP_HARDWARE: return s_gl_key[3][i];
	case RBX_GROUP_MAKER: return s_gl_key[4][i];
	default: return s_gl_key[0][i];   // (Machine, and Game Maker: the boards under the tabs)
	}
}
static int gl_maker(int i)
{
	if (s_search[0])
		return -1;
	if (gl_group() == RBX_GROUP_GMAKER) {
		const int k = s_gl_gm[i];
		return k < 0 || s_gm_small[k] ? GM_OTHERS : GM_BASE + k;
	}
	if (gl_group() != RBX_GROUP_MACHINE)
		return -3;
	return s_gl_e[i] ? s_gl_e[i]->tab : rbx_game_module(s_found[i].game);
}
static const char *const s_gl_filter_name[RBX_LIST_FILTER_COUNT] = { "Playable", "All", "Favorites" };

// games visible under the current filter
static unsigned char s_gl_clone[RBX_GAMES_MAX];   // (gl_scan: a clone whose parent is in the list)
static int gl_visible(int i)
{
	if (g_settings.list_clones && s_gl_clone[i])   // (Clones: Hide, the search too)
		return 0;
	if (s_search[0] && !gl_search_match(i))
		return 0;
	if (g_settings.list_filter == RBX_LIST_ALL)
		return 1;
	if (g_settings.list_filter == RBX_LIST_FAVORITES)
		return rbx_fav_is(gl_set(i));
	return gl_playable(i);
}
static int s_ft_n, s_ft_y0, s_ft_y1, s_ft_x0[RBX_LT_BUTTONS + 2], s_ft_x1[RBX_LT_BUTTONS + 2]; // the footer's buttons on the screen (touch), and their pad keys
// the footer button at (x, y) on the screen (-1: none); its row a little taller for a finger
static int ft_at(int x, int y)
{
	if (y < s_ft_y0 - 6 || y >= s_ft_y1 + 6)
		return -1;
	for (int k = 0; k < s_ft_n; k++)
		if (x >= s_ft_x0[k] && x < s_ft_x1[k])
			return k;
	return -1;
}
static uint32_t s_ft_key[RBX_LT_BUTTONS + 2];
#define FT_ABOUT 0x40000000u   // (the About button: touch only, no pad key)
#define FT_INFO  0x20000000u   // (the Info button: touch only)

static const char *s_gl_tabs[MAX_TABS];
// two groups' order (the column, the bar, L/R and the group window alike): Year by year, oldest first, a year not
// known last; the others by name A-Z
static int gl_tab_cmp(const char *na, const char *nb)
{
	if (gl_group() == RBX_GROUP_RATING) {   // (best first, "Not rated" last)
		const int ra = na[0] >= '0' && na[0] <= '9' ? (int)(atof(na) * 2.0f + 0.5f) : 0;
		const int rb = nb[0] >= '0' && nb[0] <= '9' ? (int)(atof(nb) * 2.0f + 0.5f) : 0;
		if (ra != rb)
			return ra > rb ? -1 : 1;
	}
	if (gl_group() == RBX_GROUP_YEAR) {
		const int ya = atoi(na), yb = atoi(nb);
		if ((ya > 0) != (yb > 0))
			return ya > 0 ? -1 : 1;
		if (ya != yb)
			return ya < yb ? -1 : 1;
	}
	return strcasecmp(na, nb);
}
static int gl_search_match(int i)
{
	return search_text_match(gl_set(i), gl_title(i));
}

// The list (as RetroArch's): the makers as tabs (L/R), their systems in the left column, the system's games on the
// right; Left / Right move the focus between the two columns (s_gl_col)
#define MAX_MAKERS 100   // (the Game Maker grouping's tabs at most, Others among them)
static int s_gl_mk[MAX_MAKERS], s_gl_mkc;   // the tabs (module index; -1: the search results), the current one
static int s_gl_ntabs, s_gl_tab, s_gl_nvis;           // the systems of the current maker (s_gl_tabs), the current one
static int s_gl_col = 1;                              // focus: 0 the systems, 1 the games
static int s_tab_x0[MAX_MAKERS], s_tab_x1[MAX_MAKERS];   // the maker tabs on the screen (touch)
// the maker tab row slid left by s_tab_cur pixels, gliding to s_tab_tgt (a finger drags it; a new current tab out of
// view brings it in)
static float s_tab_cur, s_tab_tgt, s_tab_max;   // (s_tab_max: the row's widest slide, from its last drawing)
static float s_tab_vel;   // the tab row's flick: px a frame after the finger left (it goes on, slowing down, as the games)
static int s_tab_last = -1;
// the groupings with maker tabs: Machine (the boards' makers) and Game Maker (the games')
static int gl_tabbed(void) { return gl_group() == RBX_GROUP_MACHINE || gl_group() == RBX_GROUP_GMAKER; }
static const char *maker_label(int m)
{
	if (m == -3)
		return s_group_name[gl_group()];
	if (m >= GM_BASE)
		return m - GM_BASE < s_gm_n ? s_gm_nm[m - GM_BASE] : "Others";
	return m < 0 ? s_search_tab : rbx_gamelist_tabs() ? rbx_gamelist_tab(m) : rbx_module_name(m);
}
// two maker tabs' order: by name, the Game Maker grouping's "Others" last
static int mk_cmp(int a, int b)
{
	if ((a == GM_OTHERS) != (b == GM_OTHERS))
		return a == GM_OTHERS ? 1 : -1;
	return strcasecmp(maker_label(a), maker_label(b));
}
// a system's name as shown: under the Machine grouping a name more than one maker has gets its maker (bd_dup) where no
// maker tab on the screen says it (user 12-05: the group window with every maker's boards, a theme without the tabs);
// mk = the maker's id (s_gl_mk[...]); tabbed: shown under the maker tabs
static const char *sys_label(const char *nm, int mk, int tabbed, char *buf, size_t n)
{
	if (!nm)
		return "";
	if ((tabbed && gl_tabs()) || gl_group() != RBX_GROUP_MACHINE || mk < 0 || !bd_dup(nm))
		return T(nm);
	snprintf(buf, n, "%s (%s)", T(nm), T(maker_label(mk)));
	return buf;
}
// the game last chosen in each system (back there: at it again)
static struct { const char *sys; int mk, game; } s_gl_last[32];
static void gl_last_set(int game)
{
	const char *sys = gl_board(game);
	const int mk = gl_maker(game);
	int k = 0;
	while (k < 32 && s_gl_last[k].sys && !(s_gl_last[k].mk == mk && !strcmp(s_gl_last[k].sys, sys)))
		k++;
	if (k < 32) {
		s_gl_last[k].sys = sys;
		s_gl_last[k].mk = mk;
		s_gl_last[k].game = game;
	}
}
static int gl_last_get(int mk, const char *sys)
{
	for (int k = 0; k < 32 && s_gl_last[k].sys; k++)
		if (s_gl_last[k].mk == mk && !strcmp(s_gl_last[k].sys, sys))
			return gl_visible(s_gl_last[k].game) ? s_gl_last[k].game : -1;
	return -1;
}

static int cmp_title(const void *a, const void *b)
{
	const int x = *(const int *)a, y = *(const int *)b, c = strcasecmp(gl_title(x), gl_title(y));
	if (g_settings.list_sort == RBX_SORT_RATING && s_gl_rate[x] != s_gl_rate[y])
		return s_gl_rate[x] > s_gl_rate[y] ? -1 : 1;   // (best first, then by name A-Z)
	return (g_settings.list_sort == RBX_SORT_ZA ? -1 : 1) * (c ? c : x - y);   // (Settings: Z to A)
}

// a system's slot in s_gl_tabs by its name (the build's hash: a maker with the boards not ported yet has hundreds)
#define SYS_HASH 4096
static short s_sys_hash[SYS_HASH];
static unsigned sys_hash(const char *n)
{
	unsigned h = 2166136261u;
	while (*n)
		h = (h ^ (unsigned char)*n++) * 16777619u;
	return h & (SYS_HASH - 1);
}

// the current system's games in idx, at want or the game last chosen there
static int gl_fill(int *idx, int want, int *sel)
{
	const int m = s_gl_nmk ? s_gl_mk[s_gl_mkc] : -2;
	if (want < 0 && s_gl_ntabs)
		want = gl_last_get(m, s_gl_tabs[s_gl_tab]);
	int n = 0;
	*sel = 0;
	for (int i = 0; i < s_gl_n && s_gl_ntabs; i++) {
		if (!gl_visible(i) || gl_maker(i) != m || strcmp(gl_board(i), s_gl_tabs[s_gl_tab]))
			continue;
		idx[n++] = i;
	}
	// (A-Z by title, also within a system: user 11-12. A sort, not insertion: a system of single-game boards has hundreds;
	// the same order, the list index breaking ties as the stable insertion did)
	qsort(idx, (size_t)n, sizeof(idx[0]), cmp_title);
	for (int k = 0; k < n; k++)
		if (idx[k] == want)
			*sel = k;
	return n;
}

// Rebuild the makers and systems from the games matching the filter and move to the maker / system / position of want
// (list index, may be -1: the maker and system kept). The current system's games go in idx
static int gl_build(int *idx, int want, int *sel)
{
	const int cur_mk = s_gl_mkc < s_gl_nmk ? s_gl_mk[s_gl_mkc] : -2;
	const char *cur = s_gl_tab < s_gl_ntabs ? s_gl_tabs[s_gl_tab] : NULL;
	if (want >= 0 && !gl_visible(want))
		want = -1;
	s_gl_nmk = 0;
	s_gl_nvis = 0;
	if (gl_group() == RBX_GROUP_GMAKER && !s_search[0]) {   // (the makers with few games under the filter: Others)
		memset(s_gm_cnt, 0, sizeof(s_gm_cnt));
		for (int i = 0; i < s_gl_n; i++)
			if (s_gl_gm[i] >= 0 && gl_visible(i))
				s_gm_cnt[s_gl_gm[i]]++;
		for (int min = GM_MIN;; min++) {
			int tabs = 0;
			for (int k = 0; k < s_gm_n; k++)
				tabs += (s_gm_small[k] = s_gm_cnt[k] < min) == 0;
			if (tabs < MAX_MAKERS)
				break;
		}
	}
	for (int i = 0; i < s_gl_n; i++) {
		if (!gl_visible(i))
			continue;
		s_gl_nvis++;
		const int m = gl_maker(i);
		int t = 0;
		while (t < s_gl_nmk && s_gl_mk[t] != m)
			t++;
		if (t == s_gl_nmk && s_gl_nmk < MAX_MAKERS)
			s_gl_mk[s_gl_nmk++] = m;
	}
	for (int a = 1; a < s_gl_nmk; a++)   // (the maker tabs by name, user 11-12)
		for (int b = a; b > 0 && mk_cmp(s_gl_mk[b], s_gl_mk[b - 1]) < 0; b--) {
			const int k = s_gl_mk[b];
			s_gl_mk[b] = s_gl_mk[b - 1];
			s_gl_mk[b - 1] = k;
		}
	s_gl_mkc = 0;
	const int mk = want >= 0 ? gl_maker(want) : cur_mk;
	for (int t = 0; t < s_gl_nmk; t++)
		if (s_gl_mk[t] == mk)
			s_gl_mkc = t;
	const int m = s_gl_nmk ? s_gl_mk[s_gl_mkc] : -2;
	s_gl_ntabs = 0;
	// the systems, and their first and latest years, in one pass (it was a pass over every game for each system: 0.1 to
	// 0.35 s a tab change once the boards not ported yet made hundreds of systems, 11-22)
	static int y0s[MAX_TABS], y1s[MAX_TABS];
	memset(s_sys_hash, 0xff, sizeof(s_sys_hash));
	for (int i = 0; i < s_gl_n; i++) {
		if (!gl_visible(i) || gl_maker(i) != m)
			continue;
		const char *bd = gl_board(i);
		unsigned h = sys_hash(bd);
		int t;
		while ((t = s_sys_hash[h]) >= 0 && strcmp(s_gl_tabs[t], bd) != 0)
			h = (h + 1) & (SYS_HASH - 1);
		if (t < 0) {
			if (s_gl_ntabs >= MAX_TABS || s_gl_ntabs >= SYS_HASH / 2)
				continue;
			t = s_gl_ntabs++;
			s_gl_tabs[t] = bd;
			s_sys_hash[h] = (short)t;
			y0s[t] = 9999;
			y1s[t] = 0;
		}
		int y = atoi(s_gl_e[i] && s_gl_e[i]->year ? s_gl_e[i]->year : gl_unported(i) ? "" : rbx_game_year(s_found[i].game));
		if (y > 0 && y < 1000)
			y *= 10;   // ("198?": the 1980s)
		if (y && y < y0s[t]) y0s[t] = y;
		if (y > y1s[t]) y1s[t] = y;
	}
	if (gl_group() != RBX_GROUP_ALL) {   // (user 12-06: the column, the bar and L/R in the group window's order:
		// names A-Z, years oldest first with a year not known last, as gpk_cmp_key)
		for (int a = 1; a < s_gl_ntabs; a++)
			for (int b = a; b > 0 && gl_tab_cmp(s_gl_tabs[b], s_gl_tabs[b - 1]) < 0; b--) {
				const char *nm = s_gl_tabs[b];
				s_gl_tabs[b] = s_gl_tabs[b - 1];
				s_gl_tabs[b - 1] = nm;
			}
	} else {	// the systems newest first: by the year their first game came out (the latest game's for a tie)
		static int key[MAX_TABS];
		for (int t = 0; t < s_gl_ntabs; t++) {
			const int y0 = y0s[t], y1 = y1s[t];
			// (the groups of single-game boards, Standalone then Classic, last)
			const int last = !strcmp(s_gl_tabs[t], "Standalone") ? 1 : !strcmp(s_gl_tabs[t], "Classic") ? 2 : 0;
			key[t] = last * 100000000 + (9999 - y0) * 10000 + (9999 - y1);
		}
		for (int a = 1; a < s_gl_ntabs; a++)   // (insertion sort: a few hundred systems at most, once a build)
			for (int b = a; b > 0 && key[b] < key[b - 1]; b--) {
				const int k = key[b];
				key[b] = key[b - 1];
				key[b - 1] = k;
				const char *nm = s_gl_tabs[b];
				s_gl_tabs[b] = s_gl_tabs[b - 1];
				s_gl_tabs[b - 1] = nm;
			}
	}
	s_gl_tab = 0;
	if (gl_all())
		s_gl_col = 1;
	const char *tb = want >= 0 ? gl_board(want) : cur;
	for (int t = 0; tb && t < s_gl_ntabs; t++)
		if (!strcmp(s_gl_tabs[t], tb))
			s_gl_tab = t;
	return gl_fill(idx, want, sel);
}
// another maker tab / system (the system's games, at the game last chosen there)
static int gl_goto(int *idx, int *sel, int mkc, int tab)
{
	if (mkc != s_gl_mkc) {
		s_gl_mkc = mkc;
		s_gl_tab = 0;
		s_gl_ntabs = 0;   // (the new maker's systems: its first)
		return gl_build(idx, -1, sel);
	}
	s_gl_tab = tab;   // (another system of the same maker: the columns stay, only its games are found)
	return gl_fill(idx, -1, sel);
}

// the clones the list's Clones: Hide leaves out: a built-in game with a parent set (MAME's cloneof) that is in the list
// too (a clone whose parent is not listed stays: it would be gone altogether). Not a user's set (ADR-235: its list
// "parent" is the game it is made from, it is the user's own choice) nor a game of a board not ported yet (the list
// gives no parent for those). The parents found by a hash of the listed sets' names
#define CLONE_HASH 32768   // (a power of two over RBX_GAMES_MAX)
static unsigned clone_hash(const char *n)   // (FNV-1a, as sys_hash, all its bits)
{
	unsigned h = 2166136261u;
	while (*n)
		h = (h ^ (unsigned char)*n++) * 16777619u;
	return h & (CLONE_HASH - 1);
}
static void gl_mark_clones(void)
{
	static short slot[CLONE_HASH];   // listed game + 1, 0 = empty
	memset(slot, 0, sizeof(slot));
	memset(s_gl_clone, 0, sizeof(s_gl_clone));
	for (int i = 0; i < s_gl_n; i++) {
		unsigned h = clone_hash(gl_set(i));   // (the same set twice: the first kept)
		while (slot[h] && strcmp(gl_set(slot[h] - 1), gl_set(i)))
			h = (h + 1) & (CLONE_HASH - 1);
		if (!slot[h])
			slot[h] = (short)(i + 1);
	}
	for (int i = 0; i < s_gl_n; i++) {
		if (gl_unported(i) || (s_gl_e[i] && s_gl_e[i]->parent))
			continue;
		const char *p = rbx_core_game_parent(s_found[i].game);
		if (!p || !p[0])
			continue;
		unsigned h = clone_hash(p);
		while (slot[h] && strcmp(gl_set(slot[h] - 1), p))
			h = (h + 1) & (CLONE_HASH - 1);
		s_gl_clone[i] = slot[h] != 0;
	}
}

// a game the list leaves out as a clone (Clones: Hide): its parent instead (the cursor there), else the game
static int gl_unclone(int i)
{
	if (i < 0 || i >= s_gl_n || !g_settings.list_clones || !s_gl_clone[i])
		return i;
	const char *p = rbx_core_game_parent(s_found[i].game);
	for (int k = 0; p && k < s_gl_n; k++)
		if (!strcmp(gl_set(k), p))
			return k;
	return i;
}

// the listed games and which ROM zips are in the ROM folders (start, and Refresh ROM list: ROMs copied while the app
// runs). Returns the games that can run
#ifdef RBX_ENABLE_LOG
#include "zip.h"
// (log builds, ux0:data/rebox/zipbench: the first 300 zips of the first ROM folder opened as a merged set's check does,
// each step timed: issue #31, a first start of 20 minutes with a merged set)
static void zip_bench(const char *dir)
{
	SceIoStat st;
	if (sceIoGetstat(RBX_DATA_DIR "zipbench", &st) < 0)
		return;
	sceIoRemove(RBX_DATA_DIR "zipbench");
	static char names[300][64];
	int n = 0;
	const SceUID d = sceIoDopen(dir);
	SceIoDirent e;
	while (d >= 0 && n < 300 && sceIoDread(d, &e) > 0)
		if (strstr(e.d_name, ".zip"))
			snprintf(names[n++], sizeof(names[0]), "%s", e.d_name);
	if (d >= 0)
		sceIoDclose(d);
	char p[512];
	uint64_t t0 = sceKernelGetProcessTimeWide();
	for (int i = 0; i < n; i++) {
		snprintf(p, sizeof(p), "%s%s", dir, names[n - 1 - i]);
		sceIoGetstat(p, &st);
	}
	uint64_t t1 = sceKernelGetProcessTimeWide();
	for (int i = 0; i < n; i++) {
		snprintf(p, sizeof(p), "%s%s", dir, names[i]);
		FILE *f = fopen(p, "rb");
		if (f)
			fclose(f);
	}
	uint64_t t2 = sceKernelGetProcessTimeWide();
	int entries = 0;
	for (int i = 0; i < n; i++) {
		snprintf(p, sizeof(p), "%s%s", dir, names[(i * 7) % n]);
		rbx_zip *z = rbx_zip_open(p);
		if (z) {
			entries += rbx_zip_count(z);
			rbx_zip_close(z);
		}
	}
	uint64_t t3 = sceKernelGetProcessTimeWide();
	RBX_LOG("zipbench: %d zips in %s: stat %.2f ms, fopen %.2f ms, rbx_zip_open %.2f ms each (%d entries)", n, dir,
		(t1 - t0) / 1000.0 / (n ? n : 1), (t2 - t1) / 1000.0 / (n ? n : 1), (t3 - t2) / 1000.0 / (n ? n : 1), entries);
}
#endif
static int gl_scan(const char *const *dirs, int ndirs)
{
#ifdef RBX_ENABLE_LOG
	if (ndirs > 0)
		zip_bench(dirs[0]);
#endif
	int present = 0;
	const uint64_t s0 = sceKernelGetProcessTimeWide();
	static rbx_game_found *kept;   // (a cancelled scan: the list as it was, put back)
	const int n0 = s_gl_n;
	kept = s_sp_cancel && n0 > 0 ? (rbx_game_found *)malloc(sizeof(rbx_game_found) * (size_t)n0) : NULL;
	if (kept)
		memcpy(kept, s_found, sizeof(rbx_game_found) * (size_t)n0);
	const int sn = rbx_games_scan(dirs, ndirs, s_found, RBX_GAMES_MAX, &present);
	RBX_LOG("games: scan %u ms%s", (unsigned)((sceKernelGetProcessTimeWide() - s0) / 1000), sn == -2 ? " (cancelled)" : "");
	if (sn == -2 && kept) {
		memcpy(s_found, kept, sizeof(rbx_game_found) * (size_t)n0);
		free(kept);
		return -1;
	}
	free(kept);
	s_gl_n = sn < 0 ? 0 : sn;
	{	// only the games of the boards that run, and with a list only those it names
		const int listed = rbx_gamelist_load();
		int m = 0;
		for (int i = 0; i < s_gl_n; i++) {
			const rbx_list_entry *e = listed ? rbx_gamelist_find(rbx_core_game_set(s_found[i].game)) : NULL;
			if (!s_found[i].supported || (listed && !e))
				continue;
			s_gl_e[m] = e;
			if (m != i)
				s_found[m] = s_found[i];
			m++;
		}
		s_gl_n = m;
		// the games of the boards not ported yet (user 11-20): every list entry with "port", greyed and never started.
		// Not an entry a ported game took above (ADR-430: a list made before its board was ported, user 12-06: Point
		// Blank 2 listed twice, the game and its grey "not ported" row)
		unsigned char *taken = listed ? (unsigned char *)calloc((size_t)rbx_gamelist_count(), 1) : NULL;
		const rbx_list_entry *e0 = rbx_gamelist_at(0);
		for (int i = 0; taken && i < s_gl_n; i++)
			if (s_gl_e[i] && s_gl_e[i]->port)
				taken[s_gl_e[i] - e0] = 1;
		for (int k = 0; listed && k < rbx_gamelist_count() && s_gl_n < RBX_GAMES_MAX; k++) {
			const rbx_list_entry *e = rbx_gamelist_at(k);
			if (!e->port || (taken && taken[k]))
				continue;
			memset(&s_found[s_gl_n], 0, sizeof(s_found[0]));
			s_found[s_gl_n].game = -1;
			s_gl_e[s_gl_n++] = e;
		}
		free(taken);
	}
	gl_mark_clones();
	int nplay = 0;
	for (int i = 0; i < s_gl_n; i++)
		nplay += gl_playable(i);
	rbx_ratings_load();
	gl_keys();
	RBX_LOG("games: %d supported, %d with ROM", s_gl_n, nplay);
	return nplay;
}

// one row of the game list (title at x + 48): the selected one with a soft shadow below, a bar and the blinking focus
// outline; favourites get a star; off = how far a long title has scrolled.
// selected: 0 no, 1 the focus (blinks), 2 the focus under an open window (steady outline), 3 the bar only (the focus
// placed by the caller), 4 the bar without its shadow (the focus in the systems column)
// the focus bar (the UI theme's colour, corners, border, glow): its shadow unless the other column has the focus (4); 1: the
// blinking glow, 2: a steady outline, 3: the bar only (the caller places the glow)
static void foc_bar(UiCanvas *c, int x, int y, int w, int h, int selected)
{
	const int r = LT->foc_radius;
	if (selected != 4 && LT->foc_shadow) {
		rrect(c, x, y + 3, w, h, r, theme()->shade);   // shadow (below only)
		rrect(c, x + 1, y + 5, w - 2, h, r, (theme()->shade & 0xFFFFFFu) | 0x20000000u);
	}
	const uint32_t fill = lt_col(LT->foc_fill);
	rrect(c, x, y, w, h, r, LT->foc_alpha >= 0 ? (fill & 0xFFFFFFu) | (uint32_t)LT->foc_alpha << 24 : fill);
	if (LT->foc_border.kind != RBX_LT_C_NONE)
		rrect_outline(c, x, y, w, h, r, 2, lt_col(LT->foc_border));
	if (selected == 2)
		rrect_outline(c, x, y, w, h, r, 2, COL_FOCUS_STILL);
	else if (selected == 1 && LT->foc_glow)
		focus_at(c, x, y, w, h);
}
// a pill of the UI theme (the footer's buttons, the group bar, a pill tab): its fill, a light top half, its edge
static void lt_pill(UiCanvas *c, int x, int y, int w, int h)
{
	const int r = LT->pill.radius < 0 ? h / 2 : LT->pill.radius;
	const float op = LT->pill.op;
	rrect(c, x, y, w, h, r, op_col(lt_col(LT->pill.fill), op));
	if (LT->pill.radius < 0)   // (the built-in glass: a faint light top half)
		rrect(c, x + 1, y + 1, w - 2, h / 2 - 1, r - 1, op_col(UI_RGBA(0xFF, 0xFF, 0xFF, 0x0C), op));
	if (LT->pill.border_w > 0 && LT->pill.border.kind != RBX_LT_C_NONE)
		rrect_outline(c, x, y, w, h, r, LT->pill.border_w, op_col(lt_col(LT->pill.border), op));
}
// the button given to a list action by the UI theme ("controls"), as the footer shows it: a face button's glyph or the
// button's name; "" with none
static const char *act_key(int a)
{
	static const struct { uint32_t b; const char *s; } names[] = { { SCE_CTRL_TRIANGLE, G_TRI }, { SCE_CTRL_SQUARE, G_SQU },
		{ SCE_CTRL_SELECT, KB "SELECT" KE }, { SCE_CTRL_START, KB "START" KE }, { SCE_CTRL_LTRIGGER, KB "L" KE },
		{ SCE_CTRL_RTRIGGER, KB "R" KE }, { SCE_CTRL_UP, KB "Up" KE }, { SCE_CTRL_DOWN, KB "Down" KE },
		{ SCE_CTRL_LEFT, KB "Left" KE }, { SCE_CTRL_RIGHT, KB "Right" KE }, { RBX_LT_K_RS_UP, KB "RS Up" KE },
		{ RBX_LT_K_RS_DOWN, KB "RS Down" KE }, { RBX_LT_K_RS_LEFT, KB "RS Left" KE }, { RBX_LT_K_RS_RIGHT, KB "RS Right" KE } };
	const uint32_t m = a >= 0 && a < RBX_LT_A_COUNT ? LT->ctl[a] : 0;
	for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); i++)
		if (m & names[i].b)
			return names[i].s;
	return "";
}
// a footer button's text: the theme's label for the word (after the key), else the translation of the whole
static void ft_text(char *out, size_t n, const char *fmt, const char *word, const char *key)
{
	const char *l = rbx_lt_label(word);
	if (!key[0])   // (no button given: the word alone)
		snprintf(out, n, "%s", l ? l : T(word));
	else if (l)
		snprintf(out, n, "%s  %s", key, l);
	else
		snprintf(out, n, T(fmt), key);
}
// a row's title as drawn (in capitals when the theme wants them; up: the buffer for those)
static const char *gl_row_title(int g, char *up, size_t n)
{
	const char *title = gl_title(g);
	if (!LT->row_upper)
		return title;
	size_t k = 0;
	for (; title[k] && k < n - 1; k++)
		up[k] = (char)((unsigned char)title[k] < 128 ? toupper((unsigned char)title[k]) : title[k]);
	up[k] = 0;
	return up;
}
// where a row's title is drawn, x0 to its clip x1: the theme's indent, after a favourite's star, before the play mark of
// the cursor bar and the bar's inset (the marquee scrolls a title wider than that)
static void gl_row_span(int px, int w, int g, int selected, int *x0, int *x1)
{
	const int in = LT->row_inset;
	*x1 = px + w - 2 * in;
	if (selected && LT->foc_arrow)
		*x1 = px + w - in - (GL_BAR - 6) - 3 - 8;
	*x0 = px + LT->row_indent + (LT->star && rbx_fav_is(gl_set(g)) ? 22 : 0);
}
static void gl_row(UiCanvas *c, int px, int w, int ty, int g, int selected, int off)
{
	const int okg = gl_playable(g);
	const uint32_t col = selected ? (okg ? COL_TEXT : COL_GREY_SEL) : (okg ? lt_col(LT->row_color) : COL_GREY);
	const int in = LT->row_inset, tx = px + LT->row_indent, by = ty - 7 - (GL_BAR) / 2;
	if (LT->row_sep.kind != RBX_LT_C_NONE && !selected)   // (the line under the row, the theme's)
		ui_rect(c, px + in, ty - 7 + GL_LINE / 2, w - 2 * in, 1, lt_col(LT->row_sep));
	if (selected)
		foc_bar(c, px + in, by, w - 2 * in, GL_BAR, selected);   // (bar centred on the text)
	int tx2, clip1;
	gl_row_span(px, w, g, selected, &tx2, &clip1);
	if (selected && LT->foc_arrow) {   // (a play mark at the bar's right end, the theme's; the title cut before it)
		const int s = GL_BAR - 6, ax = px + w - in - s - 3, ay = by + 3;
		rrect(c, ax, ay, s, s, s / 4, UI_RGBA(0x10, 0x30, 0x90, 0xFF));
		rrect_outline(c, ax, ay, s, s, s / 4, 2, UI_RGBA(0xC0, 0xE8, 0xFF, 0xFF));
		const float cx = (float)ax + s * 0.42f, cy = (float)ay + s * 0.5f, r = s * 0.28f;
		for (int k = 0; k <= (int)(r * 2.0f); k++) {   // (a triangle pointing right, column by column)
			const float hh = r * (1.0f - (float)k / (r * 2.0f));
			ui_rect(c, (int)(cx - r * 0.6f) + k, (int)(cy - hh), 1, (int)(2.0f * hh) + 1, UI_RGBA(0xFF, 0xFF, 0xFF, 0xFF));
		}
	}
	if (LT->star && rbx_fav_is(gl_set(g)))   // (a favourite: the star in front, the title indented after it)
		star(c, (float)(tx + 7), (float)(ty - 7), 7.0f, COL_STAR);
	char up[200];
	const char *title = gl_row_title(g, up, sizeof(up));   // (the titles in capitals, the theme's)
	ui_text_clip(c, tx2 - off, ty + GL_TY_SC, col, GL_SC, title, tx2, clip1);
}

#define ROW_H (GL_LINE + 4)        // row texture (games and systems): the bar, its shadow and the text (48)
#define ROW_TY (GL_LINE / 2 + 6)   // text baseline in it (28)
// the columns: the systems at the left (SYS_W), the games right of them up to the scroll bar (GL_X .. GL_X + GL_W); a
// layout theme moves and narrows the games' column (its list x and width, with no systems column)
#define SYS_W    (LT->sys_w)
#define SYS_X    (LT->sys_x)   // the boards column's left edge, and its rows' band (the list's unless the theme gives one)
#define SYS_A(la) (LT->sys_h ? LT->sys_y : (la))
#define SYS_B(lb) (LT->sys_h ? LT->sys_y + LT->sys_h : (lb))
#define GL_X     (gl_all() || LT->list_xset ? LT->list_x : SYS_X + SYS_W)
#define GL_W     (LT->list_w && GL_X + LT->list_w <= SCREEN_W - 16 ? LT->list_w : SCREEN_W - 16 - GL_X)
#define BAR_X    (GL_X + GL_W)
// the group bar (gl_bar): the theme's place, else the band's top over the games' column
static void gb_rect(int tab_h, int r[4])
{
	if (LT->gb_h) {
		r[0] = LT->gb_x; r[1] = LT->gb_y; r[2] = LT->gb_w; r[3] = LT->gb_h;
	} else {
		r[0] = GL_X + 8; r[1] = lt_la0(tab_h) + 4; r[2] = GL_W - 16; r[3] = GB_H;
	}
}
static int gb_hit(int tab_h, int x, int y)
{
	int r[4];
	gb_rect(tab_h, r);
	return x >= r[0] && x < r[0] + r[2] && y >= r[1] && y < r[1] + r[3];
}
// the group's name between arrows, its place among the groups at the right
static void gl_groupbar(UiCanvas *c, int tab_h)
{
	int r[4];
	gb_rect(tab_h, r);
	if (!s_gl_ntabs)
		return;
	lt_pill(c, r[0], r[1], r[2], r[3]);
	char pos[24];
	snprintf(pos, sizeof(pos), "%d/%d", s_gl_tab + 1, s_gl_ntabs);
	const float sc = r[3] >= 34 ? 0.9f : 0.75f;
	const int by = r[1] + r[3] / 2 + (int)(8.0f * sc), pw = ui_text_width(0.7f, pos);
	ui_text(c, r[0] + 14, by, COL_BRAND, sc, "<");
	ui_text(c, r[0] + r[2] - 14 - ui_text_width(sc, ">"), by, COL_BRAND, sc, ">");
	ui_text(c, r[0] + r[2] - 34 - pw, by - 1, COL_DIM, 0.7f, pos);
	char nb[96];
	const int room = r[2] - 2 * 40 - pw - 10;
	char lb[96];
	const char *nm = fit_text(sys_label(s_gl_tabs[s_gl_tab], s_gl_nmk ? s_gl_mk[s_gl_mkc] : -1, 1, lb, sizeof(lb)), sc, room, nb,
	                          sizeof(nb));
	ui_text(c, r[0] + 36 + (room - ui_text_width(sc, nm)) / 2, by, COL_TEXT, sc, nm);
}
// a strip canvas at least w x h (the layout theme may want bigger rows than those made: a new one then, the smaller kept
// as the texture pool frees nothing; a smaller row is drawn in the bigger canvas, the rest left clear)
static UiCanvas *cv_fit(UiCanvas *cv, int *cw, int *ch, int w, int h)
{
	if (cv && *cw >= w && *ch >= h)
		return cv;
	const int nw = w > *cw ? w : *cw, nh = h > *ch ? h : *ch;
	UiCanvas *n = ui_canvas(-1, 0, 0, nw, nh);
	if (!n)
		return cv && *cw >= w && *ch >= h ? cv : NULL;
	*cw = nw;
	*ch = nh;
	return n;
}
// the settings button at the footer's right (touch; START too)
#define GEAR_CX  (SCREEN_W - 32)
#define FT_BH    (GL_FOOT - 13)   // the footer buttons' height, their top (the theme's footer.y, else in the band)
#define FT_BY    (LT->ft_y >= 0 ? LT->ft_y : SCREEN_H - GL_FOOT + (GL_FOOT - FT_BH) / 2)
#define GEAR_CY  (FT_BY + FT_BH / 2)
#define GEAR_R   13
// The systems column looks and scrolls as the games do: the same rows (GL_LINE, the bar, its shadow, the font and
// colours), the same fades at its top and bottom, strips the GPU places (sys_tex). s_sys_scr, the first row shown,
// eases to s_sys_tgt, which keeps the current system a row inside the edges unless a touch drag moved the column
#define GL_LPAD 18   // the rows' top padding in both columns (the list's lpad)
static float s_sys_scr = -1, s_sys_tgt;
static int s_sys_drag;
static float s_sys_vel;   // the systems column's flick: rows a frame after the finger left (user 11-20, as the games)
static int s_sys_fling;
// a row's text baseline (the games' formula: GL_LINE rows from la + GL_LPAD)
static int sys_row_ty(int la, int t) { return la + GL_LPAD + (int)floorf(((float)t - s_sys_scr) * GL_LINE + 0.5f) + GL_LINE / 2 + 7; }
static void sys_ease(int la, int lb, int animate)
{
	const float rows_f = (float)(lb - la - 2 * GL_LPAD) / GL_LINE;
	float maxt = (float)s_gl_ntabs - rows_f;
	if (maxt < 0)
		maxt = 0;
	if (!s_sys_drag) {
		if (s_gl_tab < s_sys_tgt + 1)
			s_sys_tgt = (float)s_gl_tab - 1;
		if (s_gl_tab > s_sys_tgt + rows_f - 2)
			s_sys_tgt = (float)s_gl_tab - rows_f + 2;
	}
	if (animate && s_sys_fling && s_sys_vel != 0.0f) {   // (after a flick: it goes on, slowing down, and stops at its ends)
		s_sys_tgt += s_sys_vel;
		s_sys_vel *= 0.95f;
		if (fabsf(s_sys_vel) < 0.015f || s_sys_tgt <= 0.0f || s_sys_tgt >= maxt)
			s_sys_vel = 0;
	}
	if (s_sys_tgt > maxt) s_sys_tgt = maxt;
	if (s_sys_tgt < 0) s_sys_tgt = 0;
	if (s_sys_scr < 0 || !animate || s_sys_drag)
		s_sys_scr = s_sys_tgt;
	else if (s_sys_scr != s_sys_tgt) {
		s_sys_scr += (s_sys_tgt - s_sys_scr) * 0.3f;
		if (fabsf(s_sys_tgt - s_sys_scr) < 0.01f)
			s_sys_scr = s_sys_tgt;
	}
}
// one system row at text baseline ty, drawn as gl_row draws a game: var 0 plain, 1 the current system with the focus
// (bar and shadow), 4 the current system while the games have the focus (the bar without its shadow)
static int s_sys_ox;   // (sys_row's x on its canvas: the column's x in the list's canvas, 0 in a row's own texture)
static void sys_row(UiCanvas *c, int ty, int t, int var)
{
	const int ox = s_sys_ox;
	if (var)
		foc_bar(c, ox + 12, ty - 7 - (GL_BAR) / 2, SYS_W - 4 - 24, GL_BAR, var == 4 ? 4 : 3);
	char lb[96];
	ui_text_clip(c, ox + 28, ty + (int)((LT->sys_scale - 1.0f) * 8.0f), lt_col(var ? LT->sys_active : LT->sys_color), LT->sys_scale,
		sys_label(s_gl_tabs[t], s_gl_nmk ? s_gl_mk[s_gl_mkc] : -1, 1, lb, sizeof(lb)), ox + 28, ox + SYS_W - 16);
}
static int sys_var(int t) { return t != s_gl_tab ? 0 : s_gl_col == 0 ? 1 : 4; }
// the systems column's scroll bar (display only), as the games' one, 5 px wide just left of the line between the columns;
// oy: the canvas's top row on the screen
#define SYS_X_BAR (SYS_W - 10)
static void sys_scrollbar(UiCanvas *c, float rows_f, int la, int lb, int oy)
{
	const int n = s_gl_ntabs, ty0 = la + 8 - oy, th = lb - la - 16;
	if (n <= 0)
		return;
	const float vis = rows_f < (float)n ? rows_f : (float)n;
	int bh = (int)(th * vis / n), by = ty0 + (int)(th * (s_sys_scr < 0 ? 0 : s_sys_scr) / n);
	if (bh < 16) bh = 16;
	if (by + bh > ty0 + th) by = ty0 + th - bh;
	rrect(c, 0, ty0, 5, th, 2, UI_RGBA(0xFF, 0xFF, 0xFF, 0x18));
	rrect(c, 0, by, 5, bh, 2, COL_THUMB);
}
// the focus's bar of a system row (the focus layer goes there)
static void sys_bar(int ty, int *by, int *w) { *by = ty - 7 - (GL_BAR) / 2; *w = SYS_W - 4 - 24; }
// the column drawn in the list's canvas (a window open over the list: no strips), or only its divider (strips)
static void gl_systems(UiCanvas *c, int la, int lb, int rows_too)
{
	if (gl_all())
		return;
	la = SYS_A(la);
	lb = SYS_B(lb);
	ui_rect(c, SYS_X + SYS_W - 2, la + 8, 1, lb - la - 16, UI_RGBA(0xFF, 0xFF, 0xFF, 0x18));   // (the line between the columns)
	if (!rows_too)
		return;
	sys_ease(la, lb, 0);
	for (int t = 0; t < s_gl_ntabs; t++) {
		const int ty = sys_row_ty(la, t);
		int by, w;
		sys_bar(ty, &by, &w);
		if (by < la || by + GL_LINE > lb)
			continue;
		s_sys_ox = SYS_X;
		sys_row(c, ty, t, sys_var(t));
		s_sys_ox = 0;
		if (t == s_gl_tab && s_gl_col == 0)
			rrect_outline(c, SYS_X + 12, by, w, GL_BAR, LT->foc_radius, 2, COL_FOCUS_STILL);
	}
}
// a system row's texture (cached as the game rows')
#define SYS_CACHE 24
static struct { UiCanvas *cv; const char *name; int var, gen, cw, ch; unsigned used; } s_sysc[SYS_CACHE];
static unsigned s_sys_frame;
static const ReiTex *sys_tex(int t)
{
	const char *name = s_gl_tabs[t];
	const int var = sys_var(t);
	int k = -1;
	for (int i = 0; i < SYS_CACHE && k < 0; i++)
		if (s_sysc[i].cv && s_sysc[i].name == name && s_sysc[i].var == var && s_sysc[i].gen == s_theme_gen)
			k = i;
	if (k < 0) {
		for (int i = 0; i < SYS_CACHE; i++) {
			if (!s_sysc[i].cv) {
				k = i;
				break;
			}
			if (s_sysc[i].used != s_sys_frame && (k < 0 || s_sysc[i].used < s_sysc[k].used))
				k = i;
		}
		if (k < 0)
			return NULL;
		s_sysc[k].cv = cv_fit(s_sysc[k].cv, &s_sysc[k].cw, &s_sysc[k].ch, SYS_W, ROW_H);
		if (!s_sysc[k].cv)
			return NULL;
		ui_clear(s_sysc[k].cv);
		sys_row(s_sysc[k].cv, ROW_TY, t, var);
		ui_commit(s_sysc[k].cv);
		s_sysc[k].name = name;
		s_sysc[k].var = var;
		s_sysc[k].gen = s_theme_gen;
	}
	s_sysc[k].used = s_sys_frame;
	return ui_tex(s_sysc[k].cv);
}

// The list rows while nothing is open over the list: each row is drawn once into a small texture of its own and the
// GPU places the rows (rbx_video_strips) as the list scrolls. Redrawing and copying the whole 960x544 canvas every
// frame took ~40 ms (the CPU reaches main memory at ~200 MB/s), so the list scrolled at 25 fps
#define ROW_CACHE 16  // more than the rows on screen at once
static struct { UiCanvas *cv; int g, var, off, fav, gen, cw, ch; unsigned used; } s_rowc_w[2][ROW_CACHE];
#define s_rowc s_rowc_w[gl_all()]   // (All: the rows are wider, canvases of their own)
static unsigned s_row_frame;
static const ReiTex *row_tex(int g, int var, int off, int w)
{
	const int fav = rbx_fav_is(gl_set(g)), gen = s_theme_gen;
	int k = -1;
	for (int i = 0; i < ROW_CACHE && k < 0; i++)
		if (s_rowc[i].cv && s_rowc[i].g == g && s_rowc[i].var == var && s_rowc[i].cw >= w && s_rowc[i].ch >= ROW_H)
			k = i;
	if (k < 0) { // a free entry, else the one shown longest ago (never one shown this frame)
		for (int i = 0; i < ROW_CACHE; i++) {
			if (!s_rowc[i].cv) {
				k = i;
				break;
			}
			if (s_rowc[i].used != s_row_frame && (k < 0 || s_rowc[i].used < s_rowc[k].used))
				k = i;
		}
		if (k < 0)
			return NULL;
		s_rowc[k].cv = cv_fit(s_rowc[k].cv, &s_rowc[k].cw, &s_rowc[k].ch, w, ROW_H);
		if (!s_rowc[k].cv)
			return NULL;
		s_rowc[k].g = g;
		s_rowc[k].var = var;
		s_rowc[k].gen = -1; // (drawn below)
	}
	if (s_rowc[k].cw < w || s_rowc[k].ch < ROW_H) {   // (made for smaller rows: a bigger one)
		s_rowc[k].cv = cv_fit(s_rowc[k].cv, &s_rowc[k].cw, &s_rowc[k].ch, w, ROW_H);
		s_rowc[k].gen = -1;
	}
	if (s_rowc[k].off != off || s_rowc[k].fav != fav || s_rowc[k].gen != gen) {
		ui_clear(s_rowc[k].cv);
		gl_row(s_rowc[k].cv, 0, w, ROW_TY, g, var, off);
		ui_commit(s_rowc[k].cv);
		s_rowc[k].off = off;
		s_rowc[k].fav = fav;
		s_rowc[k].gen = gen;
	}
	s_rowc[k].used = s_row_frame;
	return ui_tex(s_rowc[k].cv);
}

// the list's scroll bar (display only), in the 16 px right of the rows; oy: the canvas's top row on the screen
static void gl_scrollbar(UiCanvas *c, int n, float scr, float rows_f, int la, int lb, int ox, int oy)
{
	if (!n || !LT->scrollbar)
		return;
	const int tx = BAR_X + 2 - ox, ty0 = la + 8 - oy, th = lb - la - 16;
	const float vis = rows_f < (float)n ? rows_f : (float)n;
	int bh = (int)(th * vis / n), by = ty0 + (int)(th * scr / n);
	if (bh < 16) bh = 16;
	if (by + bh > ty0 + th) by = ty0 + th - bh;
	rrect(c, tx, ty0, 5, th, 2, UI_RGBA(0xFF, 0xFF, 0xFF, 0x18));
	rrect(c, tx, by, 5, bh, 2, COL_THUMB);
}

// the list's quick index (user 12-04): a column left of the scroll bar with the first characters the list's titles have
// ('#' for signs, 0..9, A..Z; the other way round with the list sorted Z to A), the one in the band's middle the
// focus, the ones near it bigger. Hidden while the keys move the cursor. While a finger scrolls the list: 40%, small
// letters with no boxes, the cursor's character in the middle. A finger on the column: opaque, buttons with borders;
// a drag turns the column (the list's cursor on the first game of the middle character as it changes), a tap brings
// that button to the middle. A theme's "index": false: none
#define IDX_NC   37      // the characters: signs, 0..9, A..Z
#define IDX_CW   ((int)((float)LT->idx_size * (LT->idx_zoom ? LT->idx_zmax : 1.0f)) + 8)   // the strip's width (the middle button, its border)
#define IDX_X    (BAR_X - IDX_CW - 2)
#define IDX_CWMAX 128    // (its canvas: the widest a theme makes it)
static int s_idx_first[IDX_NC];        // each character's first row in the list (-1: none)
static int s_idx_cls[IDX_NC], s_idx_m; // the buttons' characters, top to bottom, and their count
static int s_idx_cur = -1, s_idx_ver;  // the cursor's character; changes counted (the strip drawn again)
static float s_idx_pos, s_idx_vel;     // the button in the middle (in buttons, eased) and the column's glide
static int s_idx_snap = -1;            // a tapped button going to the middle
static int s_idx_drive, s_idx_done = -1;   // the finger turned the column: the middle button moves the list (the last applied)
static float s_idx_a, s_idx_lvl;       // its opacity now, and the one kept a moment after the finger left
static uint64_t s_idx_t;               // when it was last wanted
// the sizes: g(d) for a button d buttons from the middle, 1.45 there down to 0.6 at the ends (a bell, sigma 1.8), a finger on it only (40%: one size, user 12-04);
// the buttons' centres apart by the base pitch times g, so the big ones have wider gaps (a button 32 x g, its step 44 x g)
#define IDX_SIG 1.8f
static float idx_base(void) { return s_idx_lvl >= 1.0f ? (float)LT->idx_size * 1.375f : 30.0f * LT->idx_ssc; }
static float idx_g(float d) { return s_idx_lvl < 1.0f || !LT->idx_zoom ? 1.0f : LT->idx_zmin + (LT->idx_zmax - LT->idx_zmin) * expf(-d * d / (2.0f * IDX_SIG * IDX_SIG)); }
// a button's centre from the middle (px) for x buttons from it: the base pitch times the integral of g
static float idx_y(float x) { return s_idx_lvl < 1.0f || !LT->idx_zoom ? idx_base() * x : idx_base() * (LT->idx_zmin * x + (LT->idx_zmax - LT->idx_zmin) * IDX_SIG * 1.2533141f * erff(x / (IDX_SIG * 1.4142136f))); }
static float idx_pitch(void) { return idx_base() * idx_g(0.0f); }   // (at the middle: a finger's drag in buttons)
static int idx_class(const char *t)
{
	int ch = t ? (unsigned char)t[0] : 0;
	if (ch >= 'a' && ch <= 'z')
		ch -= 'a' - 'A';
	return ch >= '0' && ch <= '9' ? ch - '0' + 1 : ch >= 'A' && ch <= 'Z' ? ch - 'A' + 11 : 0;
}
static char idx_char(int k) { return (char)(k == 0 ? '#' : k <= 10 ? '0' + k - 1 : 'A' + k - 11); }
// L/R by letter: the first game of the next letter (dir 1), or of the cursor's letter, else the one before (dir -1)
static int letter_step(const int *idx, int n, int sel, int dir)
{
	const int k = idx_class(gl_title(idx[sel]));
	int j = sel;
	if (dir > 0) {
		while (j < n && idx_class(gl_title(idx[j])) == k)
			j++;
		return j < n ? j : sel;
	}
	while (j > 0 && idx_class(gl_title(idx[j - 1])) == k)
		j--;
	if (j == sel && j > 0) {   // (at the letter's first game: the letter before, at its first game)
		const int p = idx_class(gl_title(idx[--j]));
		while (j > 0 && idx_class(gl_title(idx[j - 1])) == p)
			j--;
	}
	return j;
}
// the characters' first rows (again when the list changed) and the cursor's character
static void idx_update(const int *idx, int n, int sel)
{
	static int k_n = -1, k_a, k_m, k_b, k_sort;
	if (n != k_n || k_sort != g_settings.list_sort || (n && (idx[0] != k_a || idx[n / 2] != k_m || idx[n - 1] != k_b))) {
		k_n = n;
		k_sort = g_settings.list_sort;
		k_a = n ? idx[0] : 0;
		k_m = n ? idx[n / 2] : 0;
		k_b = n ? idx[n - 1] : 0;
		for (int k = 0; k < IDX_NC; k++)
			s_idx_first[k] = -1;
		for (int i = 0; i < n; i++) {
			const int k = idx_class(gl_title(idx[i]));
			if (s_idx_first[k] < 0)
				s_idx_first[k] = i;
		}
		s_idx_m = 0;
		for (int q = 0; q < IDX_NC && g_settings.list_sort != RBX_SORT_RATING; q++) {   // (by rating: no letters)
			const int k = g_settings.list_sort == RBX_SORT_ZA ? IDX_NC - 1 - q : q;
			if (s_idx_first[k] >= 0)
				s_idx_cls[s_idx_m++] = k;
		}
		s_idx_drive = 0;
		s_idx_snap = -1;
		s_idx_ver++;
	}
	const int cur = n && sel >= 0 && sel < n ? idx_class(gl_title(idx[sel])) : -1;
	if (cur != s_idx_cur) {
		s_idx_cur = cur;
		s_idx_ver++;
	}
}
// the button under screen row y (-1: none)
static int idx_at(int la, int lb, int y)
{
	const float dy = (float)y - (float)(la + lb) * 0.5f;
	int best = -1;
	float bd = 0.0f;
	for (int p = 0; p < s_idx_m; p++) {
		const float x = (float)p - s_idx_pos, e = fabsf(idx_y(x) - dy);
		if (e < idx_base() * idx_g(x) * 0.5f + 2.0f && (best < 0 || e < bd)) {
			best = p;
			bd = e;
		}
	}
	return best;
}
// a rounded box with smooth (anti-aliased) corners, filled, with a border of t px over it (t 0: none)
static uint32_t col_k(uint32_t col, float k)
{
	const unsigned a = (unsigned)((float)(col >> 24) * k + 0.5f);
	return (col & 0xFFFFFFu) | (a << 24);
}
static void aa_rrect(UiCanvas *c, int x, int y, int w, int h, float r, uint32_t fill, int t, uint32_t edge)
{
	if (r * 2.0f > (float)w) r = (float)w * 0.5f;
	if (r * 2.0f > (float)h) r = (float)h * 0.5f;
	const int ri = (int)ceilf(r);
	ui_rect(c, x, y + ri, w, h - 2 * ri, fill);
	ui_rect(c, x + ri, y, w - 2 * ri, ri, fill);
	ui_rect(c, x + ri, y + h - ri, w - 2 * ri, ri, fill);
	if (t > 0) {
		ui_rect(c, x, y + ri, t, h - 2 * ri, edge);
		ui_rect(c, x + w - t, y + ri, t, h - 2 * ri, edge);
		ui_rect(c, x + ri, y, w - 2 * ri, t, edge);
		ui_rect(c, x + ri, y + h - t, w - 2 * ri, t, edge);
	}
	for (int yy = 0; yy < ri; yy++)
		for (int xx = 0; xx < ri; xx++) {
			const float dx = fmaxf(r - ((float)xx + 0.5f), 0.0f), dy = fmaxf(r - ((float)yy + 0.5f), 0.0f);   // (from the corner's centre)
			const float d = sqrtf(dx * dx + dy * dy);
			float cf = r - d + 0.5f, ci = (r - (float)t) - d + 0.5f;
			cf = cf < 0.0f ? 0.0f : cf > 1.0f ? 1.0f : cf;
			ci = t <= 0 ? cf : ci < 0.0f ? 0.0f : ci > 1.0f ? 1.0f : ci;
			if (cf <= 0.0f)
				continue;
			const int px[4] = { x + xx, x + w - 1 - xx, x + xx, x + w - 1 - xx }, py[4] = { y + yy, y + yy, y + h - 1 - yy, y + h - 1 - yy };
			for (int k = 0; k < 4; k++) {
				ui_rect(c, px[k], py[k], 1, 1, col_k(fill, cf));
				if (t > 0 && cf - ci > 0.0f)
					ui_rect(c, px[k], py[k], 1, 1, col_k(edge, cf - ci));
			}
		}
}
// the buttons, the canvas's top at the band's top (la)
static void gl_index(UiCanvas *c, int la, int lb)
{
	const float cy = (float)(lb - la) * 0.5f;
	const int big = s_idx_lvl >= 1.0f, mid = (int)floorf(s_idx_pos + 0.5f);
	for (int p = 0; p < s_idx_m; p++) {
		const float x = (float)p - s_idx_pos, y = cy + idx_y(x), g = idx_g(x);   // (bigger near the middle)
		if (y < -40.0f || y > (float)(lb - la) + 40.0f)
			continue;
		const char s[2] = { idx_char(s_idx_cls[p]), 0 };
		const int on = p == mid;
		const float sc = (big ? LT->idx_sc : LT->idx_ssc) * g;
		const uint32_t fc = LT->idx_focus.kind == RBX_LT_C_NONE ? theme()->focus_bright : lt_col(LT->idx_focus);
		if (big) {
			const int w = (int)((float)LT->idx_size * g + 0.5f), x0 = (IDX_CW - w) / 2, by = (int)(y + 0.5f) - w / 2;
			const uint32_t fill = LT->idx_fill.kind == RBX_LT_C_NONE ? (COL_PANEL & 0xFFFFFFu) | (on ? 0xF0000000u : 0xE0000000u) : lt_col(LT->idx_fill);
			const uint32_t bd = LT->idx_border.kind == RBX_LT_C_NONE ? (COL_EDGE & 0xFFFFFFu) | 0x90000000u : lt_col(LT->idx_border);
			aa_rrect(c, x0, by, w, w, (float)w * LT->idx_rad, fill, on ? 2 : 1, on ? fc : bd);   // (the theme's, else its palette's)
		}
		ui_text(c, (IDX_CW - ui_text_width(sc, s)) / 2, (int)(y + 7.0f * sc + 0.5f), on ? fc :
			lt_col(LT->idx_color.kind == RBX_LT_C_NONE ? LT->row_color : LT->idx_color), sc, s);
	}
}
// the button of the cursor's character (-1: none)
static int idx_cur_btn(void)
{
	for (int p = 0; p < s_idx_m; p++)
		if (s_idx_cls[p] == s_idx_cur)
			return p;
	return -1;
}
// once a frame, after the touch: on (the list idle, the theme's), held (a finger on the column), scrolling (a finger
// scrolling the rows, or their glide), keys (a button pressed: hidden at once). *sel: the list's cursor, moved when the
// finger turned the column. Returns 1 while it changes on screen, | 2 when it moved the cursor
static int idx_frame(const int *idx, int n, int *sel, int on, int held, int scrolling, int keys)
{
	const uint64_t now = rbx_time_us();
	const float a0 = s_idx_a, p0 = s_idx_pos, l0 = s_idx_lvl;
	int r = 0;
	idx_update(idx, n, *sel);
	if (!on || !n || !s_idx_m || (keys && !held)) {
		s_idx_a = s_idx_lvl = 0.0f;
		s_idx_t = 0;
		s_idx_vel = 0.0f;
		s_idx_snap = -1;
		s_idx_drive = 0;
	} else {
		if (held) {
			s_idx_lvl = 1.0f;
			s_idx_t = now;
			if (!s_idx_drive)
				s_idx_done = idx_cur_btn();
			s_idx_drive = 1;
		} else if (scrolling && (s_idx_lvl < 0.4f || now - s_idx_t > 600000)) {   // (40% a moment after the finger left)
			s_idx_lvl = 0.4f;
			s_idx_drive = 0;
		}
		if (scrolling || (s_idx_drive && (s_idx_vel != 0.0f || s_idx_snap >= 0)))
			s_idx_t = now;
		const float want = s_idx_t && now - s_idx_t < 1200000 ? (s_idx_lvl >= 1.0f ? LT->idx_op : LT->idx_sop) : 0.0f;   // (the theme's: 80% / 40%)
		s_idx_a += (want - s_idx_a) * (want > s_idx_a ? 0.35f : 0.15f);
		if (fabsf(want - s_idx_a) < 0.02f)
			s_idx_a = want;
		if (s_idx_a <= 0.0f) {
			s_idx_drive = 0;
			s_idx_lvl = 0.0f;
		}
		if (held) {
			s_idx_snap = -1;
		} else if (s_idx_drive && s_idx_vel != 0.0f) {   // the column's glide after a flick, then to the nearest button
			s_idx_pos += s_idx_vel;
			s_idx_vel *= 0.9f;
			if (fabsf(s_idx_vel) < 0.03f || s_idx_pos <= 0.0f || s_idx_pos >= (float)(s_idx_m - 1)) {
				s_idx_vel = 0.0f;
				s_idx_snap = (int)floorf(s_idx_pos + 0.5f);
			}
		} else {
			const int t = s_idx_drive ? (s_idx_snap >= 0 ? s_idx_snap : (int)floorf(s_idx_pos + 0.5f)) : idx_cur_btn();
			if (t >= 0) {   // (eased to it; the cursor's character at once while the column was hidden)
				s_idx_pos = s_idx_a <= 0.0f && !s_idx_drive ? (float)t : s_idx_pos + ((float)t - s_idx_pos) * 0.3f;
				if (fabsf((float)t - s_idx_pos) < 0.01f) {
					s_idx_pos = (float)t;
					s_idx_snap = -1;
				}
			}
		}
	}
	if (s_idx_pos > (float)(s_idx_m - 1)) s_idx_pos = (float)(s_idx_m - 1);
	if (s_idx_pos < 0.0f) s_idx_pos = 0.0f;
	if (s_idx_drive) {   // the middle button (a tapped one: at once) moves the list's cursor
		const int mid = s_idx_snap >= 0 ? s_idx_snap : (int)floorf(s_idx_pos + 0.5f);
		if (mid >= 0 && mid < s_idx_m && mid != s_idx_done) {
			s_idx_done = mid;
			const int i = s_idx_first[s_idx_cls[mid]];
			if (i >= 0 && i < n && i != *sel) {
				*sel = i;
				r |= 2;
			}
		}
	}
	if (s_idx_a != a0 || (s_idx_a > 0.0f && (s_idx_pos != p0 || s_idx_lvl != l0)))
		r |= 1;
	return r;
}

// the list's header: the app name in its colours, the version, "maker : system" (while searching "Search : the
// words"), the position in the list, the filter with its count (2026-11-04, user: the maker and the board in the title)
// the battery in the header (from ReST-V / ReSys12): the charge (0..100) | 0x100 while charging, -1 with none (PS TV, or
// a value out of range); read at most once a second
static int s_bat = -1;
static int bat_poll(void)
{
	static uint64_t t;
	static int read;
	const uint64_t now = rbx_time_us();
	if (read && now - t < 1000000)
		return s_bat;
	read = 1;
	t = now;
	if (re_pad_is_tv()) {
		s_bat = -1;
		return s_bat;
	}
	const int pct = scePowerGetBatteryLifePercent();
	s_bat = pct < 0 || pct > 100 ? -1 : pct | (scePowerIsBatteryCharging() ? 0x100 : 0);
	return s_bat;
}
// the battery icon (body 24 x 13 with its top at y, a cap at the right) filled to the charge, red at 20% or less; a bolt
// over it while charging
static void battery(UiCanvas *c, int x, int y, int pct, int chg, uint32_t col)
{
	enum { BW = 24, BH = 13 };
	rrect_outline(c, x, y, BW, BH, 3, 2, col);
	rrect(c, x + BW, y + 4, 3, BH - 8, 1, col); // (the cap)
	const int iw = BW - 6, fw = pct > 0 ? (iw * pct + 50) / 100 : 0;
	if (fw > 0)
		ui_rect(c, x + 3, y + 3, fw < 1 ? 1 : fw, BH - 6, pct <= 20 ? UI_RGBA(0xF0, 0x48, 0x40, 0xFF) : col);
	if (chg) { // a bolt of 7 rows (start, width), with a dark edge so it shows over the fill
		static const signed char bolt[7][2] = { { 4, 2 }, { 3, 2 }, { 2, 2 }, { 1, 5 }, { 3, 2 }, { 2, 2 }, { 1, 2 } };
		const int bx = x + (BW - 7) / 2, by = y + (BH - 7) / 2;
		for (int r = 0; r < 7; r++)
			ui_rect(c, bx + bolt[r][0] - 1, by + r, bolt[r][1] + 2, 1, UI_RGBA(0x00, 0x00, 0x00, 0xA0));
		for (int r = 0; r < 7; r++)
			ui_rect(c, bx + bolt[r][0], by + r, bolt[r][1], 1, COL_STAR);
	}
}
// the header's count (user 12-06): the games of the list as the filter shows it, those with a ROM / all of them (was the
// view's emulated games whatever the filter, user 12-02: "the total of the current filter, owned ROMs / all ROMs")
static void gl_view_counts(const int *idx, int n, int *have, int *total)
{
	int h = 0;
	for (int k = 0; k < n; k++)
		h += gl_playable(idx[k]);
	*have = h;
	*total = n;
}

static void gl_header(UiCanvas *c, const int *idx, int n, int sel)
{
	char title[160];
	if (!LT->hdr_show)
		return;
	{   // (not the position: the games with a ROM / all, user 12-02)
		int have, total;
		gl_view_counts(idx, n, &have, &total);
		sel = have - 1;
		n = total;
	}
	const int base = GL_HDR * 32 / 56;   // (user 11-22: the text in the middle of the header band)
	const int tx = LT->hdr_title_x + draw_brand(c, LT->hdr_title_x, base, 1.1f);   // (the name always shown, user 11-29)
	const char *mk = s_gl_nmk ? T(maker_label(s_gl_mk[s_gl_mkc])) : NULL;
	const char *bd = s_gl_ntabs ? s_gl_tabs[s_gl_tab] : NULL;
	if (s_search[0])
		snprintf(title, sizeof(title), " (" RBX_VERSION ") - %s : %s (%d/%d)", T("Search"), s_search, n ? sel + 1 : 0, n);
	else if (gl_group() == RBX_GROUP_ALL)
		snprintf(title, sizeof(title), " (" RBX_VERSION ") - %s (%d/%d)", T("All games"), n ? sel + 1 : 0, n);
	else if (mk && bd && !strncasecmp(bd, mk, strlen(mk)))   // (a tab named with its maker: "Seta 1", once)
		snprintf(title, sizeof(title), " (" RBX_VERSION ") - %s (%d/%d)", bd, n ? sel + 1 : 0, n);
	else if (mk && bd)
		snprintf(title, sizeof(title), " (" RBX_VERSION ") - %s : %s (%d/%d)", mk, bd, n ? sel + 1 : 0, n);
	else
		snprintf(title, sizeof(title), " (" RBX_VERSION ") (%d/%d)", n ? sel + 1 : 0, n);
	// (as ReST-V / ReSys12: the battery at the right; the filter is in its footer pill now)
	int hx = SCREEN_W - 24;
	if (s_bat >= 0 && LT->hdr_battery) {
		char pc[8];
		snprintf(pc, sizeof(pc), "%d%%", s_bat & 0xFF);
		const uint32_t bc = LT->hdr_bat_color.kind == RBX_LT_C_NONE ? COL_DIM : lt_col(LT->hdr_bat_color);
		hx -= ui_text_width(0.85f, pc);
		ui_text(c, hx, base - 2, bc, 0.85f, pc);
		hx -= 8 + 3 + 24;
		battery(c, hx, base - 14, s_bat & 0xFF, s_bat >> 8, bc);
	}
	ui_text_clip(c, tx, base, lt_col(LT->hdr_color), LT->hdr_title_scale, title, tx, hx - 16);
}

// ---- update window over the game list (Update / Close / Skip this version) ----
#define UPD_LINES 400
#define UPD_W 840
#define UPD_H 470
#define UPD_TEXT_W (UPD_W - 64)
#define UPD_VIS 13
static char s_upd_line[UPD_LINES][160];
static int s_upd_n, s_upd_scroll, s_upd_btn;
static void upd_wrap(const char *notes) // the notes as lines of the window's width (word wrap)
{
	s_upd_n = 0;
	const char *p = notes;
	while (*p && s_upd_n < UPD_LINES) {
		const char *e = strchr(p, '\n');
		const size_t len = e ? (size_t)(e - p) : strlen(p);
		char para[1024];
		snprintf(para, sizeof(para), "%.*s", (int)(len < sizeof(para) - 1 ? len : sizeof(para) - 1), p);
		if (!para[0])
			s_upd_line[s_upd_n++][0] = 0;
		for (char *q = para; *q && s_upd_n < UPD_LINES;) {
			char line[160];
			int take = 0, last_sp = -1;
			while (q[take] && take < (int)sizeof(line) - 1) {
				line[take] = q[take];
				line[take + 1] = 0;
				if (q[take] == ' ')
					last_sp = take;
				if (ui_text_width(0.8f, line) > UPD_TEXT_W - (para[0] == '#' ? 0 : 16)) {
					if (last_sp > 0)
						take = last_sp;
					break;
				}
				take++;
			}
			snprintf(s_upd_line[s_upd_n++], sizeof(s_upd_line[0]), "%s%.*s", q == para || para[0] == '#' ? "" : "  ", take, q);
			q += take;
			while (*q == ' ')
				q++;
		}
		p = e ? e + 1 : p + len;
	}
}
static void upd_draw(UiCanvas *c, int o_ok)
{
	const int mx = (SCREEN_W - UPD_W) / 2, my = (SCREEN_H - UPD_H) / 2;
	window_box(c, mx, my, UPD_W, UPD_H, COL_SEL, COL_PANEL);
	char t[96];
	snprintf(t, sizeof(t), T("Update available: %s  (this version %s)"), rbx_update_version(), RBX_VERSION);
	ui_text(c, mx + 24, my + 40, COL_TEXT, 1.0f, t);
	for (int i = 0; i < UPD_VIS && s_upd_scroll + i < s_upd_n; i++) {
		const char *l = s_upd_line[s_upd_scroll + i];
		const int head = l[0] == '#';
		ui_text(c, mx + 32, my + 80 + i * 24, head ? COL_SEL : COL_TEXT, head ? 0.9f : 0.8f, l + head);
	}
	if (s_upd_n > UPD_VIS) { // scroll bar
		const int th = UPD_VIS * 24, ty = my + 62;
		int bh = th * UPD_VIS / s_upd_n, by = ty + th * s_upd_scroll / s_upd_n;
		if (bh < 16) bh = 16;
		rrect(c, mx + UPD_W - 18, ty, 5, th, 2, UI_RGBA(0xFF, 0xFF, 0xFF, 0x18));
		rrect(c, mx + UPD_W - 18, by, 5, bh, 2, COL_THUMB);
	}
	static const char *const names[3] = { "Update", "Close", "Skip this version" };
	int bx = mx + 24;
	for (int i = 0; i < 3; i++) {
		const int bw = ui_text_width(0.9f, names[i]) + 40, by = my + UPD_H - 74;
		rrect(c, bx, by, bw, 36, 6, i == s_upd_btn ? COL_SEL : UI_RGBA(0xFF, 0xFF, 0xFF, 0x20));
		ui_text(c, bx + 20, by + 25, i == s_upd_btn ? COL_PANEL : COL_TEXT, 0.9f, names[i]);
		bx += bw + 16;
	}
	text_keys(c, mx + 24, my + UPD_H - 16, COL_DIM,
		o_ok ? "Up/Down: notes   Left/Right: choose   " G_CIR ": OK   " G_CRO ": close"
		     : "Up/Down: notes   Left/Right: choose   " G_CRO ": OK   " G_CIR ": close");
}
static void upd_progress(const char *stage, int pct) // (called while the update downloads)
{
	UiCanvas *c = s_cv;
	s_drawn_h = 0;
	const int mw = 760, mh = 140, mx = (SCREEN_W - mw) / 2, my = (SCREEN_H - mh) / 2;
	// the screen under the window is kept and put back first (the window's shadow would get darker with every redraw)
	static uint32_t *under;
	if (!under) {
		under = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
		if (under)
			memcpy(under, ui_pixels(c), (size_t)SCREEN_W * SCREEN_H * 4);
	} else
		ui_blit(c, under);
	window_box(c, mx, my, mw, mh, COL_SEL, COL_PANEL);
	char t[96];
	if (pct == -2)
		snprintf(t, sizeof(t), "%s", stage);
	else if (pct >= 0)
		snprintf(t, sizeof(t), "%s %s  %d%%", stage, rbx_update_version(), pct);
	else
		snprintf(t, sizeof(t), "%s %s ...", stage, rbx_update_version());
	ui_text(c, mx + 24, my + 46, COL_TEXT, pct == -2 ? 0.9f : 1.0f, t);
	if (pct != -2)
		rrect(c, mx + 24, my + 74, mw - 48, 14, 6, UI_RGBA(0xFF, 0xFF, 0xFF, 0x20));
	if (pct > 0)
		rrect(c, mx + 24, my + 74, (mw - 48) * (pct > 100 ? 100 : pct) / 100, 14, 6, COL_SEL);
	ui_text(c, mx + 24, my + mh - 20, COL_DIM, 0.8f, "Do not turn the Vita off");
	ui_commit(c);
	rbx_video_present();
}

// ---- the clone picker (user 12-03, from a player's idea): with Clones Hide and Clone picker On, playing a parent that
// has clones shows the parent and its clones in a window; the one chosen is played. The list's update window's place
// (upd 2): every other input waits while it is open
#define CPK_MAX 1024   // (the group list too: every maker's boards under the Machine grouping)
#define CPK_VIS POP_VIS   // (user 12-05: the options' choice window's look and feel: its rows, focus, scroll bar)
#define CPK_W 880   // (user 12-05: wider, the clones' long names)
#define CPK_ROW LINE_H
static int s_cpk_g[CPK_MAX], s_cpk_n, s_cpk_sel;
static float s_cpk_pos, s_cpk_vel;   // (the first row shown, in rows: a finger drags it and it glides after a flick)
static int s_cpk_drag;
static int s_cpk_touched = -1;   // (the row a tap chose: a second tap on it plays; the first tap only chooses, user 12-05)
static int s_cpk_grp;   // (user 12-05: the same window lists the maker's groups, opened by a tap on the group bar's name;
                        // a tap on a group goes to it at once. s_cpk_g holds the group numbers)
// the window's place
static void cpk_geom(int *mx, int *my, int *mh)
{
	const int vis = s_cpk_n < CPK_VIS ? s_cpk_n : CPK_VIS;
	*mh = 64 + vis * CPK_ROW + 12 + 30;   // (the choice window's, a help line below the rows)
	*mx = (SCREEN_W - CPK_W) / 2;
	*my = (SCREEN_H - *mh) / 2;
}
static float cpk_max(void) { return s_cpk_n > CPK_VIS ? (float)(s_cpk_n - CPK_VIS) : 0.0f; }
// a frame: the glide after a flick, within the ends
static void cpk_step(void)
{
	if (!s_cpk_drag && s_cpk_vel != 0.0f) {
		s_cpk_pos += s_cpk_vel;
		s_cpk_vel *= 0.92f;
		if (fabsf(s_cpk_vel) < 0.01f)
			s_cpk_vel = 0.0f;
	}
	if (s_cpk_pos < 0.0f) { s_cpk_pos = 0.0f; s_cpk_vel = 0.0f; }
	if (s_cpk_pos > cpk_max()) { s_cpk_pos = cpk_max(); s_cpk_vel = 0.0f; }
}
// a tap at x, y: on a row, that version (tapped again when chosen: played, 1); outside the window: closed (-1)
static int cpk_tap(int x, int y)
{
	int mx, my, mh;
	cpk_geom(&mx, &my, &mh);
	if (x < mx || x >= mx + CPK_W || y < my || y >= my + mh)
		return -1;
	const int vis = s_cpk_n < CPK_VIS ? s_cpk_n : CPK_VIS;
	if (y < my + 60 || y >= my + 60 + vis * CPK_ROW)
		return 0;
	const int k = (int)floorf(s_cpk_pos + (float)(y - my - 60) / CPK_ROW);
	if (k < 0 || k >= s_cpk_n)
		return 0;
	if (s_cpk_grp || (k == s_cpk_sel && k == s_cpk_touched)) {
		s_cpk_sel = k;
		return 1;
	}
	s_cpk_sel = s_cpk_touched = k;
	return 0;
}
// the parent g and its clones in s_cpk_g (the parent first, the clones by name); returns how many clones there are
static int cpk_build(int g)
{
	s_cpk_grp = 0;
	s_cpk_n = s_cpk_sel = s_cpk_drag = 0;
	s_cpk_touched = -1;
	s_cpk_pos = s_cpk_vel = 0.0f;
	if (g < 0 || g >= s_gl_n || gl_unported(g) || s_found[g].game < 0)
		return 0;
	const char *ps = gl_set(g);
	s_cpk_g[s_cpk_n++] = g;
	for (int i = 0; i < s_gl_n && s_cpk_n < CPK_MAX; i++) {
		if (i == g || gl_unported(i) || s_found[i].game < 0)
			continue;
		const char *p = rbx_core_game_parent(s_found[i].game);
		if (!p || strcmp(p, ps))
			continue;
		int k = s_cpk_n++;   // (by title: an insertion into the sorted clones)
		while (k > 1 && strcasecmp(gl_title(s_cpk_g[k - 1]), gl_title(i)) > 0) {
			s_cpk_g[k] = s_cpk_g[k - 1];
			k--;
		}
		s_cpk_g[k] = i;
	}
	return s_cpk_n - 1;
}
// the current maker's groups in the window, the current one chosen and in sight. Under the Machine grouping with more
// than one maker (user 12-05: "all the boards, not the chosen maker's only"): every maker's boards in the makers' order,
// each maker's as its group bar orders them (the current one's as they are), s_gpk_mk / s_gpk_nm the maker and board
static int s_gpk_all;
static short s_gpk_mk[CPK_MAX];
static const char *s_gpk_nm[CPK_MAX];
static void gpk_maker_boards(int t)   // (the boards of maker tab t appended, newest first as gl_build orders them)
{
	const int m = s_gl_mk[t], from = s_cpk_n;
	static int y0s[CPK_MAX], y1s[CPK_MAX];
	for (int i = 0; i < s_gl_n; i++) {
		if (!gl_visible(i) || gl_maker(i) != m)
			continue;
		const char *bd = gl_board(i);
		int k = from;
		while (k < s_cpk_n && s_gpk_nm[k] != bd && strcmp(s_gpk_nm[k], bd))
			k++;
		if (k == s_cpk_n) {
			if (s_cpk_n >= CPK_MAX)
				continue;
			s_cpk_g[s_cpk_n] = s_cpk_n;
			s_gpk_mk[s_cpk_n] = (short)t;
			s_gpk_nm[s_cpk_n] = bd;
			y0s[s_cpk_n] = 9999;
			y1s[s_cpk_n] = 0;
			s_cpk_n++;
		}
		int y = atoi(s_gl_e[i] && s_gl_e[i]->year ? s_gl_e[i]->year : gl_unported(i) ? "" : rbx_game_year(s_found[i].game));
		if (y > 0 && y < 1000)
			y *= 10;
		if (y && y < y0s[k]) y0s[k] = y;
		if (y > y1s[k]) y1s[k] = y;
	}
	for (int a = from + 1; a < s_cpk_n; a++)   // (the key gl_build sorts by: Standalone, Classic last)
		for (int b = a; b > from; b--) {
			const char *nb = s_gpk_nm[b], *na = s_gpk_nm[b - 1];
			const int lb = !strcmp(nb, "Standalone") ? 1 : !strcmp(nb, "Classic") ? 2 : 0;
			const int la = !strcmp(na, "Standalone") ? 1 : !strcmp(na, "Classic") ? 2 : 0;
			const long kb = lb * 100000000L + (9999 - y0s[b]) * 10000L + (9999 - y1s[b]);
			const long ka = la * 100000000L + (9999 - y0s[b - 1]) * 10000L + (9999 - y1s[b - 1]);
			if (kb >= ka)
				break;
			s_gpk_nm[b] = na; s_gpk_nm[b - 1] = nb;
			int ty = y0s[b]; y0s[b] = y0s[b - 1]; y0s[b - 1] = ty;
			ty = y1s[b]; y1s[b] = y1s[b - 1]; y1s[b - 1] = ty;
		}
}
// the group window's order by the grouping (user 12-05): Machine, Genre, Publisher by name A-Z, Year by year (oldest
// first, a year not known last); the current group kept focused
static const char *gpk_row_name(int k) { return s_gpk_all ? s_gpk_nm[k] : s_gl_tabs[s_cpk_g[k]]; }
static int gpk_cmp_key(int a, int b)
{
	const int c = gl_tab_cmp(gpk_row_name(a), gpk_row_name(b));
	if (c)
		return c;
	if (s_gpk_all && s_gpk_mk[a] != s_gpk_mk[b])
		return mk_cmp(s_gl_mk[s_gpk_mk[a]], s_gl_mk[s_gpk_mk[b]]);
	return a - b;
}
static void gpk_sort(void)
{
	if (gl_group() == RBX_GROUP_ALL || s_cpk_n < 2)
		return;
	static short ord[CPK_MAX];
	for (int k = 0; k < s_cpk_n; k++)
		ord[k] = (short)k;
	for (int a = 1; a < s_cpk_n; a++)   // (insertion sort: stable, a thousand rows at most, once at the opening)
		for (int b = a; b > 0 && gpk_cmp_key(ord[b], ord[b - 1]) < 0; b--) {
			const short t = ord[b];
			ord[b] = ord[b - 1];
			ord[b - 1] = t;
		}
	static int g2[CPK_MAX];
	static short mk2[CPK_MAX];
	static const char *nm2[CPK_MAX];
	int sel = s_cpk_sel;
	for (int k = 0; k < s_cpk_n; k++) {
		g2[k] = s_cpk_g[ord[k]];
		mk2[k] = s_gpk_mk[ord[k]];
		nm2[k] = s_gpk_nm[ord[k]];
		if (ord[k] == s_cpk_sel)
			sel = k;
	}
	for (int k = 0; k < s_cpk_n; k++) {
		s_cpk_g[k] = s_gpk_all ? k : g2[k];
		s_gpk_mk[k] = mk2[k];
		s_gpk_nm[k] = nm2[k];
	}
	s_cpk_sel = sel;
}
static void gpk_build(void)
{
	s_cpk_n = s_cpk_drag = 0;
	s_cpk_touched = -1;
	s_cpk_vel = 0.0f;
	s_gpk_all = gl_tabbed() && s_gl_nmk > 1 && !s_search[0];
	s_cpk_sel = 0;
	if (s_gpk_all) {
		for (int t = 0; t < s_gl_nmk; t++) {
			if (t != s_gl_mkc) {
				gpk_maker_boards(t);
				continue;
			}
			for (int k = 0; k < s_gl_ntabs && s_cpk_n < CPK_MAX; k++) {   // (the current maker's: as its bar has them)
				if (k == s_gl_tab)
					s_cpk_sel = s_cpk_n;
				s_cpk_g[s_cpk_n] = s_cpk_n;
				s_gpk_mk[s_cpk_n] = (short)t;
				s_gpk_nm[s_cpk_n] = s_gl_tabs[k];
				s_cpk_n++;
			}
		}
	} else {
		for (int t = 0; t < s_gl_ntabs && s_cpk_n < CPK_MAX; t++)
			s_cpk_g[s_cpk_n++] = t;
		s_cpk_sel = s_gl_tab < s_cpk_n ? s_gl_tab : 0;
	}
	gpk_sort();
	s_cpk_pos = (float)s_cpk_sel - CPK_VIS / 2;
	if (s_cpk_pos > cpk_max())
		s_cpk_pos = cpk_max();
	if (s_cpk_pos < 0.0f)
		s_cpk_pos = 0.0f;
	s_cpk_grp = 1;
	RBX_LOG("gpk: open, grouping %d, makers %d (maker %d), groups %d, all %d, rows %d", gl_group(), s_gl_nmk, s_gl_mkc,
	        s_gl_ntabs, s_gpk_all, s_cpk_n);
}
// the focused row's name wider than its room scrolls as the list's titles do (user 12-05): the theme's hold and speed;
// s_cpk_mq set while it moves (the picker drawn again each frame)
// (the window drawn without that name is kept: each frame then only the name's band is put back and the name drawn at
// its new place, cpk_name_band; the whole window each frame took 24 ms on the Vita)
#define CPK_SC 0.9f   // (the names 2 px smaller, user 12-05)
static int s_cpk_mq, s_cpk_mq_sel = -1;
static uint64_t s_cpk_mq_t0;
static struct { char t[200]; int x0, x1, y, over; uint32_t col; } s_cpk_nm;
static int s_cpk_ra, s_cpk_rb = SCREEN_H;   // (the rows' area: the band cut there)
static void cpk_band_y(int *y0, int *y1)
{
	*y0 = s_cpk_nm.y - 24 < s_cpk_ra ? s_cpk_ra : s_cpk_nm.y - 24;
	*y1 = s_cpk_nm.y + 10 > s_cpk_rb ? s_cpk_rb : s_cpk_nm.y + 10;
}
static int cpk_name_off(void)
{
	const int64_t hold = LT->mq_hold, run = (int64_t)s_cpk_nm.over * 1000 / LT->mq_speed;
	const int64_t ms = (int64_t)((rbx_time_us() - s_cpk_mq_t0) / 1000) % (hold + run + hold + 1);
	return ms < hold ? 0 : ms < hold + run ? (int)((ms - hold) * LT->mq_speed / 1000) : s_cpk_nm.over;
}
// a row's name from x0 cut at x1; the focused one wider than that is left for cpk_name_band (s_cpk_mq set)
static void cpk_name(UiCanvas *c, int k, int x0, int y, uint32_t col, const char *t, int x1)
{
	if (k == s_cpk_sel) {
		if (k != s_cpk_mq_sel) {
			s_cpk_mq_sel = k;
			s_cpk_mq_t0 = rbx_time_us();
		}
		const int over = ui_text_width(CPK_SC, t) - (x1 - x0);
		if (over > 0) {
			s_cpk_mq = 1;
			snprintf(s_cpk_nm.t, sizeof(s_cpk_nm.t), "%s", t);
			s_cpk_nm.x0 = x0;
			s_cpk_nm.x1 = x1;
			s_cpk_nm.y = y;
			s_cpk_nm.over = over;
			s_cpk_nm.col = col;
			return;
		}
	}
	ui_text_clip(c, x0, y, col, CPK_SC, t, x0, x1);
}
// the scrolling name: its band put back from the window kept without it (img), the name at its place now
static void cpk_name_band(UiCanvas *c, const uint32_t *img)
{
	int y0, y1;
	cpk_band_y(&y0, &y1);
	if (y1 <= y0)
		return;
	const int x0 = s_cpk_nm.x0, x1 = s_cpk_nm.x1;
	if (img)
		for (int y = y0; y < y1; y++)
			memcpy(ui_pixels(c) + (size_t)y * SCREEN_W + x0, img + (size_t)y * SCREEN_W + x0, (size_t)(x1 - x0) * 4);
	ui_touch_rect(c, x0, y0, x1 - x0, y1 - y0);
	ui_clip_y(c, y0, y1);
	ui_text_clip(c, x0 - cpk_name_off(), s_cpk_nm.y, s_cpk_nm.col, CPK_SC, s_cpk_nm.t, x0, x1);
	ui_clip_y(c, 0, SCREEN_H);
}
// after cpk_draw: the scrolling name's band kept without it, then the name drawn
static uint32_t *s_cpk_img;   // (a screen's size: only the band's pixels are used)
static void cpk_keep(UiCanvas *c)
{
	if (!s_cpk_mq)
		return;
	if (!s_cpk_img)
		s_cpk_img = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
	int y0, y1;
	cpk_band_y(&y0, &y1);
	if (s_cpk_img)
		for (int y = y0; y < y1; y++)
			memcpy(s_cpk_img + (size_t)y * SCREEN_W + s_cpk_nm.x0, ui_pixels(c) + (size_t)y * SCREEN_W + s_cpk_nm.x0,
			       (size_t)(s_cpk_nm.x1 - s_cpk_nm.x0) * 4);
	cpk_name_band(c, NULL);
}
static void cpk_draw(UiCanvas *c, int o_ok)
{
	s_cpk_mq = 0;
	const int vis = s_cpk_n < CPK_VIS ? s_cpk_n : CPK_VIS, plh = CPK_ROW;
	int mx, my, mh;
	cpk_geom(&mx, &my, &mh);
	const int ww = CPK_W;
	window_box(c, mx, my, ww, mh, COL_SEL, COL_PANEL);   // (as the options' choice window: title, line, rows)
	ui_text(c, mx + 24, my + 38, COL_TEXT, 1.0f, T(s_cpk_grp ? "Choose a group" : "Choose a version"));
	ui_rect(c, mx + 20, my + 50, ww - 40, 1, COL_DIM);
	if (s_cpk_n > vis) {   // the scroll bar: its track, the part shown
		const float maxp = cpk_max();
		const int tx = mx + ww - 14, t0 = my + 62, th = vis * plh - 4;
		rrect(c, tx, t0, 5, th, 2, theme()->bar_track);
		const float pp = s_cpk_pos < 0 ? 0 : s_cpk_pos > maxp ? maxp : s_cpk_pos;
		const int bh = th * vis / s_cpk_n < 16 ? 16 : th * vis / s_cpk_n, by0 = t0 + (int)((float)(th - bh) * pp / maxp);
		rrect(c, tx, by0, 5, bh, 2, COL_THUMB);
	}
	const int ra = my + 60, rb = my + 60 + vis * plh, scr = (int)floorf(s_cpk_pos * plh + 0.5f);
	ui_clip_y(c, ra, rb);   // (the rows scroll under the title line and above the buttons)
	s_cpk_ra = ra;
	s_cpk_rb = rb;
	for (int k = scr / plh - 1; k <= (scr + vis * plh) / plh && k < s_cpk_n; k++) {
		if (k < 0)
			continue;
		const int g = s_cpk_g[k], ty = ra + k * plh - scr + plh / 2 + 7, by = ty - 7 - (plh - 6) / 2;
		const int on = k == s_cpk_sel;
		if (on) {
			rrect(c, mx + 12, by + 3, ww - 24 - 12, plh - 6, 6, theme()->shade);
			rrect(c, mx + 12, by, ww - 24 - 12, plh - 6, 6, COL_HILITE);
			if (by >= ra && by + plh - 6 <= rb)   // (its outline only while the row is all in view: it blinks)
				focus_at(c, mx + 12, by, ww - 24 - 12, plh - 6);
		}
		if (s_cpk_grp) {   // (a group: its name; its maker, or its place, at the right)
			char pos[48];
			if (s_gpk_all)   // (its maker; nothing otherwise: a place number meant nothing, user 12-05)
				snprintf(pos, sizeof(pos), "%s", T(maker_label(s_gl_mk[s_gpk_mk[g]])));
			else
				pos[0] = 0;
			const int pw = ui_text_width(0.8f, pos);
			char dn[96];   // (as the group bar shows them)
			const char *lbl = s_gpk_all ? sys_label(s_gpk_nm[g], s_gl_mk[s_gpk_mk[g]], 0, dn, sizeof(dn))
			                            : sys_label(s_gl_tabs[g], s_gl_nmk ? s_gl_mk[s_gl_mkc] : -1, 1, dn, sizeof(dn));
			cpk_name(c, k, mx + 44, ty, on ? COL_SEL : COL_TEXT, lbl, mx + ww - 52 - pw);
			ui_text(c, mx + ww - 40 - pw, ty, COL_DIM, 0.8f, pos);
			continue;
		}
		const int have = gl_playable(g);
		char t[200];
		snprintf(t, sizeof(t), "%s%s", gl_title(g), k == 0 ? T("  (parent)") : "");
		const char *set = gl_set(g);
		const int sw = ui_text_width(0.8f, set);
		cpk_name(c, k, mx + 44, ty, on ? COL_SEL : have ? COL_TEXT : COL_DIM, t, mx + ww - 52 - sw);
		ui_text(c, mx + ww - 40 - sw, ty, COL_DIM, 0.8f, set);
	}
	ui_clip_y(c, 0, SCREEN_H);
	if (s_cpk_grp)   // (the help line, as the options show theirs: no buttons, user 12-05)
		text_keys(c, mx + 24, my + mh - 16, COL_DIM, o_ok ? "Up/Down: choose   " G_CIR ": open   " G_CRO ": close"
		                                                  : "Up/Down: choose   " G_CRO ": open   " G_CIR ": close");
	else
		text_keys(c, mx + 24, my + mh - 16, COL_DIM, o_ok ? "Up/Down: choose   " G_CIR ": play   " G_CRO ": close"
		                                                  : "Up/Down: choose   " G_CRO ": play   " G_CIR ": close");
}

// ---- the game's Info (user 11-22): the list's rows hidden, the game's list entry faded in over them; the description,
// when longer than its space, moves up by the part not on screen (a pause at each end), then starts again
#define INFO_LINES 400
static char s_info_line[INFO_LINES][200];
static int s_info_n;
#define INFO_DESC_SC 0.85f
#define INFO_LINE_H 26
static void info_wrap(const char *text, int width)
{
	s_info_n = 0;
	for (const char *p = text; p && *p && s_info_n < INFO_LINES;) {
		const char *e = strchr(p, '\n');
		const size_t len = e ? (size_t)(e - p) : strlen(p);
		static char para[8192];
		snprintf(para, sizeof(para), "%.*s", (int)(len < sizeof(para) - 1 ? len : sizeof(para) - 1), p);
		if (!para[0])
			s_info_line[s_info_n++][0] = 0;
		for (char *q = para; *q && s_info_n < INFO_LINES;) {
			char line[200];
			int take = 0, last_sp = -1;
			while (q[take] && take < (int)sizeof(line) - 1) {
				line[take] = q[take];
				line[take + 1] = 0;
				if (q[take] == ' ')
					last_sp = take;
				if (ui_text_width(INFO_DESC_SC, line) > width) {
					if (last_sp > 0)
						take = last_sp;
					else
						while (take > 1 && ((unsigned char)q[take] & 0xC0) == 0x80)   // (not inside a UTF-8 letter)
							take--;
					break;
				}
				take++;
			}
			if (take < 1)
				take = 1;
			snprintf(s_info_line[s_info_n++], sizeof(s_info_line[0]), "%.*s", take, q);
			q += take;
			while (*q == ' ')
				q++;
		}
		p = e ? e + 1 : p + len;
	}
}

// ---- the focused row (user 11-22): resting on a game it grows to two lines (title; publisher and year), and when the
// game has a snap, to three with the snap at its left (the text pushed right), where the snap then plays
#define FOC_EXT2 30   // the bar's growth for two lines (px)
#define FOC_EXT3 76   // for three: three times the bar's height (38 -> 114)
static const char *gl_pub(int g)
{
	const rbx_list_entry *e = s_gl_e[g];
	return e && e->publisher ? e->publisher : gl_unported(g) ? "" : pub_name(s_found[g].game);
}
static const char *gl_board_name(int g)
{
	const rbx_list_entry *e = s_gl_e[g];
	return e && e->board && (!e->port || gl_unported(g)) ? e->board : gl_unported(g) ? "" : board_name(s_found[g].game);
}
static const char *gl_year(int g)
{
	const rbx_list_entry *e = s_gl_e[g];
	return e && e->year ? e->year : gl_unported(g) ? "" : rbx_game_year(s_found[g].game);
}
// the snap's box in a bar of growth ext (px, from the bar's left and top)
static void foc_snap_box(int ext, int rw, int *x, int *y, int *w, int *h)   // (in the row: at its left or right end)
{
	const int bh = GL_BAR + ext;
	*h = bh - 16;
	*w = *h * 4 / 3;
	*x = LT->foc_snap == RBX_LT_RSNAP_RIGHT ? rw - 12 - 8 - *w : 12 + 8;
	*y = 8;
}
// a row as gl_row, its bar grown by ext px with the second line; shift (0..1) moves the text right of the snap's box
// the grown focused row's title: from x0, cut at x1 (as card_draw places it; the marquee's room)
static void card_span(int px, int w, int g, float shift, int *x0, int *x1)
{
	int sx, sy, sw, sh;
	foc_snap_box(FOC_EXT3, w, &sx, &sy, &sw, &sh);
	const int right = LT->foc_snap == RBX_LT_RSNAP_RIGHT;
	const int fav = LT->star && rbx_fav_is(gl_set(g)), edge = sx + sw + 2;
	// (from where the row's title is when not focused, gl_row_span: the theme's indent, after a favourite's star; a
	// favourite's title came 22 px left of it when the row had no snap)
	const int base = LT->row_indent + (fav ? 22 : 0);
	const int tx_to = right ? base : fav ? edge + 10 + 14 + 10 : edge + 14;
	*x0 = px + base + (int)(shift * (float)(tx_to - base) + 0.5f);
	*x1 = px + w - 24 - (right ? (int)(shift * (float)(sw + 14) + 0.5f) : 0);
}
static void card_draw(UiCanvas *c, int px, int w, int ty, int g, int selected, int off, int ext, float shift)
{
	const int okg = gl_playable(g);
	const uint32_t col = okg ? COL_TEXT : COL_GREY_SEL;
	const int by = ty - 7 - (GL_BAR) / 2, bh = GL_BAR + ext;
	foc_bar(c, px + 12, by, w - 24, bh, selected);
	int sx, sy, sw, sh;
	foc_snap_box(FOC_EXT3, w, &sx, &sy, &sw, &sh);
	// (pushed past the snap's box: 14 px after its border; a favourite's star between them, 10 px either side of it,
	// only for a favourite: user 11-22. The snap at the right: the text stays, cut before the snap)
	const int right = LT->foc_snap == RBX_LT_RSNAP_RIGHT;
	const int fav = LT->star && rbx_fav_is(gl_set(g)), edge = sx + sw + 2;
	const int star0 = LT->row_indent + 7, star_to = right ? star0 : edge + 10 + 7;   // (as gl_row's star, unfocused)
	int tx, clip1;
	card_span(px, w, g, shift, &tx, &clip1);
	const float star_x = (float)px + (float)star0 + shift * (float)(star_to - star0);
	// (three lines: the two lines of text in the bar's middle)
	const int tyc = ty + (ext > FOC_EXT2 ? (ext - FOC_EXT2) / 2 : 0);
	if (fav)
		star(c, star_x, (float)(tyc - 7), 7.0f, COL_STAR);
	ui_text_clip(c, tx - off, tyc + GL_TY_SC, col, GL_SC, gl_title(g), tx, clip1);
	if (ext > 4 && LT->foc_details) {   // (the second line comes in with the growth: publisher, year, board)
		const unsigned al = ext >= FOC_EXT2 ? 255u : (unsigned)(ext * 255 / FOC_EXT2);
		char l2[200] = "";   // (the theme's items in its order, 3 spaces between)
		for (int k = 0; k < LT->foc_ndet; k++) {
			rbx_lt_text e;
			memset(&e, 0, sizeof(e));
			e.bind = LT->foc_det[k];
			char vb[96];
			const char *v = lt_value(&e, g, vb, sizeof(vb));
			if (!v || !v[0])
				continue;
			const size_t l = strlen(l2);
			snprintf(l2 + l, sizeof(l2) - l, "%s%s", l ? "   " : "", v);
		}
		ui_text_clip(c, tx, tyc + 30 + GL_TY_SC, (COL_DIM & 0xFFFFFFu) | (al << 24), 0.85f, l2, tx, clip1);
	}
}
// the focused row's texture for the strips (one, redrawn when it changes)
static const ReiTex *card_tex(int g, int var, int off, int w, int ext, float shift)
{
	static UiCanvas *cv;
	static int kg = -1, kvar, koff, kext, kshift, kgen, kfav, kw, cw, ch;
	const int sh = (int)(shift * 100.0f + 0.5f), fav = rbx_fav_is(gl_set(g));
	if (!cv || kw != w || ch < ROW_H + FOC_EXT3 + 8) {
		UiCanvas *n = cv_fit(cv, &cw, &ch, w, ROW_H + FOC_EXT3 + 8);
		if (n != cv)
			cv = n;
		kw = w;
		kg = -1;
	}
	if (!cv)
		return NULL;
	if (kg != g || kvar != var || koff != off || kext != ext || kshift != sh || kgen != s_theme_gen || kfav != fav) {
		ui_clear(cv);
		card_draw(cv, 0, w, ROW_TY, g, var, off, ext, shift);
		ui_commit(cv);
		kg = g, kvar = var, koff = off, kext = ext, kshift = sh, kgen = s_theme_gen, kfav = fav;
	}
	return ui_tex(cv);
}

// ---- the Info (user 11-22): the rows, the maker tabs and the systems fade out, the game's entry fades in over most of
// the screen: the snap (moved from the focused row, growing) with the title, year, publisher and ROM file under it at
// the left, the description at the right (moving up by its part not on screen)
#define INFO_SX (SCREEN_W - 16 - INFO_SW)   // (user 11-22: the snap at the right, the text at the left)
#define INFO_SY (GL_HDR + 10)
#define INFO_SW 500
#define INFO_SH (SCREEN_H - GL_FOOT - 10 - INFO_SY)
#define INFO_DX 24
#define INFO_DX1 (INFO_SX - 24)   // the text's right edge
static UiCanvas *s_info_cv;   // the Info's texture (made with the list: making it as the Info opened cost a frame)
static int s_info_star_x, s_info_star_y;   // the rating's stars (left, middle) in the Info: a tap sets the rating
#define INFO_STAR_R 10.0f
static int s_info_top;   // the description's top (below the title, year, publisher, board and ROM file)
static int info_desc_top(void) { return s_info_top ? s_info_top : INFO_SY; }
static void info_draw(UiCanvas *c, int g, int lb, int t, float scroll)
{
	const unsigned al = t >= 15 ? 255u : (unsigned)(t * 255 / 15);
	const uint32_t ct = (COL_TEXT & 0xFFFFFFu) | (al << 24), cd = (COL_DIM & 0xFFFFFFu) | (al << 24);
	const int x = INFO_DX, x1 = INFO_DX1;
	int y = INFO_SY + 26;
	{	// the title over as many lines as it needs (user 11-22), at the spaces where it can
		const char *tt = gl_title(g);
		for (int ln = 0; *tt && ln < 4; ln++) {
			char line[160];
			int take = 0, last_sp = -1;
			while (tt[take] && take < (int)sizeof(line) - 1) {
				line[take] = tt[take];
				line[take + 1] = 0;
				if (tt[take] == ' ')
					last_sp = take;
				if (ui_text_width(1.0f, line) > x1 - x) {
					if (last_sp > 0)
						take = last_sp;
					else
						while (take > 1 && ((unsigned char)tt[take] & 0xC0) == 0x80)
							take--;
					break;
				}
				take++;
			}
			if (take < 1)
				take = 1;
			snprintf(line, sizeof(line), "%.*s", take, tt);
			ui_text_clip(c, x, y, ct, 1.0f, line, x, x1);
			y += 26;
			tt += take;
			while (*tt == ' ')
				tt++;
		}
		y += 4;
	}
	const char *yr = gl_year(g), *pb = gl_pub(g), *bd = gl_board_name(g);
	if (yr[0]) { ui_text_clip(c, x, y, ct, 0.9f, yr, x, x1); y += 26; }
	if (pb[0]) { ui_text_clip(c, x, y, ct, 0.9f, pb, x, x1); y += 26; }
	if (bd[0]) { ui_text_clip(c, x, y, ct, 0.9f, bd, x, x1); y += 26; }
	{	// (the rating: five stars and its number; a tap on a star or L / R changes it)
		y += 4;
		s_info_star_x = x;
		s_info_star_y = y - 8;
		const int w = rating_stars(c, (float)x, (float)(y - 8), INFO_STAR_R, s_gl_rate[g], COL_STAR);
		ui_text_clip(c, x + w + 10, y, s_gl_rate[g] ? ct : cd, 0.85f, s_gl_rate[g] ? rbx_rating_text(s_gl_rate[g]) : "Not rated", x, x1);
		y += 30;
	}
	{
		const rbx_list_entry *e = s_gl_e[g];
		char rf[160];
		if (e && e->rompath) {
			const char *b = e->rompath;
			for (const char *q = e->rompath; *q; q++)
				if (*q == '/' || *q == ':')
					b = q + 1;
			snprintf(rf, sizeof(rf), "%s", b);
		} else
			snprintf(rf, sizeof(rf), "%s.zip", gl_set(g));
		ui_text_clip(c, x, y, cd, 0.85f, rf, x, x1);
		y += 14;
	}
	s_info_top = y;
	const int top = info_desc_top(), bot = lb - 8;
	if (!s_info_n)
		return;
	ui_clip_y(c, top, bot);
	const int off = (int)floorf(scroll + 0.5f);
	for (int i = 0; i < s_info_n; i++) {
		const int ly = top + 18 + i * INFO_LINE_H - off;
		if (ly < top - INFO_LINE_H || ly > bot + INFO_LINE_H)
			continue;
		ui_text_clip(c, INFO_DX, ly, ct, INFO_DESC_SC, s_info_line[i], INFO_DX, x1);
	}
	ui_clip_y(c, 0, SCREEN_H);
}
// the description's part below its space (px; 0: it fits)
// the rating a tap at x, y on the Info's stars gives (the left half of a star: half of it), -1 off them
static int info_star_at(int x, int y)
{
	const float step = INFO_STAR_R * 2.2f, dx = (float)(x - s_info_star_x);
	if (y < s_info_star_y - 20 || y > s_info_star_y + 20 || dx < -6.0f || dx > 4 * step + 2 * INFO_STAR_R + 6.0f)
		return -1;
	const int k = dx < 0.0f ? 0 : (int)(dx / step) > 4 ? 4 : (int)(dx / step);   // (the star)
	const float in = dx - k * step;                                                  // (within it: left or right half)
	return k * 2 + (in < INFO_STAR_R ? 1 : 2);
}
// the user's rating for game g (the Info): kept on the card, the list's rating and its order from it
static void info_rate(int g, int half)
{
	rbx_rating_set(gl_set(g), half);
	s_gl_rate[g] = (unsigned char)half;
	RBX_LOG("rating: %s %d", gl_set(g), half);
}
static int info_overflow(int lb)
{
	const int space = (lb - 8) - info_desc_top(), need = 18 + s_info_n * INFO_LINE_H;
	return need > space ? need - space : 0;
}

// ---- the layout theme's own elements (ltheme.h): its boxes, then its texts bound to the game at the cursor. Drawn in
// the list's canvas: with the list in full, and over their area alone when the cursor moves (the rows are strips)
static uint32_t lt_col(rbx_lt_color c)
{
	switch (c.kind) {
	case RBX_LT_C_TEXT: return COL_TEXT;
	case RBX_LT_C_ITEM: return COL_ITEM;
	case RBX_LT_C_DIM: return COL_DIM;
	case RBX_LT_C_ACCENT: return COL_SEL;
	case RBX_LT_C_EDGE: return COL_EDGE;
	case RBX_LT_C_PANEL: return (COL_PANEL & 0xFFFFFFu) | 0xB0000000u;
	case RBX_LT_C_HILITE: return COL_HILITE;
	case RBX_LT_C_NONE: return 0;
	default: return c.rgba;
	}
}
static const char *lt_value(const rbx_lt_text *e, int g, char *buf, int n)
{
	if (e->bind == RBX_LT_B_TEXT)
		return e->text;
	if (g < 0)
		return "";
	const rbx_list_entry *le = s_gl_e[g];
	switch (e->bind) {
	case RBX_LT_B_TITLE: return gl_title(g);
	case RBX_LT_B_YEAR: return gl_year(g);
	case RBX_LT_B_PUBLISHER: return gl_pub(g);
	case RBX_LT_B_BOARD: return gl_board_name(g);
	case RBX_LT_B_GENRE: return le && le->genre ? le->genre : "";
	case RBX_LT_B_RATING: return rbx_rating_text(s_gl_rate[g]);
	case RBX_LT_B_STARS: return s_gl_rate[g] ? "*" : "";   // (drawn as stars: lt_text_draw)
	case RBX_LT_B_SET: return gl_set(g);
	case RBX_LT_B_DESC: return le && le->description ? le->description : "";
	case RBX_LT_B_ROM: {
		const char *b = le && le->rompath ? le->rompath : NULL;
		for (const char *q = b; q && *q; q++)
			if (*q == '/' || *q == ':')
				b = q + 1;
		if (b)
			snprintf(buf, (size_t)n, "%s", b);
		else
			snprintf(buf, (size_t)n, "%s.zip", gl_set(g));
		return buf;
	}
	case RBX_LT_B_META: {
		const char *yr = gl_year(g), *pb = gl_pub(g);
		snprintf(buf, (size_t)n, "%s%s%s", yr, yr[0] && pb[0] ? "  \xC2\xB7  " : "", pb);
		return buf;
	}
	}
	return "";
}
// one line of s that fits in w at scale sc (broken at a space when it can; a word longer than the line cut at a letter)
static int lt_line(const char *s, float sc, int w, char *line, int size)
{
	int take = 0, last_sp = -1;
	while (s[take] && s[take] != '\n' && take < size - 1) {
		line[take] = s[take];
		line[take + 1] = 0;
		if (s[take] == ' ')
			last_sp = take;
		if (ui_text_width(sc, line) > w) {
			if (last_sp > 0)
				take = last_sp;
			else
				while (take > 1 && ((unsigned char)s[take] & 0xC0) == 0x80)
					take--;
			break;
		}
		take++;
	}
	if (take < 1 && s[0] && s[0] != '\n')
		take = 1;
	snprintf(line, (size_t)size, "%.*s", take, s);
	return take;
}
// the text's lines drawn from top (its y, or under the text before); returns the bottom of what it drew (top: nothing)
static int lt_text_draw(UiCanvas *c, const rbx_lt_text *e, int g, int top)
{
	char buf[200], up[512], line[200];
	const char *s = lt_value(e, g, buf, sizeof(buf));
	if (!s || !s[0])
		return top;
	if (e->bind == RBX_LT_B_STARS) {   // (five stars as tall as the text's capitals, aligned in its width)
		const float r = 9.0f * e->scale;
		const int w = (int)(4 * r * 2.2f + 2 * r + 0.5f), lh = (int)(26.0f * e->scale + 0.5f);
		const int x = e->align == RBX_LT_CENTER ? e->x + (e->w - w) / 2 : e->align == RBX_LT_RIGHT ? e->x + e->w - w : e->x;
		const uint32_t col = op_col(lt_col(e->color), e->op);
		rating_stars(c, (float)x, (float)top + lh * 0.5f, r, s_gl_rate[g], col);
		return top + lh;
	}
	if (e->upper) {
		snprintf(up, sizeof(up), "%s", s);
		for (char *q = up; *q; q++)
			if (*q >= 'a' && *q <= 'z')
				*q = (char)(*q - 32);
		s = up;
	}
	const uint32_t col = op_col(lt_col(e->color), e->op);
	const int lh = (int)(26.0f * e->scale + 0.5f), asc = (int)(19.0f * e->scale + 0.5f);
	const int maxl = !e->wrap ? 1 : e->h > 0 ? (e->h / lh > 0 ? e->h / lh : 1) : e->lines;   // (no wrap: one line)
	int y = top + asc;
	for (int ln = 0; *s && ln < maxl && ln < e->lines; ln++) {
		const int take = lt_line(s, e->scale, e->w, line, sizeof(line));
		const char *rest = s + take;
		while (*rest == ' ')
			rest++;
		if (*rest == '\n')
			rest++;
		if (ln == maxl - 1 && *rest && take > 3) {   // (the last line that fits, more to come: "...")
			int l = (int)strlen(line);
			while (l > 0 && ui_text_width(e->scale, line) + ui_text_width(e->scale, "...") > e->w) {
				l--;
				while (l > 0 && ((unsigned char)line[l] & 0xC0) == 0x80)
					l--;
				line[l] = 0;
			}
			snprintf(line + l, sizeof(line) - (size_t)l, "...");
		}
		const int tw = ui_text_width(e->scale, line);
		const int x = e->align == RBX_LT_CENTER ? e->x + (e->w - tw) / 2 : e->align == RBX_LT_RIGHT ? e->x + e->w - tw : e->x;
		ui_text_clip(c, x, y, col, e->scale, line, e->x, e->x + e->w);
		y += lh;
		s = rest;
	}
	return y - asc;
}
// the elements' area (the boxes and texts, within the rows' band la..lb): filled with the background rows bg first when
// fill (the cursor moved: the old texts go)
static void lt_panel(UiCanvas *c, const uint32_t *bg, int la, int lb, int g, int fill)
{
	const rbx_ltheme *t = LT;
	if (!t->nbox && !t->ntext)
		return;
	if (fill) {
		int x0 = SCREEN_W, y0 = lb, x1 = 0, y1 = la, fy = 0;
		for (int i = 0; i < t->nbox + t->ntext; i++) {
			int x, y, w, h;
			if (i < t->nbox) {
				x = t->box[i].x; y = t->box[i].y; w = t->box[i].w; h = t->box[i].h;
			} else {   // (a text under the one before: as low as that one may reach)
				const rbx_lt_text *e = &t->text[i - t->nbox];
				x = e->x; y = e->follow ? fy + e->y : e->y; w = e->w;
				h = e->h > 0 ? e->h : (int)(26.0f * e->scale + 0.5f) * e->lines + 8;
				fy = y + h;
			}
			if (x < x0) x0 = x;
			if (y < y0) y0 = y;
			if (x + w > x1) x1 = x + w;
			if (y + h > y1) y1 = y + h;
		}
		if (y0 < la) y0 = la;
		if (y1 > lb) y1 = lb;
		if (x1 > SCREEN_W) x1 = SCREEN_W;
		if (x1 > x0 && y1 > y0)
			ui_fill_rows(c, bg, x0, y0, x1 - x0, y1 - y0);
	}
	ui_clip_y(c, la, lb);
	for (int i = 0; i < t->nbox; i++) {
		const rbx_lt_box *b = &t->box[i];
		rrect(c, b->x, b->y, b->w, b->h, b->radius, op_col(lt_col(b->fill), b->op));
		if (b->border_w)
			rrect_outline(c, b->x, b->y, b->w, b->h, b->radius, b->border_w, op_col(lt_col(b->border), b->op));
	}
	for (int i = 0, bot = 0; i < t->ntext; i++) {
		const rbx_lt_text *e = &t->text[i];
		bot = lt_text_draw(c, e, g, e->follow ? bot + e->y : e->y);
	}
	ui_clip_y(c, 0, SCREEN_H);
}

// the ROM folders read again behind the list (the list started from the names kept last time, rbx_games_set_cache):
// 1 reading, 2 a folder's zips changed (the list is made again), 3 the same
static volatile int s_rc_state;
static const char *const *s_rc_dirs;
static int s_rc_n;
static int rc_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	const uint64_t t0 = sceKernelGetProcessTimeWide();
	int ch = rbx_games_check_dirs(s_rc_dirs, s_rc_n);
	RBX_LOG("games: ROM folders read behind the list in %u ms: %s", (unsigned)((sceKernelGetProcessTimeWide() - t0) / 1000),
	        ch ? "changed" : "the same");
	if (!ch && rbx_games_merged_pending()) {   // (a merged set's clones, taken unchecked by the list: issue #31)
		const uint64_t t1 = sceKernelGetProcessTimeWide();
		ch = rbx_games_merged_verify(s_rc_dirs, s_rc_n) > 0;
		RBX_LOG("games: merged clones checked behind the list in %u ms%s", (unsigned)((sceKernelGetProcessTimeWide() - t1) / 1000),
		        ch ? ": some missing, the list made again" : "");
	}
	__atomic_store_n(&s_rc_state, ch ? 2 : 3, __ATOMIC_RELEASE);
	return sceKernelExitDeleteThread(0);
}
static void rc_start(const char *const *dirs, int ndirs)
{
	if (s_rc_state == 1)
		return;
	s_rc_dirs = dirs;
	s_rc_n = ndirs;
	const SceUID th = sceKernelCreateThread("rbx_romcheck", rc_thread, 0xa0, 0x8000, 0, 0, NULL);   // (low priority)
	if (th >= 0) {
		s_rc_state = 1;
		sceKernelStartThread(th, 0, NULL);
	}
}

#ifdef RBX_ENABLE_LOG
// (testing: RBX_DATA_DIR "autolist" = the game under the cursor (the last one played) started from the list after 15 s
// there, as a user starts it: the list's threads and pictures before the game, measured with "autoload")
static int al_list_go(void)
{
	static int on = -1;
	static uint64_t t0;
	if (on < 0) {
		SceIoStat st;
		on = sceIoGetstat(RBX_DATA_DIR "autolist", &st) >= 0;
		t0 = rbx_time_us();
	}
	if (!on || rbx_time_us() - t0 < 15000000)
		return 0;
	on = 0;
	RBX_LOG("autolist: the game under the cursor started");
	return 1;
}
#else
#define al_list_go() 0
#endif
const rbx_game_found *rbx_game_select(const char *const *dirs, int ndirs, const char *rom_dir, const char *notice)
{
	ensure_canvases();
	UiCanvas *c = s_cv;
	s_drawn_h = 0;   // (the in-game menu's panel left in the canvas is drawn over: drawn in full next time)
	int want = -1;
	// the ROM folders are read at the first list only (~0.3 s for 700 zips on the device: the app stopped that long on
	// each Select game). ROMs copied later: Refresh ROM list
	static int scanned, nplay_kept;
	static int game_paused;   // (the ROM folders' check behind the list waited while a game ran: on again here)
	if (game_paused) {
		rbx_games_check_pause(0);
		game_paused = 0;
	}
	if (rbx_folders_rom_changed()) {   // (a ROM folder chosen in the game's menu: the folders read again)
		ndirs = rbx_rom_dirs_refresh(&dirs);
		scanned = 0;
	}
	if (!scanned || !s_gl_n) {
		// (from the names kept last time when there: a folder of 40,848 zips takes ~135 s to read; read behind the list)
		rbx_games_set_cache(RBX_DATA_DIR "cache/", s_rc_state != 1);
		nplay_kept = gl_scan_progress(dirs, ndirs, 0);
		if (rbx_games_cache_used() || rbx_games_merged_pending())
			rc_start(dirs, ndirs);
		rbx_games_set_cache(RBX_DATA_DIR "cache/", 0);
		scanned = 1;
	}
	const int nplay = nplay_kept;
	for (int i = 0; i < s_gl_n; i++)
		if (g_settings.last_game[0] && !strcmp(g_settings.last_game, gl_set(i)))
			want = i;
	for (int i = 0; i < s_gl_n && want < 0; i++) // (no last game: the first game with a ROM)
		if (gl_playable(i))
			want = i;
	want = gl_unclone(want);
	int auto_all = 0; // the filter went to All only because no game could run
	if (!nplay && g_settings.list_filter == RBX_LIST_PLAYABLE) {
		g_settings.list_filter = RBX_LIST_ALL; // (show everything if no game can run)
		auto_all = 1;
	}
	if (want >= 0 && gl_playable(want) && !gl_visible(want))
		g_settings.list_filter = RBX_LIST_PLAYABLE; // (the cursor goes to the last game, so it must be on screen)
	static int idx[RBX_GAMES_MAX];
	int sel = 0, dirty = 1, upd = 0, group0 = gl_group(), lgen0 = rbx_lt_gen(), sort0 = g_settings.list_sort;
	int pick_go = -1;   // (a game chosen in the clone picker: played at the next frame as one chosen in the list)
	int clones0 = g_settings.list_clones;
	lt_snap_media();
	int info_on = 0, info_g = -1, info_t = 0;   // the Info shown: its game, frames since it opened
	float info_scr = 0.0f, info_from[4] = { 0 };   // (the description's scroll; the snap's box it grows from)
	int foc_g = -1, foc_t = 0, foc_req = 0;      // the focused row: its game, frames it rested there, its snap asked for
	float foc_ext = 0.0f, foc_shift = 0.0f, foc_snap = 0.0f;   // its growth (px), the text's push right, the snap's fade
	int foc_box[4] = { 0 };   // (the snap's box on the screen this frame, for the Info to grow from)
	rbx_video_info_overlay(NULL, 0, 0, 0.0f);
				rbx_video_list_hide(0.0f, 0, 0);
				rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);   // (closed: the snap back to its row at once, user 11-22; a search
				                                             // dialog opened next drew it where the Info had it)
	if (!s_info_cv)
		s_info_cv = ui_canvas(-1, 0, 0, SCREEN_W, SCREEN_H);
	rbx_video_set_ui_hide(0.0f);
	static int upd_offered; // (once per run)
	uint64_t rep = 0;
	float scr = -1, tgt = 0; // list scroll (rows): drawn position easing to the target
	// touch: down at (t_x0, t_y0), last y, moved past a tap, began over the games; drag: the games scrolled by touch
	// (the cursor follows the rows on screen), vel: rows a frame after the finger left
	int t_down = 0, t_x0 = 0, t_y0 = 0, t_last = 0, t_moved = 0, t_list = 0, t_sys = 0, t_idle = 0, t_stop = 0, drag = 0, t_idx = 0, t_idx_p = -1;
	int t_tab = 0, t_lastx = 0;   // (the touch began on the maker tab row; its last x)
	float vel = 0;
	static uint32_t *under; // the dimmed list under the options window
	int under_ok = 0;
	static uint32_t *cpk_under;   // (the dimmed list under the picker, kept: each frame then only the window is drawn)
	int cpk_ok = 0;
	int mq_sel = -1, mq_card = 0, mq_tw = 0, mq_gen = -1; // scrolling title of the selected row (marquee): its game, grown, width
	uint64_t mq_t0 = 0;                       // (when it was focused)
	int pn_g = -2;   // (the game the layout theme's texts show)
	int img_gen = -1;   // (the layout theme whose pictures are loaded: none yet this time in the list)
	int fast_ok = 0, fast_key[14] = { 0 }, hdr_sel = -1, hdr_bat = -2, bar_n = -1, sync_left = 0; // rows as strips
	float bar_scr = -1;
	s_gl_ntabs = s_gl_tab = 0;
	s_list_mode = 0;
	lt_apply_group();
	group0 = gl_group();   // (as the list is made now: not made again on the first frame)
	lgen0 = rbx_lt_gen();
	int n = gl_build(idx, want, &sel);
	ui_clear(c); // whole canvas the first time (what loading/menu left there)
	char msg[256] = { 0 };
	if (notice)
		snprintf(msg, sizeof(msg), "%s", notice);
	// the reinstall window (the enlarged memory mode missing, update.h): once per run, over the list in msg's place
	// (msg holds a mark so everything that waits for a notice waits for it too); closes after 1.5 s at the earliest
	static int memwarn_done;
	int memwarn = 0, memwarn_t = 0;
	if (rbx_mem_reinstall && !memwarn_done && !msg[0]) {
		memwarn = memwarn_done = 1;
		snprintf(msg, sizeof(msg), "!");
	}
	uint32_t prev = 0xffffffffu; // ignore until released once, so the press that launched the app does not pick right away
	int pend_refresh = 0;   // (Refresh: the scan after the list is shown again)
#ifdef RBX_ENABLE_LOG
	static uint64_t lf_end, lf_top, lf_mid;   // (a slow gap between frames: its parts, logged)
#endif
	for (;;) {
#ifdef RBX_ENABLE_LOG
		lf_top = rbx_time_us();
#endif
		if (pend_refresh && ++pend_refresh > 3) {   // (the list shown two frames without the options, then)
			pend_refresh = 0;
			focus_off();   // (no focus glow under the window)
			rbx_video_present();
			char cur[24] = "";
			if (n)
				snprintf(cur, sizeof(cur), "%s", gl_set(idx[sel]));
			const int np = gl_scan_progress(dirs, ndirs, 1);
			if (np < 0) {   // (cancelled: the list as it was)
				snprintf(msg, sizeof(msg), "%s", T("ROM list refresh cancelled"));
				dirty = 1;
				continue;
			}
			nplay_kept = np;
			if (auto_all && np && g_settings.list_filter == RBX_LIST_ALL) {
				g_settings.list_filter = RBX_LIST_PLAYABLE; // ROMs now there: back to the games that run
				auto_all = 0;
			}
			int w2 = -1;
			for (int i = 0; cur[0] && i < s_gl_n; i++)
				if (!strcmp(cur, gl_set(i)))
					w2 = i;
			n = gl_build(idx, w2, &sel);
			scr = -1; // (new list: no scroll animation)
			snprintf(msg, sizeof(msg), T("ROM list refreshed: %d game%s ready\nin %s"), np, np == 1 || !rbx_lang_english() ? "" : "s", rom_dir);
			dirty = 1;
		}
		// another grouping, layout, order or clones (the options, a theme, a settings page): the list made again at once, the
		// same game in its group (user 12-05: after Machine -> Publisher the group window still had the makers' boards and
		// L/R found no games until something else made the list again)
		if (!s_list_mode && (gl_group() != group0 || rbx_lt_gen() != lgen0 || g_settings.list_sort != sort0 ||
		                     g_settings.list_clones != clones0)) {
			RBX_LOG("list: made again (grouping %d -> %d)", group0, gl_group());
			sort0 = g_settings.list_sort;
			clones0 = g_settings.list_clones;
			group0 = gl_group();
			lgen0 = rbx_lt_gen();
			lt_snap_media();
			s_gl_tab = s_gl_mkc = 0;
			n = gl_build(idx, n ? gl_unclone(idx[sel]) : -1, &sel);
			scr = -1;
			s_sys_scr = -1;
			fast_ok = 0;
			dirty = 1;
		}
		if (s_rc_state >= 2) {   // (the ROM folders read behind the list: changed, the list made again, the cursor kept)
			const int ch = s_rc_state == 2;
			s_rc_state = 0;
			if (ch) {
				char cur[24] = "";
				if (n)
					snprintf(cur, sizeof(cur), "%s", gl_set(idx[sel]));
				rbx_games_set_cache(RBX_DATA_DIR "cache/", 1);
				nplay_kept = gl_scan(dirs, ndirs);
				rbx_games_set_cache(RBX_DATA_DIR "cache/", 0);
				if (rbx_games_merged_pending())   // (new zips in a merged folder: their clones checked behind the list too)
					rc_start(dirs, ndirs);
				if (auto_all && nplay_kept && g_settings.list_filter == RBX_LIST_ALL) {
					g_settings.list_filter = RBX_LIST_PLAYABLE;
					auto_all = 0;
				}
				int w2 = -1;
				for (int i = 0; cur[0] && i < s_gl_n; i++)
					if (!strcmp(cur, gl_set(i)))
						w2 = i;
				n = gl_build(idx, w2, &sel);
				scr = -1;
				dirty = 1;
			}
		}
		s_lt = rbx_lt();   // (the layout theme: read again when another was chosen in the options)
		{	// its pictures under the list (loaded when it changed) and its music (held while a preview video plays its own)
			static int img_ok = -1;   // (the confirm button its pictures were chosen for)
			if (img_gen != rbx_lt_gen() || img_ok != g_settings.menu_confirm) {
				img_gen = rbx_lt_gen();
				img_ok = g_settings.menu_confirm;
				static char pbuf[RBX_LT_IMAGES][200];
				const char *paths[RBX_LT_IMAGES];
				const unsigned char *pngs[RBX_LT_IMAGES];
				int lens[RBX_LT_IMAGES], rects[RBX_LT_IMAGES][4];
				for (int k = 0; k < LT->nimage; k++) {
					pngs[k] = LT->image[k].png;
					lens[k] = LT->image[k].png_len;
					snprintf(pbuf[k], sizeof(pbuf[k]), "%s%s", LT->dir, LT->image[k].path);
					paths[k] = pbuf[k];
					rects[k][0] = LT->image[k].x;
					rects[k][1] = LT->image[k].y;
					rects[k][2] = LT->image[k].w;
					rects[k][3] = LT->image[k].h;
				}
				int zs[RBX_LT_IMAGES];
				float ops[RBX_LT_IMAGES];
				for (int k = 0; k < LT->nimage; k++) {
					zs[k] = LT->image[k].z;
					ops[k] = LT->image[k].op;
					if (LT->image[k].confirm && LT->image[k].confirm != (g_settings.menu_confirm == RBX_CONFIRM_CIRCLE ? 2 : 1))
						ops[k] = 0.0f;   // (a picture for the other confirm button)
				}
				rbx_video_list_image_ops(ops, LT->nimage);
				rbx_video_list_images(paths, pngs, lens, (const int (*)[4])rects, zs, LT->dir[0] || LT->nimage ? LT->nimage : 0);
				rbx_neon_list_knobs(LT->neon_set, LT->neon);
				rbx_video_list_gradient(LT->grad, LT->ngrad, LT->grad_angle, LT->grad_radial);
				{	// the theme's font (the whole UI's letters): what was drawn is drawn again
					static char fp[200];
					const int found = LT->font[0] && lt_font_path(LT->font, fp, sizeof(fp));
					if (ui_font_set(found ? fp : NULL, LT->font_scale, LT->font_dy)) {
						s_theme_gen++;
						s_drawn_h = 0;
						dirty = 1;
					}
				}
				{	// the snap object's blank picture: the theme's, else the built-in one
					static char bp[200];
					if (LT->blank[0] == '-')
						bp[0] = 0;
					else if (LT->blank[0])
						snprintf(bp, sizeof(bp), "%s%s", LT->dir, LT->blank);
					else
						snprintf(bp, sizeof(bp), "app0:blank_snap.png");
					rbx_video_snap_blank(LT->obj[RBX_LT_O_SNAP].on || (LT->blank_set && bp[0]) ? bp : NULL);
				}
			}
			char mp[200] = "";
			if (LT->music[0] && LT->dir[0] && g_settings.theme_music)   // (Settings > Theme > Theme music off: none)
				snprintf(mp, sizeof(mp), "%s%s", LT->dir, LT->music);
			const int sv = g_settings.snd_volume > 100 ? 100 : g_settings.snd_volume;
#ifdef RBX_ENABLE_LOG
			lf_mid = rbx_time_us();
#endif
			rbx_bgm_set(mp, th_music_vol() * sv / 100, rbx_snap_kind() == RBX_SNAP_VIDEO);
			{	// the focus move's sound: the theme's, the built-in one, or none (also Settings > Theme > Cursor sound off)
				static char sp[200];
				if (LT->sfx_move[0] == '-' || !g_settings.theme_sfx)
					sp[0] = 0;
				else if (LT->sfx_move[0])
					snprintf(sp, sizeof(sp), "%s%s", LT->dir, LT->sfx_move);
				else
					snprintf(sp, sizeof(sp), "app0:sfx_move.wav");
				rbx_sfx_set(sp, LT->sfx_volume * sv / 100);
			}
		}
		{	// the header and footer bands (their palette colours at the built-in see-through)
			const uint32_t hl = LT->hdr_line.kind == RBX_LT_C_NONE ? 0 : LT->hdr_line.kind == RBX_LT_C_RGBA ? lt_col(LT->hdr_line) :
				(lt_col(LT->hdr_line) & 0xFFFFFFu) | 0xB0000000u;
			const uint32_t fl = LT->ft_line.kind == RBX_LT_C_NONE ? 0 : LT->ft_line.kind == RBX_LT_C_RGBA ? lt_col(LT->ft_line) :
				(lt_col(LT->ft_line) & 0xFFFFFFu) | 0xB0000000u;
			rbx_video_list_bands(LT->hdr_show ? GL_HDR - 8 : 0, lt_col(LT->hdr_band), hl, LT->ft_show ? GL_FOOT : 0,
				lt_col(LT->ft_band), fl);
		}
		rbx_video_list_neon(LT->background == RBX_LT_BG_NEON);   // (the list's background: the neon corridor, user 11-22; its moving parts on CPU1)
		if (LT->background == RBX_LT_BG_NEON)
			rbx_neon_kick(NEON_LIST_Y, NEON_LIST_H, rbx_menu_accent());   // (the corridor turned: walls at the top and bottom)
#ifdef RBX_ENABLE_LOG
		const uint64_t lf_t0 = rbx_time_us();   // (a slow frame's parts, logged)
		if (lf_end && lf_t0 - lf_end > 30000)
			RBX_LOG("list: slow gap %u us: end->top %u, top->mid %u, mid->t0 %u", (unsigned)(lf_t0 - lf_end),
				(unsigned)(lf_top - lf_end), (unsigned)(lf_mid > lf_top ? lf_mid - lf_top : 0),
				(unsigned)(lf_mid > lf_top ? lf_t0 - lf_mid : lf_t0 - lf_top));
		const int lf_sel = sel;
#endif
#ifdef RBX_ENABLE_LOG
		{	// (log builds, the remote device tests: the list keeps the Vita awake as a game does. Left idle on the list
			// between tests the system went to standby, the screen off, and the remote tools lost it, 2026-11-02. The
			// release build leaves the list to the system's power saving)
			static unsigned tick;
			if (++tick % 30 == 0)
				sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);
		}
#endif
		SceCtrlData pad;
		re_pad_set_latch(1);   // (a short press during a slow list frame still counts)
		re_pad_poll();
		re_pad_read_all(&pad);
		uint32_t b = pad.buttons | rbx_testpad_step(); // (log builds: the test input script)
		if (pad.ly < 128 - 48) b |= SCE_CTRL_UP;
		if (pad.ly > 128 + 48) b |= SCE_CTRL_DOWN;
		if (pad.lx < 128 - 48) b |= SCE_CTRL_LEFT;
		if (pad.lx > 128 + 48) b |= SCE_CTRL_RIGHT;
		if (pad.ry < 128 - 64) b |= RBX_LT_K_RS_UP;   // (the right stick: buttons a theme may give actions)
		if (pad.ry > 128 + 64) b |= RBX_LT_K_RS_DOWN;
		if (pad.rx < 128 - 64) b |= RBX_LT_K_RS_LEFT;
		if (pad.rx > 128 + 64) b |= RBX_LT_K_RS_RIGHT;
		if (!s_list_mode && ps_poll() && !upd) { // the PS button opens the options here too (rbx_menu_update closes them)
			msg[0] = 0;
			memwarn = 0;
			rbx_settings_use_global();
			s_list_mode = 1;
			list_options_open();
			s_pop = 0;
			s_changed = 0;
			s_prev_buttons = b;
			dirty = 1;
		}
		const uint32_t lr_prev0 = prev;   // (the L/R hold below: a new press, not a repeat)
		uint32_t pressed = key_repeat(b, b & ~prev, &rep);
		prev = b;
		if (pressed)
			dirty = 1;
		const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
		const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
		{	// a focus move (another game, system or maker): its sound
			static int ls = -1, lt = -1, lm = -1, lc = -1;
			if (!s_list_mode && !upd && !msg[0] && ls >= 0 && (ls != sel || lt != s_gl_tab || lm != s_gl_mkc || lc != s_gl_col))
				rbx_sfx_play();
			ls = sel;
			lt = s_gl_tab;
			lm = s_gl_mkc;
			lc = s_gl_col;
		}
		{	// (user 12-05) L or R held 2 s with the group bar: the groups' window. A shorter press acts at its release
			// (the group before / after, as before); its repeats wait meanwhile
			static uint32_t lr_key;
			static uint64_t lr_t0;
			static int lr_done;
			const uint32_t lr = SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER;
			if (!s_list_mode && !upd && !msg[0] && n && gl_bar() && s_gl_ntabs > 1) {
				if (!lr_key && (b & ~lr_prev0 & lr)) {
					lr_key = (pressed & SCE_CTRL_LTRIGGER) ? SCE_CTRL_LTRIGGER : SCE_CTRL_RTRIGGER;
					lr_t0 = rbx_time_us();
					lr_done = 0;
				}
				pressed &= ~lr;
				if (lr_key) {
					if (b & lr_key) {
						dirty = 1;   // (the loop goes on while it is held)
						if (!lr_done && rbx_time_us() - lr_t0 >= 2000000) {
							gpk_build();
							upd = 2;
							dirty = 1;
							lr_done = 1;
						}
					} else {
						if (!lr_done)
							pressed |= lr_key;
						lr_key = 0;
					}
				}
			} else
				lr_key = 0;
		}
		if (!s_list_mode && !upd && !msg[0])   // the UI theme's buttons for the list's actions
			pressed = lt_controls(pressed, ok, back);
		pressed &= ~(RBX_LT_K_RS_UP | RBX_LT_K_RS_DOWN | RBX_LT_K_RS_LEFT | RBX_LT_K_RS_RIGHT);
		s_lt_input = b != 0;
		if (pressed && s_uif > 0.3f)   // (the UI gone over the background snap: the first press only brings it back)
			pressed = 0;
		{	// touch: a tap picks a maker tab, a system, a game (tapped again: it starts) or the settings button, or closes a
			// notice; a drag over the games scrolls them (and goes on a little after the finger leaves)
			int tx[6], ty[6];
			const int tn = touch_read(tx, ty);
			if (tn)
				s_lt_input = 1;
			touch_fx(tn, tx[0], ty[0]);
			// (la_t..lb_t: the rows' band, a layout theme's own; fb_t: the footer's top)
			const int la_t = lt_la(gl_tabs() ? LT->tab_h : 0), lb_t = lt_lb(), fb_t = SCREEN_H - GL_FOOT;
			const int idle = !upd && !s_list_mode && !msg[0] && !info_on;
			if (tn && !t_down) {
				t_down = 1;
				t_x0 = tx[0];
				t_y0 = t_last = ty[0];
				t_moved = 0;
				t_stop = (drag && vel != 0.0f) || s_tab_vel != 0.0f || s_sys_vel != 0.0f; // (a touch that stops a glide is not a tap)
				vel = 0;
				s_tab_vel = 0;
				s_sys_vel = 0;
				s_sys_fling = 0;
				t_idle = idle; // (a finger that closed the options is not a tap on the list)
				s_cpk_drag = upd == 2;   // (the clone picker: its rows dragged, a tap chooses)
				if (s_cpk_drag)   // (the focus moves at the finger's release, as the options' rows do: user 12-05)
					s_cpk_vel = 0.0f;
				t_list = idle && tx[0] >= GL_X && tx[0] < BAR_X + 16 && ty[0] >= la_t && ty[0] < lb_t;
				idx_update(idx, n, sel);
				t_idx = idle && LT->index && n && s_idx_a > 0.1f && s_idx_m && tx[0] >= IDX_X && tx[0] < IDX_X + IDX_CW + 8 &&
				        ty[0] >= la_t && ty[0] < lb_t;
				if (t_idx) {   // (the index shown: a finger on it is not a drag of the rows nor a tap on a row; the button
					t_list = 0;   // under it as drawn now, before the column grows)
					s_idx_vel = 0;
					t_idx_p = idx_at(la_t, lb_t, ty[0]);
				}
				t_tab = idle && gl_tabs() && ty[0] >= TAB_Y && ty[0] < TAB_Y + LT->tab_h;
				t_lastx = tx[0];
				t_sys = idle && !gl_all() && tx[0] >= SYS_X && tx[0] < SYS_X + SYS_W && ty[0] >= SYS_A(la_t) && ty[0] < SYS_B(lb_t);
			} else if (tn) {
				if (abs(ty[0] - t_y0) > 12 || abs(tx[0] - t_x0) > 12)
					t_moved = 1;
				if (t_moved && t_list && n) {
					const float d = (float)(ty[0] - t_last) / GL_LINE;
					tgt -= d;
					if (!s_touch_held) // (the finger's speed over its last frames)
						vel = vel * 0.5f - d * 0.5f;
					drag = 1;
				}
				if (t_moved && t_tab) {   // (the tab row follows the finger, within its ends)
					const float dx = (float)(tx[0] - t_lastx);
					s_tab_tgt -= dx;
					if (!s_touch_held) // (the finger's speed over its last frames)
						s_tab_vel = s_tab_vel * 0.5f - dx * 0.5f;
					if (s_tab_tgt > s_tab_max) s_tab_tgt = s_tab_max;
					if (s_tab_tgt < 0.0f) s_tab_tgt = 0.0f;
					s_tab_cur = s_tab_tgt;
				}
				t_lastx = tx[0];
				if (t_moved && t_sys) {   // (the systems column moves with the finger; the current system is kept)
					const float sd = (float)(ty[0] - t_last) / GL_LINE;
					s_sys_tgt -= sd;
					if (!s_touch_held) // (the finger's speed over its last frames)
						s_sys_vel = s_sys_vel * 0.5f - sd * 0.5f;
					s_sys_drag = 1;
				}
				if (t_moved && s_cpk_drag) {   // (the clone picker's rows follow the finger)
					const float d = (float)(ty[0] - t_last) / CPK_ROW;
					s_cpk_pos -= d;
					if (!s_touch_held)
						s_cpk_vel = s_cpk_vel * 0.5f - d * 0.5f;
				}
				if (t_moved && t_idx) {   // (the index's column follows the finger, in buttons)
					const float d = (float)(ty[0] - t_last) / idx_pitch();
					s_idx_pos -= d;
					if (!s_touch_held)
						s_idx_vel = s_idx_vel * 0.5f - d * 0.5f;
				}
				t_last = ty[0];
			} else if (t_down) {
				t_down = 0;
				if (t_idx) {   // the index: a tap on a button puts the cursor on the first game of its character
					if (!t_moved && !t_stop)
						s_idx_snap = t_idx_p;   // (a tap: that button to the middle, the list to it)
					else
						s_idx_vel = flick_boost(s_idx_vel);
					t_moved = 1;   // (not a tap on the list)
				}
				t_idx = 0;
				if (s_cpk_drag) {   // the clone picker: a flick glides, a tap chooses (again: plays), outside closes
					s_cpk_drag = 0;
					if (upd == 2) {
						if (t_moved)
							s_cpk_vel = flick_boost(s_cpk_vel);
						else {
							const int r = cpk_tap(t_x0, t_y0);
							RBX_LOG("cpk: tap %d,%d -> %d, chosen %d", t_x0, t_y0, r, s_cpk_sel);
							dirty = 1;
							if (r > 0)
								pressed |= ok;
							else if (r < 0)
								pressed |= back;
						}
					}
					t_moved = 1;   // (not a tap on anything else)
				}
				if (t_moved && drag)
					vel = flick_boost(vel);
				if (t_moved && t_tab)   // (in rows of the list's height: the same boost as its flicks)
					s_tab_vel = flick_boost(s_tab_vel / GL_LINE) * GL_LINE;
				else
					s_tab_vel = 0;
				if (t_moved && t_sys) {
					s_sys_vel = flick_boost(s_sys_vel);
					s_sys_fling = 1;
				} else
					s_sys_vel = 0;
				if (!t_moved && t_stop)
					; // (it only stopped the list)
				else if (!t_moved && msg[0])
					pressed |= ok;   // (closes it)
				else if (!t_moved && info_on && info_g >= 0 && info_star_at(t_x0, t_y0) >= 0) {   // (a star: that rating; the same
					const int h = info_star_at(t_x0, t_y0);                                           // again: none)
					info_rate(info_g, h == s_gl_rate[info_g] ? 0 : h);
					info_scr = -1.0f;
					dirty = 1;
				} else if (!t_moved && info_on && (t_y0 >= fb_t || ft_at(t_x0, t_y0) >= 0)) {   // (the Info's footer buttons and the
					const int gdx = t_x0 - GEAR_CX, gdy = t_y0 - GEAR_CY;                     // settings button)
					if (gdx * gdx + gdy * gdy < 30 * 30)
						pressed |= SCE_CTRL_START;
					else if (ft_at(t_x0, t_y0) >= 0)
						pressed |= s_ft_key[ft_at(t_x0, t_y0)];
				} else if (!t_moved && idle && t_idle) {
					const int x = t_x0, y = t_y0;
					const int gdx = x - GEAR_CX, gdy = y - GEAR_CY;
					if (gdx * gdx + gdy * gdy < 30 * 30)
						pressed |= SCE_CTRL_START;
					else if (y < GL_HDR)
						; // (the header: the battery now; the filter is the footer's SELECT pill)
					else if (ft_at(x, y) >= 0 || y >= fb_t) { // the footer's buttons (where the theme puts them)
						if (ft_at(x, y) >= 0)
							pressed |= s_ft_key[ft_at(x, y)];
					} else if (gl_tabs() && y >= TAB_Y && y < TAB_Y + LT->tab_h) {   // a maker tab
						for (int t = 0; t < s_gl_nmk; t++)
							if (x >= s_tab_x0[t] && x < s_tab_x1[t] && t != s_gl_mkc) {
								if (n)
									gl_last_set(idx[sel]);
								n = gl_goto(idx, &sel, t, 0);
								scr = -1;
							}
					} else if (gl_bar() && (s_gl_ntabs > 1 || (gl_tabbed() && s_gl_nmk > 1)) &&
					           gb_hit(gl_tabs() ? LT->tab_h : 0, x, y)) {   // the group bar: a side
						if (n)
							gl_last_set(idx[sel]);
						int r[4];
						gb_rect(gl_tabs() ? LT->tab_h : 0, r);
						if (x >= r[0] + 36 && x < r[0] + r[2] - 36) {   // (the name: the groups' window, user 12-05)
							gpk_build();
							upd = 2;
							dirty = 1;   // (drawn now: without it the window was open but not on the screen until an input)
						} else if (s_gl_ntabs > 1) {   // (the arrows: the group before / after, as before)
							n = gl_goto(idx, &sel, s_gl_mkc, wrap(s_gl_tab + (x < r[0] + r[2] / 2 ? -1 : 1), s_gl_ntabs));
							scr = -1;
						}
					} else if (y >= SYS_A(la_t) && y < SYS_B(lb_t) && x >= SYS_X && x < SYS_X + SYS_W && !gl_all()) {   // a system
						const int t = (int)floorf((float)(y - SYS_A(la_t) - GL_LPAD) / GL_LINE + s_sys_scr);
						if (t >= 0 && t < s_gl_ntabs) {
							if (t != s_gl_tab) {
								if (n)
									gl_last_set(idx[sel]);
								n = gl_goto(idx, &sel, s_gl_mkc, t);
								scr = -1;
							}
							s_gl_col = 0;
						}
					} else if (y < fb_t && n && LT->obj[RBX_LT_O_SNAP].on && x >= LT->obj[RBX_LT_O_SNAP].x &&
					           x < LT->obj[RBX_LT_O_SNAP].x + LT->obj[RBX_LT_O_SNAP].w && y >= LT->obj[RBX_LT_O_SNAP].y &&
					           y < LT->obj[RBX_LT_O_SNAP].y + LT->obj[RBX_LT_O_SNAP].h) {   // (the theme's snap: the Info)
						pressed |= FT_INFO;
					} else if (y >= la_t && y < lb_t && n && x >= GL_X && x < BAR_X + 16) {   // a game
						// (the rows under the focused one sit lower by its growth)
						const int fx = (int)(foc_ext + 0.5f), ytop = la_t + 18 + (int)floorf(((float)sel - scr) * GL_LINE + 0.5f);
						int i = (int)floorf((float)(y - la_t - 18) / GL_LINE + scr);
						if (i > sel)
							i = y < ytop + GL_LINE + fx ? sel : (int)floorf((float)(y - la_t - 18 - fx) / GL_LINE + scr);
						if (i >= 0 && i < n) {
							if (x < GL_X + 44)
								pressed |= SCE_CTRL_SQUARE; // (its star)
							else if (i == sel && s_gl_col == 1)
								pressed |= ok;
							sel = i;
							s_gl_col = 1;
							drag = 0;
						}
					}
				}
			}
			{
				const int r = idx_frame(idx, n, &sel, idle && LT->index, t_down && t_idx,
				                        (t_down && t_moved && t_list) || (drag && vel != 0.0f), (pressed & ~(SCE_CTRL_START | SCE_CTRL_SELECT)) != 0);
				if (r)
					dirty = 1;
				if (r & 2) {
					s_gl_col = 1;
					drag = 0;
					vel = 0;
				}
			}
			if (tn || t_down)
				dirty = 1;
		}
		{	// the Info (user 11-22): the footer's button opens it; up / down another game, confirm starts it, cancel
			// closes it, search and favourite as in the list (the other keys do nothing under it)
			const int cur = n ? idx[sel] : -1;
			const int can = !upd && !s_list_mode && !msg[0];
			if (info_on && !can) {
				info_on = 0;
				rbx_video_info_overlay(NULL, 0, 0, 0.0f);
				rbx_video_list_hide(0.0f, 0, 0);
				rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);   // (closed: the snap back to its row at once, user 11-22; a search
				                                             // dialog opened next drew it where the Info had it)
			} else if (info_on) {
				if (pressed & back) {
					info_on = 0;
					pressed = 0;
					rbx_video_info_overlay(NULL, 0, 0, 0.0f);
				rbx_video_list_hide(0.0f, 0, 0);
				rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);   // (closed: the snap back to its row at once, user 11-22; a search
				                                             // dialog opened next drew it where the Info had it)
				} else if (pressed & (SCE_CTRL_UP | SCE_CTRL_DOWN | SCE_CTRL_LEFT | SCE_CTRL_RIGHT)) {   // (left / right too)
					const int ns = sel + ((pressed & (SCE_CTRL_UP | SCE_CTRL_LEFT)) ? -1 : 1);
					if (n && ns >= 0 && ns < n && ns != sel) {
						sel = ns;
						info_g = idx[sel];
						info_scr = -1.0f;   // (drawn again below)
						const rbx_list_entry *e = s_gl_e[info_g];
						info_wrap(e ? e->description : NULL, INFO_DX1 - INFO_DX);
						rbx_video_set_preview(gl_set(info_g), gl_unported(info_g) ? NULL : rbx_core_game_parent(s_found[info_g].game));
						foc_req = 1;
						if (info_t > 24)
							info_t = 24;   // (the description's scroll from its start; the snap stays in its place)
					}
					pressed = 0;
				} else if (pressed & (ok | SCE_CTRL_TRIANGLE)) {   // (the game started, or the search: as in the list)
					info_on = 0;
					rbx_video_info_overlay(NULL, 0, 0, 0.0f);
				rbx_video_list_hide(0.0f, 0, 0);
				rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);   // (closed: the snap back to its row at once, user 11-22; a search
				                                             // dialog opened next drew it where the Info had it)
					pressed &= ok | SCE_CTRL_TRIANGLE;
				} else if ((pressed & (SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER)) && info_g >= 0) {   // the rating: half a star
					const int h = s_gl_rate[info_g] + ((pressed & SCE_CTRL_LTRIGGER) ? -1 : 1);
					info_rate(info_g, h < 0 ? 0 : h > 10 ? 10 : h);
					info_scr = -1.0f;
					pressed = 0;
				} else if (pressed & SCE_CTRL_START) {   // (the options: as in the list, the Info closed)
					info_on = 0;
					rbx_video_info_overlay(NULL, 0, 0, 0.0f);
					rbx_video_list_hide(0.0f, 0, 0);
					rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);
					pressed &= SCE_CTRL_START;
				} else
					pressed &= SCE_CTRL_SQUARE;
			} else if (pressed & FT_INFO) {
				pressed &= ~FT_INFO;
				if (cur >= 0 && can) {
					s_gl_col = 1;
					info_on = 1;
					info_g = cur;
					info_t = 0;
					info_scr = -1.0f;   // (drawn below)
					const rbx_list_entry *e = s_gl_e[cur];
					info_wrap(e ? e->description : NULL, INFO_DX1 - INFO_DX);
					// (the snap grows from its box in the row, or from the row's left when it was not shown yet)
					for (int k = 0; k < 4; k++)
						info_from[k] = (float)foc_box[k];
					if (!foc_req) {
						rbx_video_set_preview(gl_set(cur), gl_unported(cur) ? NULL : rbx_core_game_parent(s_found[cur].game));
						foc_req = 1;
					}
				}
			}
			if (!info_on)
				info_g = -1;
			else {
				info_t++;
				// the description's overflow: 3 s still, up at 0.5 px a frame, 3 s still at the end, then from the top
				const int over = info_overflow(SCREEN_H - GL_FOOT);
				const int move = over * 2, cyc = 180 + move + 180;
				const int ph = over > 0 ? (info_t > 20 ? (info_t - 20) % cyc : 0) : -1;
				const float ns = ph < 180 ? 0.0f : ph < 180 + move ? (float)(ph - 180) * 0.5f : (float)over;
				// the Info's own texture: drawn when it opens and when the description moves a pixel; its fade and the
				// snap's growth are the GPU's (the list under it goes on as strips: no full redraw of the canvas)
				static int igen = -1;
				const int lbi = SCREEN_H - GL_FOOT;
				UiCanvas *const icv = s_info_cv;
				if (icv && (info_scr < 0.0f || igen != s_theme_gen ||
					(int)floorf(ns + 0.5f) != (int)floorf(info_scr + 0.5f))) {
					ui_clear(icv);   // (see-through: the neon corridor under it, user 11-22)
					info_draw(icv, info_g, lbi, 1000, ns);
					ui_commit(icv);
					igen = s_theme_gen;
				}
				info_scr = ns;
				const float fa = info_t >= 15 ? 1.0f : (float)info_t / 15.0f;
				rbx_video_info_overlay(icv ? ui_tex(icv) : NULL, GL_HDR, lbi, fa);
				rbx_video_list_hide(fa, GL_HDR, lbi);   // (the rows fade out as it comes)
			}
		}
		if (!upd && !upd_offered && !s_list_mode && !msg[0] && rbx_update_ready()) {
			upd = upd_offered = 1; // a newer release: Update / Close / Skip this version
			upd_wrap(rbx_update_notes());
			s_upd_scroll = s_upd_btn = 0;
			dirty = 1;
		}
#ifdef RBX_ENABLE_LOG
		{   // (test: the data folder's "cpkopen": the picker of the first game with clones, once; its taps logged)
			static int cpk_test;
			SceIoStat cst;
			if (!cpk_test && !upd && n && gl_bar() && s_gl_ntabs > 1 && sceIoGetstat(RBX_DATA_DIR "gpkopen", &cst) >= 0) {
				cpk_test = 1;   // (the groups' window instead)
				gpk_build();
				upd = 2;
				RBX_LOG("gpk: test open, %d groups", s_cpk_n);
			}
			if (!cpk_test && !upd && n && (cpk_test = 1) && sceIoGetstat(RBX_DATA_DIR "cpkopen", &cst) >= 0) {
				for (int i = 0; i < s_gl_n; i++)
					if (cpk_build(i) > 0) {
						upd = 2;
						RBX_LOG("cpk: test open %s, %d versions", gl_set(i), s_cpk_n);
						break;
					}
			}
		}
#endif
		if (upd == 2) {   // the clone picker
			if ((pressed & SCE_CTRL_UP) && s_cpk_n) s_cpk_sel = wrap(s_cpk_sel - 1, s_cpk_n);
			if ((pressed & SCE_CTRL_DOWN) && s_cpk_n) s_cpk_sel = wrap(s_cpk_sel + 1, s_cpk_n);
			if (pressed & SCE_CTRL_LEFT) s_cpk_sel = s_cpk_sel >= CPK_VIS ? s_cpk_sel - CPK_VIS : 0;
			if ((pressed & SCE_CTRL_RIGHT) && s_cpk_n) s_cpk_sel = s_cpk_sel + CPK_VIS < s_cpk_n ? s_cpk_sel + CPK_VIS : s_cpk_n - 1;
			if (pressed & (SCE_CTRL_UP | SCE_CTRL_DOWN | SCE_CTRL_LEFT | SCE_CTRL_RIGHT)) {   // (the chosen row in sight)
				s_cpk_vel = 0.0f;
				s_cpk_touched = -1;
				if ((float)s_cpk_sel < s_cpk_pos) s_cpk_pos = (float)s_cpk_sel;
				if ((float)s_cpk_sel > s_cpk_pos + CPK_VIS - 1) s_cpk_pos = (float)(s_cpk_sel - CPK_VIS + 1);
			}
			if (s_cpk_drag || s_cpk_vel != 0.0f || pressed)
				dirty = 1;
			cpk_step();
			if (pressed & back)
				upd = 0;
			else if ((pressed & ok) && s_cpk_n && s_cpk_grp) {   // (a group chosen: the list goes to it)
				upd = 0;
				s_cpk_grp = 0;
				dirty = 1;
				if (s_gpk_all) {   // (a board of any maker: its maker's tab first, then the board among its groups)
					const int mk = s_gpk_mk[s_cpk_sel];
					const char *nm = s_gpk_nm[s_cpk_sel];
					if (mk != s_gl_mkc || strcmp(s_gl_tabs[s_gl_tab], nm)) {
						if (n)
							gl_last_set(idx[sel]);
						if (mk != s_gl_mkc)
							n = gl_goto(idx, &sel, mk, 0);
						for (int t = 0; t < s_gl_ntabs; t++)
							if (!strcmp(s_gl_tabs[t], nm)) {
								if (t != s_gl_tab)
									n = gl_goto(idx, &sel, s_gl_mkc, t);
								break;
							}
						scr = -1;
					}
				} else if (s_cpk_g[s_cpk_sel] != s_gl_tab) {
					if (n)
						gl_last_set(idx[sel]);
					n = gl_goto(idx, &sel, s_gl_mkc, s_cpk_g[s_cpk_sel]);
					scr = -1;
				}
				RBX_LOG("gpk: group %d", s_cpk_sel);
			} else if ((pressed & ok) && s_cpk_n) {
				upd = 0;
				pick_go = s_cpk_g[s_cpk_sel];   // (played below, as a game chosen in the list)
				RBX_LOG("cpk: play %d (pressed 0x%08x)", s_cpk_sel, (unsigned)pressed);
			}
		} else if (upd) {
			extern int rbx_update_auto;
			static int auto_step;
			if (rbx_update_auto && auto_step++ == 2) { // test: the window drawn, saved, then Update
				ui_save_ppm(c, RBX_DATA_DIR "upd.ppm", UI_RGBA(0, 0, 0, 0xFF));
				s_upd_btn = 0;
				pressed |= ok;
			}
			if ((pressed & SCE_CTRL_UP) && s_upd_scroll > 0) s_upd_scroll--;
			if ((pressed & SCE_CTRL_DOWN) && s_upd_scroll + UPD_VIS < s_upd_n) s_upd_scroll++;
			if (pressed & SCE_CTRL_LEFT) s_upd_btn = wrap(s_upd_btn - 1, 3);
			if (pressed & SCE_CTRL_RIGHT) s_upd_btn = wrap(s_upd_btn + 1, 3);
			if (pressed & back)
				upd = 0;
			else if (pressed & ok) {
				upd = 0;
				if (s_upd_btn == 2)
					rbx_update_skip();
				else if (s_upd_btn == 0) {
					focus_off();
					const char *err = rbx_update_install(upd_progress); // (returns only on failure)
					RBX_LOG("update: failed: %s", err);
					snprintf(msg, sizeof(msg), T("Update failed: %s\nThis version stays installed"), err);
				}
			}
		} else if (s_list_mode) { // options (Display / Controls / Refresh, global settings. Saved by rbx_menu_update on close)
			const rbx_menu_result mr = rbx_menu_update(b);
			// (the touch layout editor changes without a button press, and touching Done leaves it the same way; only the
			// editor's own changes were taken here, so after Done the editor stayed on the screen until a button)
			if (s_dirty) {
				s_dirty = 0;
				dirty = 1;
			}
			if (mr != RBX_MENU_STAY) {
				s_list_mode = 0;
				list_options_keep();   // (reopened there)
				s_page = PAGE_MAIN;
				ui_clear(c);
				lt_apply_group();
			}
			if (mr == RBX_MENU_EXIT) {   // (Exit in the list's options: no game, main closes the app)
				focus_off();
				rbx_video_set_preview(NULL, NULL);
				return NULL;
			}
			int folders = 0;   // (a ROM folder chosen in Settings: read as Refresh does)
			if (mr != RBX_MENU_STAY && rbx_folders_rom_changed()) {
				ndirs = rbx_rom_dirs_refresh(&dirs);
				folders = 1;
			}
			if (mr == RBX_MENU_REFRESH || folders) { // ROMs copied while the app runs: the options closed, the list
				pend_refresh = 1;                    // drawn first, then the scan in a window over it (user 12-02)
				dirty = 1;
			}
		} else if (msg[0]) { // notice box: any button closes it
			if (memwarn && memwarn_t < 90) {   // (the reinstall window: read first)
				if (++memwarn_t == 90)
					dirty = 1;   // (its "Press any button" appears)
			} else if (pressed & (ok | back | SCE_CTRL_START | SCE_CTRL_TRIANGLE)) {
				msg[0] = 0;
				memwarn = 0;
			}
		} else {
			if (pressed) {
				drag = s_sys_drag = 0;   // (the buttons take the lists back from a touch scroll)
				s_sys_vel = 0;
				vel = 0;   // (and stop its glide: a speed left over made the next tap only "stop the list")
				s_tab_vel = 0;
			}
			if (s_gl_col == 0) {   // the systems: up/down another one (its games shown at once), right / OK to its games
				if (s_gl_ntabs > 1 && (pressed & (SCE_CTRL_UP | SCE_CTRL_DOWN))) {
					if (n)
						gl_last_set(idx[sel]);
					n = gl_goto(idx, &sel, s_gl_mkc, wrap(s_gl_tab + ((pressed & SCE_CTRL_UP) ? -1 : 1), s_gl_ntabs));
					scr = -1;
				}
				if (n && (pressed & ((SYS_X > GL_X ? SCE_CTRL_LEFT : SCE_CTRL_RIGHT) | ok))) {   // (towards the games: where they are)
					s_gl_col = 1;
					pressed &= ~ok;
				}
			} else {
				if (n && (pressed & SCE_CTRL_UP)) sel = wrap(sel - 1, n);
				if (n && (pressed & SCE_CTRL_DOWN)) sel = wrap(sel + 1, n);
				if (gl_all()) {   // (no groups, or a theme's group bar: Left / Right a page; L / R the bar's group, below.
				                  // User 12-03: the bar's Left / Right as groups differed from the other layouts)
					if (n && (pressed & SCE_CTRL_LEFT)) sel = sel >= 9 ? sel - 9 : 0;
					if (n && (pressed & SCE_CTRL_RIGHT)) sel = sel + 9 < n ? sel + 9 : n - 1;
				} else if (pressed & ((SYS_X > GL_X ? SCE_CTRL_RIGHT : SCE_CTRL_LEFT) | back))   // (towards the boards column)
					s_gl_col = 0;
			}
			if (s_gl_ntabs > 1 && (gl_bar() || !gl_all()) && (pressed & (VK_PREV_GROUP | VK_NEXT_GROUP))) {   // (theme keys)
				if (n)
					gl_last_set(idx[sel]);
				n = gl_goto(idx, &sel, s_gl_mkc, wrap(s_gl_tab + ((pressed & VK_PREV_GROUP) ? -1 : 1), s_gl_ntabs));
				scr = -1;
			} else if (n && (pressed & (VK_PAGE_UP | VK_PAGE_DOWN))) {
				sel = (pressed & VK_PAGE_UP) ? (sel >= 9 ? sel - 9 : 0) : (sel + 9 < n ? sel + 9 : n - 1);
			} else if (gl_bar() && s_gl_col == 1 && (s_gl_ntabs > 1 || s_gl_nmk > 1) &&
			           (pressed & (SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER))) {   // the group bar: L/R its group (the makers' in turn)
				const int dir = (pressed & SCE_CTRL_LTRIGGER) ? -1 : 1, t = s_gl_tab + dir;
				if (n)
					gl_last_set(idx[sel]);
				if ((t < 0 || t >= s_gl_ntabs) && s_gl_nmk > 1) {   // (past the maker's first or last group: the next maker's)
					n = gl_goto(idx, &sel, wrap(s_gl_mkc + dir, s_gl_nmk), 0);
					if (dir < 0 && s_gl_ntabs > 1)
						n = gl_goto(idx, &sel, s_gl_mkc, s_gl_ntabs - 1);
				} else
					n = gl_goto(idx, &sel, s_gl_mkc, wrap(t, s_gl_ntabs));
				scr = -1;
			} else if (s_gl_nmk > 1 && (pressed & (SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER))) {   // L/R: another maker
				if (n)
					gl_last_set(idx[sel]);
				n = gl_goto(idx, &sel, wrap(s_gl_mkc + ((pressed & SCE_CTRL_LTRIGGER) ? -1 : 1), s_gl_nmk), 0);
				scr = -1;
			} else if (pressed & (SCE_CTRL_LTRIGGER | SCE_CTRL_RTRIGGER)) {   // (user 12-06) L/R with nothing else to do (no
				// maker tabs): a page, in the games or in the groups column
				const int up = (pressed & SCE_CTRL_LTRIGGER) != 0;
				if (s_gl_col == 0 && s_gl_ntabs > 1) {
					const int t = up ? (s_gl_tab >= 9 ? s_gl_tab - 9 : 0) : (s_gl_tab + 9 < s_gl_ntabs ? s_gl_tab + 9 : s_gl_ntabs - 1);
					if (t != s_gl_tab) {
						if (n)
							gl_last_set(idx[sel]);
						n = gl_goto(idx, &sel, s_gl_mkc, t);
						scr = -1;
					}
				} else if (n && g_settings.list_lr == RBX_LR_LETTER && g_settings.list_sort != RBX_SORT_RATING)
					sel = letter_step(idx, n, sel, up ? -1 : 1);   // (Settings > L/R in the list; by rating: no letters)
				else if (n)
					sel = up ? (sel >= 9 ? sel - 9 : 0) : (sel + 9 < n ? sel + 9 : n - 1);
			} else if (pressed & SCE_CTRL_SELECT) { // filter: Playable -> All -> Favorites (current game kept if visible)
				g_settings.list_filter = wrap(g_settings.list_filter + 1, RBX_LIST_FILTER_COUNT);
				auto_all = 0;
				rbx_settings_save();
				n = gl_build(idx, n ? idx[sel] : -1, &sel);
				scr = -1;
			} else if (n && (pressed & SCE_CTRL_SQUARE)) { // favorite on/off (if it drops out of Favorites the cursor moves on)
				const int cur = idx[sel];
				rbx_fav_toggle(gl_set(cur));
				int w2 = cur;
				if (g_settings.list_filter == RBX_LIST_FAVORITES && !gl_visible(cur))
					w2 = sel + 1 < n ? idx[sel + 1] : (sel > 0 ? idx[sel - 1] : -1);
				n = gl_build(idx, w2, &sel);
			} else if (pressed & SCE_CTRL_TRIANGLE) {   // search; again: the whole list, at the game chosen in the results
				const int cur = n ? idx[sel] : -1;
				if (s_search[0]) {
					s_search[0] = 0;
					n = gl_build(idx, cur, &sel);
					scr = -1;
				} else {
					char q[sizeof(s_search)];
					if (rbx_ime_input("Search: ROM name or title", "", q, sizeof(q)) && q[0]) {
						snprintf(s_search, sizeof(s_search), "%s", q);
						snprintf(s_search_tab, sizeof(s_search_tab), T("Search: %s"), q);
						n = gl_build(idx, -1, &sel);
						scr = -1;
						if (!n) {
							snprintf(msg, sizeof(msg), T("No game matches \"%s\""), q);
							s_search[0] = 0;
							n = gl_build(idx, cur, &sel);
						}
					}
					ui_clear(c);
					fast_ok = 0;   // (the canvas cleared: drawn again in full. A cancelled search kept the strips' key
					               // and left the background, the tabs and the footer black)
				}
				dirty = 1;
			} else if (pressed & FT_ABOUT) {   // the footer's About: the options' About page, closed straight back to the list
				s_mt_block = rbx_time_us() + 400000;
				rbx_settings_use_global();
				s_list_mode = 1;
				s_page = PAGE_MAIN;
				s_sel = s_main_sel = 0;
				go_page(PAGE_ABOUT);
				s_about_scroll = 0;
				s_about_direct = 1;
				s_pop = 0;
				s_changed = 0;
				s_prev_buttons = b;
				dirty = 1;
			} else if (pressed & SCE_CTRL_START) { // options: edit and save global settings only
				s_mt_block = rbx_time_us() + 400000; // (a tap on the settings button is not a tap on the options)
				rbx_settings_use_global();
				s_list_mode = 1;
				list_options_open();
				s_pop = 0;
				s_changed = 0;
				s_prev_buttons = b; // (so the START press does not act inside options)
				dirty = 1;   // (drawn now: without it the options showed at the next input, a stick moved)
			} else if ((n && ((s_gl_col == 1 && (pressed & ok)) || al_list_go())) || pick_go >= 0) {
				const int picked = pick_go >= 0, g = picked ? pick_go : idx[sel];
				pick_go = -1;
				if (!picked && g_settings.list_clones && g_settings.clone_pick && cpk_build(g) > 0) {
					upd = 2;   // (a parent with clones: the clone picker first)
					dirty = 1;
				} else {
				gl_last_set(g);
				if (gl_playable(g)) {
					// the list stays on the screen until the loading screen's first frame replaces it (it takes the
					// row strips away with it). Hiding it here showed a black screen while the game's settings were
					// read and the loading screen's background was decoded
					s_drawn_h = 0;
					focus_off();
					rbx_video_set_preview(NULL, NULL);
					rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);
					rbx_video_info_overlay(NULL, 0, 0, 0.0f);
				rbx_video_list_hide(0.0f, 0, 0);
				rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);   // (closed: the snap back to its row at once, user 11-22; a search
				                                             // dialog opened next drew it where the Info had it)
					rbx_video_list_neon(0);
					if (!game_paused) {   // (the ROM folders' check behind the list waits while the game runs)
						rbx_games_check_pause(1);
						game_paused = 1;
					}
					return &s_found[g];
				}
				if (gl_unported(g))
#ifdef RBX_ENABLE_LOG
					snprintf(msg, sizeof(msg), T("Not ported to ReBOX yet: %s\n(MAME driver %s.cpp)"), gl_title(g),
						s_gl_e[g]->port);
#else
					snprintf(msg, sizeof(msg), T("Not ported to ReBOX yet: %s\n(MAME driver %s)"), gl_title(g),
						s_gl_e[g]->port);
#endif
				else {
					const char *par = rbx_core_game_parent(s_found[g].game);
					snprintf(msg, sizeof(msg), T("ROM not found: %s.zip%s%s%s\nPut the ROM zip in %s"), gl_set(g),
						par ? T("  (clone of ") : "", par ? par : "", par ? ")" : "", rom_dir);
				}
				}
			}
		}
		focus_tick();
		const int bat = bat_poll(); // (the header shows it; a new value redraws the header line)
		{	// the maker tab row gliding to its target (each frame: the fast list path redraws when its slide changes)
			if (!t_down && s_tab_vel != 0.0f) {   // (after a flick: it goes on, slowing down, and stops at its ends)
				s_tab_tgt += s_tab_vel;
				s_tab_vel *= 0.95f;
				if (fabsf(s_tab_vel) < 0.5f || s_tab_tgt <= 0.0f || s_tab_tgt >= s_tab_max)
					s_tab_vel = 0;
				if (s_tab_tgt > s_tab_max) s_tab_tgt = s_tab_max;
				if (s_tab_tgt < 0.0f) s_tab_tgt = 0.0f;
				s_tab_cur = s_tab_tgt;
				dirty = 1;
			}
			if (s_tab_tgt > s_tab_max) s_tab_tgt = s_tab_max;
			if (s_tab_tgt < 0.0f) s_tab_tgt = 0.0f;
			s_tab_cur += (s_tab_tgt - s_tab_cur) * 0.3f;
			if (fabsf(s_tab_tgt - s_tab_cur) < 0.5f)
				s_tab_cur = s_tab_tgt;
			if (!s_list_mode && (s_tab_cur != s_tab_tgt || s_sys_vel != 0.0f))   // (the systems' glide too)
				dirty = 1;
		}
		if (s_list_mode && menu_anim())
			dirty = 1; // the options window is still scrolling
		if (s_list_mode && !dirty && s_help_scroll) { // only its footer's help moving: that band alone
			const int off = help_off(s_help_tw, s_help_bw);
			if (off != s_help_off) {
				help_band(c, 0);
				help_draw(c, off);
				ui_commit(c);
			}
		}
		{ // another theme: the list under the options is drawn again in the new colours
			static int seen_gen = -1;
			theme();
			if (seen_gen != s_theme_gen) {
				seen_gen = s_theme_gen;
				under_ok = 0;
				cpk_ok = 0;
				dirty = 1;
			}
		}
		if (upd != 2 && cpk_ok) {   // (the picker closed: the list as it is now)
			cpk_ok = 0;
			dirty = 1;
		}
		if (!s_list_mode && under_ok) { // options closed: the list is drawn again in full
			under_ok = 0;
			dirty = 1;
		}
		// the list scrolls smoothly and fades out at its top and bottom edges; rows need not fit
		const int tab_h = gl_tabs() ? LT->tab_h : 0, la = lt_la(tab_h), lb = lt_lb(), lpad = 18, fade = LT->fade > 0 ? LT->fade : 1;
		const int pa = GL_HDR + (LT->tab_y >= 0 ? 0 : tab_h), pb = SCREEN_H - GL_FOOT;   // (the band between the header and the footer)
		const float rows_f = (float)(lb - la - 2 * lpad) / GL_LINE;
		const float foc_rows = foc_ext / (float)GL_LINE;   // (the focused row's growth, in rows)
		{
			float maxt = (float)n + foc_rows - rows_f;
			if (maxt < 0)
				maxt = 0;
			if (drag && !t_down && vel != 0.0f) {   // (after a drag: it slows down)
				tgt += vel;
				vel *= 0.95f;
				if (fabsf(vel) < 0.015f)
					vel = 0;
			}
			if (!drag)   // the cursor in the middle of the rows (user 11-22; the list's ends excepted: clamped below)
				tgt = (float)sel + (1.0f + foc_rows) * 0.5f - rows_f * 0.5f + 1.0f;   // (one row above the middle, 11-22)
			if (tgt > maxt) { tgt = maxt; vel = 0; }
			if (tgt < 0) { tgt = 0; vel = 0; }
			if (drag)   // (the rows follow the finger)
				scr = tgt;
			if (drag && n) {   // the cursor follows them: the row in the middle (user 11-22), as the buttons keep it
				// (the cursor's row: one above the middle. The rows after the grown one sit lower by its growth: the row at
				// that line is counted with it, else a slow drag up from below it never moved the cursor, 11-22)
				int mid = (int)floorf(scr + rows_f * 0.5f - 1.0f);
				if (mid > sel) {
					mid = (int)floorf(scr + rows_f * 0.5f - 1.0f - foc_rows);
					if (mid < sel)
						mid = sel;
				}
				if (mid < 0) mid = 0;
				if (mid > n - 1) mid = n - 1;
				if (mid != sel) {
					// (the grown row goes back to one line: the rows after it move up by its growth; the list moved
					// down as much, so nothing jumps under the finger)
					if (foc_ext > 0.0f && mid > sel) {
						tgt -= foc_rows;
						scr = tgt;
					}
					sel = mid;
					dirty = 1;
				}
			}
			if (scr < 0)
				scr = tgt;
			else if (scr - tgt > 1.5f * rows_f || tgt - scr > 1.5f * rows_f) // long jumps: ease over the last half page only
				scr = scr < tgt ? tgt - 0.5f * rows_f : tgt + 0.5f * rows_f;
			if (scr != tgt && !s_list_mode) {
				scr += (tgt - scr) * 0.3f;
				if (fabsf(tgt - scr) < 0.01f)
					scr = tgt;
				dirty = 1;
			}
		}
		{	// the focused row (user 11-22): 0.25 s on a game, it grows to two lines; at 0.6 s its snap is asked for; at 1 s, if the
			// snap came, to three lines with the text pushed right, then the snap fades in and plays. Moving on: back at once
			// (nothing grows or loads while the cursor moves through the list)
			enum { FOC_WAIT = 15, FOC_LOAD = 36, FOC_SNAP = 60 };
			// (it stays grown while the list, the tabs or the systems are scrolled by touch: user 11-22)
			const int cur = n && s_gl_col == 1 && !s_list_mode && !msg[0] && upd != 1 ? idx[sel] : -1;
			if (cur != foc_g) {
				if (foc_req && !info_on)
					rbx_video_set_preview(NULL, NULL);
				if (!info_on)
					foc_req = 0;
				foc_g = cur;
				foc_t = 0;
				if (foc_ext != 0.0f || foc_shift != 0.0f)
					dirty = 1;
				foc_ext = foc_shift = foc_snap = 0.0f;
			} else if (cur >= 0) {
				// (nothing grows while the list is dragged or still gliding: user 11-22)
				const int scrolling = (t_down && t_moved && t_list) || (drag && vel != 0.0f);
				if (foc_t < 100000 && !scrolling)
					foc_t++;
				// (a layout theme's preview panel: asked for after its delay, shown there, not in the row; a row that only
				// grows to two lines or stays a bar asks for nothing without a panel)
				const int objs = lt_objs();
				const int load_at = objs ? LT->pv_delay * 60 / 1000 : FOC_LOAD;
				const int wants = objs || (LT->focus == RBX_LT_FOCUS_GROW && LT->foc_snap != RBX_LT_RSNAP_NONE);
				if (foc_t >= load_at && !foc_req && wants) {   // (0.6 s: a video opened for every row passed broke the decoder)
					rbx_video_set_preview(gl_set(cur), gl_unported(cur) ? NULL : rbx_core_game_parent(s_found[cur].game));
					foc_req = 1;
				}
				const int has = foc_t >= FOC_SNAP && (rbx_snap_kind() != RBX_SNAP_NONE ||   // (a theme's blank picture: in the row too)
					(LT->blank_set && LT->blank[0] != '-' && rbx_snap_none())) && !rbx_lt_panel(LT) &&
					LT->focus == RBX_LT_FOCUS_GROW && LT->foc_snap != RBX_LT_RSNAP_NONE;
				const float ext_t = foc_t < FOC_WAIT || LT->focus == RBX_LT_FOCUS_BAR ? 0.0f : has ? (float)FOC_EXT3 :
					LT->foc_details ? (float)FOC_EXT2 : 0.0f;
				const float sh_t = has ? 1.0f : 0.0f;
				const float e0 = foc_ext, s0 = foc_shift;
				foc_ext += (ext_t - foc_ext) * 0.22f;
				if (fabsf(ext_t - foc_ext) < 0.5f)
					foc_ext = ext_t;
				foc_shift += (sh_t - foc_shift) * 0.2f;
				if (fabsf(sh_t - foc_shift) < 0.01f)
					foc_shift = sh_t;
				if (has && foc_ext >= (float)FOC_EXT3 - 0.5f && foc_snap < 1.0f)
					foc_snap = foc_snap + 1.0f / 12.0f > 1.0f ? 1.0f : foc_snap + 1.0f / 12.0f;
				if (objs && foc_req && foc_snap < 1.0f && (rbx_snap_kind() != RBX_SNAP_NONE || rbx_snap_extra(RBX_MEDIA_BOXART) ||
					rbx_snap_extra(RBX_MEDIA_MARQUEE) || rbx_snap_none())) {   // (the theme's pictures fade in)
					foc_snap = foc_snap + 1.0f / 12.0f > 1.0f ? 1.0f : foc_snap + 1.0f / 12.0f;
					dirty = 1;
				}
				if (e0 != foc_ext || s0 != foc_shift)
					dirty = 1;
			}
		}
		{	// the snap's box: in the focused row (grown to three lines), or the Info's, grown to it from the row's over 20
			// frames; none else
			const int ty = la + lpad + (int)floorf(((float)sel - scr) * GL_LINE + 0.5f) + GL_LINE / 2 + 7;
			const int by = ty - 7 - (GL_BAR) / 2;
			int bx, byo, bw, bh;
			foc_snap_box(FOC_EXT3, GL_W, &bx, &byo, &bw, &bh);
			foc_box[0] = GL_X + bx;
			foc_box[1] = by + byo;
			foc_box[2] = bw;
			foc_box[3] = bh;
			const rbx_lt_obj *so = &LT->obj[RBX_LT_O_SNAP];
			if (so->on) {   // (the theme's snap object: the Info grows from it)
				foc_box[0] = so->x;
				foc_box[1] = so->y;
				foc_box[2] = so->w;
				foc_box[3] = so->h;
			}
			rbx_video_snap_border(so->on ? so->border : LT->rsnap.border);
			rbx_video_snap_frame(so->on && !info_on ? so->frame_w : 0, so->frame_pad,
				so->frame_fill.kind == RBX_LT_C_NONE || !so->on || info_on ? 0 : lt_col(so->frame_fill), lt_col(so->frame_color));
			{	// the snap as the background (the theme's), and the UI faded away over it after the theme's idle time
				const int bgv = LT->bgs_on && foc_snap > 0.0f && n && !s_list_mode && !msg[0] && upd != 1;
				rbx_video_bg_snap(bgv, LT->bgs_cover, foc_snap * LT->bgs_op, LT->bgs_z);
				static int idle;
				idle = s_lt_input ? 0 : idle < (1 << 30) ? idle + 1 : idle;
				const float tgt = bgv && LT->bgs_hide && !info_on && rbx_snap_kind() != RBX_SNAP_NONE && idle >= LT->bgs_hide * 60
					? 1.0f : 0.0f;
				s_uif += (tgt - s_uif) * (tgt > s_uif ? 0.04f : 0.25f);   // (slowly away, quickly back)
				if (fabsf(tgt - s_uif) < 0.01f)
					s_uif = tgt;
				rbx_video_ui_fade(s_uif);
			}
			rbx_video_layers_z(upd == 2 ? 100000 : LT->ui_z, LT->list_z, so->on ? so->z : 1000);   // (the clone picker: every layer under it)
			{	// the box art and marquee objects (faded in with the snap; none while a window is open or the Info shows)
				const int vis = foc_snap > 0.0f && n && !s_list_mode && !msg[0] && upd != 1 && !info_on;
				for (int k = 0; k < 2; k++) {
					const rbx_lt_obj *m = &LT->obj[k ? RBX_LT_O_MARQUEE : RBX_LT_O_BOXART];
					const int ox = m->parent ? GL_X + 12 : 0, oy = m->parent ? by : 0;   // (inside the cursor bar: its corner)
					const int in = !m->parent || (by >= la && by + GL_BAR <= lb);
					rbx_video_obj(k, m->on && vis && in, (float)(ox + m->x), (float)(oy + m->y), (float)m->w, (float)m->h, foc_snap * m->op,
						m->cover, m->border,
						m->z, m->attach, m->anchor, m->size, m->dx, m->dy);
				}
			}
			if (info_on) {   // (0.4 s, eased in and out; the zoom of the row's box let go as it grows)
				float k = info_t >= 24 ? 1.0f : (float)info_t / 24.0f;
				k = k < 0.5f ? 4.0f * k * k * k : 1.0f - 4.0f * (1.0f - k) * (1.0f - k) * (1.0f - k);
				const float to[4] = { INFO_SX, INFO_SY, INFO_SW, (float)INFO_SH };
				float r[4];
				for (int q = 0; q < 4; q++)
					r[q] = info_from[q] + (to[q] - info_from[q]) * k;
				rbx_video_snap_box(r[0], r[1], r[2], r[3], 1.0f, 1.0f - k, GL_HDR, lb);
			} else if (foc_snap > 0.0f && n && !s_list_mode && !msg[0] && upd != 1 && so->on && so->w > 0)
				rbx_video_snap_box((float)(so->x + (so->parent ? GL_X + 12 : 0)), (float)(so->y + (so->parent ? by : 0)), (float)so->w,
					(float)so->h, foc_snap * so->op, so->cover ? 1.0f : 0.0f, so->parent ? la : pa, so->parent ? lb : pb);
			else if (foc_snap > 0.0f && n && !s_list_mode && !msg[0] && upd != 1 && !so->on && !LT->bgs_on &&
			         LT->focus == RBX_LT_FOCUS_GROW && LT->foc_snap != RBX_LT_RSNAP_NONE)   // (in the grown row)
				rbx_video_snap_box((float)foc_box[0], (float)foc_box[1], (float)bw, (float)bh, foc_snap * LT->rsnap.op,
					LT->rsnap.cover ? 1.0f : 0.0f, la, lb);
			else
				rbx_video_snap_box(0, 0, 0, 0, 0, 0, 0, 0);
		}
		// nothing open over the list: the rows are strips (row_tex) and the canvas is drawn again in full only when the
		// header, tabs or footer change; a cursor move redraws the header line, scrolling only the scroll bar
		const int fast = !msg[0] && !upd && !s_list_mode;
		int full = dirty && !fast;
		// a still preview: the canvas's background half see-through over it (the picture drawn under the canvas), so the
		// header, tabs, systems and footer text stay opaque. A video stays over the list (it fades the list away)
		// (the options too, user 11-29: the theme's pictures, gradient or neon stay under the dimmed list, not a plain fill)
	const int see = (fast || ((s_list_mode || upd == 2) && !msg[0] && upd != 1)) && (theme_rows_see(), s_under_cv && ui_tex(s_under_cv)) &&
		under_theme();
		if (see)   // (each frame: the theme under the list, or Graphite under a preview; the canvas the same)
			rbx_video_list_under(under_theme());
		if (fast) {
			theme();
			const int key[14] = { s_theme_gen, s_gl_tab, s_gl_ntabs, g_settings.list_filter, s_gl_nvis, n, o_ok, s_gl_col,
				s_gl_mkc, s_gl_nmk, gl_group(), (int)floorf(s_tab_cur + 0.5f), see, info_on };   // (the Info's footer)   // (the tab row's slide too)
			if (!fast_ok || memcmp(key, fast_key, sizeof(key))) {
				memcpy(fast_key, key, sizeof(key));
				fast_ok = 1;
				full = 1;
			}
		} else if (dirty) {
			fast_ok = 0;
			rbx_video_strips(NULL, 0, 0, 0);
		}
		if (!full && upd == 2 && cpk_ok && s_cpk_mq && !msg[0] && !s_list_mode) {   // (the picker's name scrolling: its band)
			cpk_name_band(c, s_cpk_img);
			ui_commit(c);
		}
		if (full) {
			dirty = 0;
			const int w = SCREEN_W;
			const int px = 0, py = 0;
			const uint32_t *bgr = theme_rows(1), *bgf = see ? theme_rows_see() : bgr;   // (bgf: the canvas's fill)
			if (!see)
				rbx_video_list_under(NULL);   // (the canvas opaque: nothing under it)
			s_drawn_h = 0;
			focus_begin();
			if (s_list_mode && under_ok) {
				// options over the list: menu_paint puts back the dimmed list kept when they opened, around the window
				s_under = under;
			} else if (upd == 2 && cpk_ok && !msg[0]) {   // (the picker: the list kept when it opened, the window over it)
				memcpy(ui_pixels(c), cpk_under, (size_t)SCREEN_W * SCREEN_H * 4);
				cpk_draw(c, o_ok);
				cpk_keep(c);
			} else {
				ui_fill_rows(c, bgf, 0, 0, SCREEN_W, SCREEN_H);
				const int rw = GL_W; // (the games' column, left of the scroll bar)
				const int still = s_list_mode || msg[0] || upd; // (no blinking focus under a window)
				s_focus_cy0 = la;
				s_focus_cy1 = lb;
				const int i0 = (int)floorf(scr - foc_ext / GL_LINE) - 1, i1 = (int)ceilf(scr + rows_f + 2.0f * lpad / GL_LINE);   // (i0: the
				// focused row above the area pushes the next ones down into it: they start earlier)
				const int fext = (int)(foc_ext + 0.5f);
				for (int i = i0 < 0 ? 0 : i0; !fast && i < n && i <= i1; i++) {
					const int ty = la + lpad + (int)floorf(((float)i - scr) * GL_LINE + 0.5f) + GL_LINE / 2 + 7 + (i > sel ? fext : 0);
					const int var = i == sel ? (s_gl_col == 0 ? 4 : info_on ? 3 : still ? 2 : 1) : 0;   // (no focus under the Info)
					if (i == sel && fext > 0)
						card_draw(c, GL_X, rw, ty, idx[i], var, 0, fext, foc_shift);
					else
						gl_row(c, GL_X, rw, ty, idx[i], var, 0);
				}
				s_focus_cy0 = 0;
				s_focus_cy1 = SCREEN_H;
				for (int k = 0; !fast && k < fade; k++) { // fade bands: the background over the rows, opaque at the edge
					const unsigned al = (unsigned)(255 - (k + 1) * 255 / (fade + 1));
					ui_rect(c, GL_X, la + k, rw, 1, (bgr[la + k] & 0xFFFFFFu) | (al << 24));
					ui_rect(c, GL_X, lb - 1 - k, rw, 1, (bgr[lb - 1 - k] & 0xFFFFFFu) | (al << 24));
				}
				ui_fill_rows(c, bgf, 0, 0, SCREEN_W, la); // rows that scrolled past the edges
				ui_fill_rows(c, bgf, 0, lb, SCREEN_W, SCREEN_H - lb);
				lt_panel(c, bgf, pa, pb, n ? idx[sel] : -1, 0);   // (the layout theme's boxes and texts)
				if (gl_bar())
					gl_groupbar(c, tab_h);
				pn_g = n ? idx[sel] : -1;
				if (!fast && !info_on)
					gl_scrollbar(c, n, scr, rows_f, la, lb, 0, 0);
				gl_header(c, idx, n, sel);
				{ // the maker tabs: the current one bright with an accent underline; a row wider than the screen slides so
				  // the current tab stays in view (arrows at the ends that have more)
					int tws[MAX_MAKERS], total = 0, cx0 = 0;
					for (int t = 0; t < s_gl_nmk; t++) {
						tws[t] = ui_text_width(LT->tab_scale, T(maker_label(s_gl_mk[t]))) + 16;
						if (t < s_gl_mkc)
							cx0 += tws[t] + LT->tab_gap;
						total += tws[t] + (t + 1 < s_gl_nmk ? LT->tab_gap : 0);
					}
					const int left = px + LT->tab_x, avail = LT->tab_w ? LT->tab_w : w - 16 - LT->tab_x;
					const float maxoff = total > avail ? (float)(total - avail) : 0.0f;
					const int fw = 28;   // (the fades' width: a current tab is brought in clear of them)
					s_tab_max = maxoff;
					if (s_gl_nmk && s_gl_mkc != s_tab_last) {   // (a new current tab: brought into view, its glide stopped)
					s_tab_vel = 0;
						const int cx1 = cx0 + tws[s_gl_mkc < s_gl_nmk ? s_gl_mkc : 0];
						if ((float)cx1 - s_tab_tgt > (float)(avail - fw))
							s_tab_tgt = (float)(cx1 - avail + fw);
						if ((float)cx0 - s_tab_tgt < (float)fw)
							s_tab_tgt = (float)(cx0 - fw);
						if (s_tab_tgt > maxoff) s_tab_tgt = maxoff;
						if (s_tab_tgt < 0.0f) s_tab_tgt = 0.0f;
						s_tab_last = s_gl_mkc;
					}
					float cur = s_tab_cur;
					if (cur > maxoff) cur = maxoff;
					if (cur < 0.0f) cur = 0.0f;
					const int off = (int)floorf(cur + 0.5f);
					int tbx = left - off;
					for (int t = 0; gl_tabs() && t < s_gl_nmk; t++) {
						const char *tn = T(maker_label(s_gl_mk[t]));
						const int tw = tws[t];
						const int vis = tbx + tw > left && tbx < left + avail;   // (at least partly in view: clipped)
						s_tab_x0[t] = vis ? (tbx < left ? left : tbx) : -1;
						s_tab_x1[t] = vis ? (tbx + tw + LT->tab_gap > left + avail ? left + avail : tbx + tw + LT->tab_gap) : -1;
						if (vis) {
							const int th = LT->tab_h, tty = py + TAB_Y + th / 2 + (int)(6.0f * LT->tab_scale);   // (the text's line)
							if (t == s_gl_mkc && LT->tab_ind == RBX_LT_IND_UNDERLINE) {
								int ux0 = tbx + 6, ux1 = tbx + tw - 6;
								if (ux0 < left) ux0 = left;
								if (ux1 > left + avail) ux1 = left + avail;
								if (ux1 > ux0)
									rrect(c, ux0, tty + 6, ux1 - ux0, 4, 2, lt_col(LT->tab_ind_color));
							} else if (t == s_gl_mkc && LT->tab_ind == RBX_LT_IND_PILL) {
								const int ph = (int)(28.0f * LT->tab_scale) + 4, pr = LT->pill.radius < 0 ? ph / 2 : LT->pill.radius;
								int ux0 = tbx, ux1 = tbx + tw;
								if (ux0 < left) ux0 = left;
								if (ux1 > left + avail) ux1 = left + avail;
								if (ux1 > ux0)
									rrect(c, ux0, py + TAB_Y + (th - ph) / 2, ux1 - ux0, ph, pr, lt_col(LT->tab_ind_color));
							}
							ui_text_clip(c, tbx + 8, tty, lt_col(t == s_gl_mkc ? LT->tab_active : LT->tab_color), LT->tab_scale, tn, left,
								left + avail);
						}
						tbx += tw + LT->tab_gap;
					}
					// fades at the ends that have more tabs: the background over the row, opaque at the edge
					if (gl_tabs() && (off > 0 || (float)off < maxoff)) {
						const int ty0 = py + TAB_Y, ty1 = py + TAB_Y + LT->tab_h;
						for (int y = ty0; y < ty1; y++) {
							const uint32_t rgb = bgr[y] & 0xFFFFFFu;
							uint32_t *row = ui_pixels(c) + (size_t)y * SCREEN_W;   // (see: towards the see-through rows)
							for (int k = 0; k < fw; k++) {
								const unsigned al = (unsigned)(255 - k * 255 / fw);
								if (off > 0) {
									if (see)
										row[left + k] = lerp_px(row[left + k], bgf[y], al);
									else
										ui_rect(c, left + k, y, 1, 1, rgb | (al << 24));
								}
								if ((float)off < maxoff) {
									if (see)
										row[left + avail - 1 - k] = lerp_px(row[left + avail - 1 - k], bgf[y], al);
									else
										ui_rect(c, left + avail - 1 - k, y, 1, 1, rgb | (al << 24));
								}
							}
						}
						if (see)
							ui_touch_rect(c, left, ty0, avail, ty1 - ty0);
					}
				}
				s_focus_cy0 = la;
				s_focus_cy1 = lb;
				gl_systems(c, la, lb, !fast);
				s_focus_cy0 = 0;
				s_focus_cy1 = SCREEN_H;
				if (!n && g_settings.list_filter == RBX_LIST_FAVORITES)
					text_keys(c, GL_X + 48, la + 40, COL_DIM, "No favorites. " G_SQU ": add, SELECT: filter");
				else if (!n)
					ui_text(c, GL_X + 48, la + 40, COL_DIM, 1.0f, "No playable games. SELECT: show all, START: Refresh ROM list");
				{ // the footer: touch buttons (each also a pad key), the settings button at the right
					char f[RBX_LT_BUTTONS + 3][48];
					uint32_t fk[RBX_LT_BUTTONS + 3];
					int fn = 0;
					for (int b = 0; b < LT->ft_nbtn && fn < RBX_LT_BUTTONS; b++) {   // (the theme's buttons, in its order)
						const int bt = LT->ft_btn[b];
						if (info_on && (bt == RBX_LT_BT_FILTER || bt == RBX_LT_BT_INFO || bt == RBX_LT_BT_ABOUT || bt == RBX_LT_BT_OPTIONS))
							continue;   // (the Info's keys in their place)
						switch (bt) {
						case RBX_LT_BT_PLAY: ft_text(f[fn], sizeof(f[fn]), "%s  Play", "Play", o_ok ? G_CIR : G_CRO); fk[fn++] = ok; break;
						case RBX_LT_BT_FAVORITE: ft_text(f[fn], sizeof(f[fn]), "%s  Favorite", "Favorite", act_key(RBX_LT_A_FAVORITE)); fk[fn++] = SCE_CTRL_SQUARE; break;
						case RBX_LT_BT_SEARCH:
							snprintf(f[fn], sizeof(f[fn]), "%s  %s", act_key(RBX_LT_A_SEARCH), T(s_search[0] ? "All games" : "Search"));
							fk[fn++] = SCE_CTRL_TRIANGLE;
							break;
						case RBX_LT_BT_FILTER:   // (the filter shown now; a press steps on)
							snprintf(f[fn], sizeof(f[fn]), "%s  %s", act_key(RBX_LT_A_FILTER), T(s_gl_filter_name[g_settings.list_filter]));
							fk[fn++] = SCE_CTRL_SELECT;
							break;
						case RBX_LT_BT_INFO: snprintf(f[fn], sizeof(f[fn]), "%s%s%s", act_key(RBX_LT_A_INFO), act_key(RBX_LT_A_INFO)[0] ? "  " : "", T("Info")); fk[fn++] = FT_INFO; break;
						case RBX_LT_BT_ABOUT: snprintf(f[fn], sizeof(f[fn]), "%s%s%s", act_key(RBX_LT_A_ABOUT), act_key(RBX_LT_A_ABOUT)[0] ? "  " : "", T("About")); fk[fn++] = FT_ABOUT; break;
						case RBX_LT_BT_OPTIONS: ft_text(f[fn], sizeof(f[fn]), "%s  Options", "Options", act_key(RBX_LT_A_OPTIONS)); fk[fn++] = SCE_CTRL_START; break;
						}
					}
					if (info_on) {   // (the Info's keys: user 11-22)
						ft_text(f[fn], sizeof(f[fn]), "%s  Close", "Close", o_ok ? G_CRO : G_CIR);
						fk[fn++] = back;
						snprintf(f[fn], sizeof(f[fn]), "D-pad  %s", T("Prev/Next"));
						fk[fn++] = 0;
						snprintf(f[fn], sizeof(f[fn]), "L/R  %s", T("Rating"));   // (or a tap on the stars)
						fk[fn++] = 0;
					}
					const int bh = FT_BH, by = FT_BY, bpad = 12;
					s_ft_y0 = by;
					s_ft_y1 = by + bh;
					s_ft_n = LT->ft_show ? fn : 0;
					s_keys_sc = 0.8f * LT->ft_text_scale;
					for (int k = 0; LT->ft_upper && k < s_ft_n; k++)   // (the words in capitals, the theme's)
						for (char *q = f[k]; *q; q++)
							if ((unsigned char)*q >= 'a' && (unsigned char)*q <= 'z')
								*q = (char)(*q - 32);
					int total = 0;   // (the row's width: placed left, centred or right of the screen, the theme's)
					for (int k = 0; k < s_ft_n; k++)
						total += keys_width(f[k]) + 2 * bpad + (k ? LT->ft_gap : 0);
					const int right_end = LT->ft_gear ? GEAR_CX - 30 : SCREEN_W - 16;
					int fx = LT->ft_align == 1 ? (SCREEN_W - total) / 2 : LT->ft_align == 2 ? right_end - total : px + LT->ft_x;
					for (int k = 0; k < s_ft_n; k++) {
						const int bw = keys_width(f[k]) + 2 * bpad;
						if (!LT->ft_plain)
							lt_pill(c, fx, by, bw, bh);
						text_keys(c, fx + bpad, by + bh / 2 + 6, lt_col(LT->pill.text), f[k]);
						s_ft_x0[k] = fx;
						s_ft_x1[k] = fx + bw;
						s_ft_key[k] = fk[k];
						fx += bw + LT->ft_gap;
					}
					s_keys_sc = 0.8f;
					if (LT->ft_show && LT->ft_gear) {
						lt_pill(c, GEAR_CX - 22, by, 44, bh);
						gear(c, (float)GEAR_CX, (float)GEAR_CY, (float)GEAR_R - 2, COL_TEXT);
					}
				}
				if (msg[0] && memwarn)
					memwarn_draw(c, memwarn_t >= 90);
				else if (msg[0]) { // notice box (over the list)
					const int mw = 760, mh = 150, mx = (SCREEN_W - mw) / 2, my = (SCREEN_H - mh) / 2;
					window_box(c, mx, my, mw, mh, COL_EDGE, COL_PANEL);
					char line[256];
					snprintf(line, sizeof(line), "%s", msg);
					char *nl = strchr(line, '\n');
					if (nl)
						*nl = 0;
					ui_text_clip(c, mx + 24, my + 44, COL_WARN, 1.0f, line, mx + 24, mx + mw - 16);
					if (nl)
						ui_text_clip(c, mx + 24, my + 84, COL_TEXT, 0.9f, nl + 1, mx + 24, mx + mw - 16);
					ui_text(c, mx + 24, my + mh - 20, COL_DIM, 0.8f, T("Press any button"));
				}
				if (upd == 2) {
					ui_rect(c, 0, 0, SCREEN_W, SCREEN_H, COL_BG);   // (the list dimmed under it, as the options do: user 12-03)
					if (!msg[0]) {   // (kept: the window's scrolling redraws only the window, user 12-05 "the scroll stutters")
						if (!cpk_under)
							cpk_under = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
						if (cpk_under) {
							memcpy(cpk_under, ui_pixels(c), (size_t)SCREEN_W * SCREEN_H * 4);
							cpk_ok = 1;
						}
					}
					cpk_draw(c, o_ok);
					cpk_keep(c);
				}
				else if (upd)
					upd_draw(c, o_ok);
				s_under = NULL;
				if (s_list_mode) { // options just opened: dim the list once and keep it (the window redraws over it)
					ui_rect(c, 0, 0, SCREEN_W, SCREEN_H, COL_BG);
					if (!under)
						under = (uint32_t *)malloc((size_t)SCREEN_W * SCREEN_H * 4);
					if (under) {
						memcpy(under, ui_pixels(c), (size_t)SCREEN_W * SCREEN_H * 4);
						under_ok = 1;
					}
				}
			}
			if (s_list_mode)
				menu_paint(c, 1);
			if (!fast) {
				focus_end();
				ui_commit(c);
			}
		}
		if (fast) {
			dirty = 0;
			const int rw = GL_W;
			const uint32_t *bgr = theme_rows(1);
			int drawn = full;
			if (!full && pn_g != (n ? idx[sel] : -1)) {   // the layout theme's texts: the game at the cursor's
				pn_g = n ? idx[sel] : -1;
				lt_panel(c, see ? theme_rows_see() : bgr, pa, pb, pn_g, 1);
				if (gl_bar())   // (the panel's area filled again: the group bar may be in it)
					gl_groupbar(c, tab_h);
				drawn = 1;
			}
			if (!full && (hdr_sel != sel || hdr_bat != bat)) { // the position or the battery in the header
				ui_fill_rows(c, see ? theme_rows_see() : bgr, 0, 0, SCREEN_W, GL_HDR - 8);   // (see is in the key: as drawn)
				gl_header(c, idx, n, sel);
				drawn = 1;
			}
			static UiCanvas *bar_cv; // the scroll bar: a strip of its own (with the header in the canvas, one copy spanned both)
			if (!bar_cv)
				bar_cv = ui_canvas(-1, 0, 0, 16, SCREEN_H);   // (the tabs may be hidden)
			if (bar_cv && (full || bar_scr != scr || bar_n != n)) {
				ui_clear(bar_cv);
				gl_scrollbar(bar_cv, n, scr, rows_f, la, lb, BAR_X, la);
				ui_commit(bar_cv);
			}
			static UiCanvas *idx_cv; // the index: a strip of its own, drawn again as it turns (its buttons' sizes change)
			static int idx_ver = -1, idx_gen = -1, idx_la = -1, idx_lb = -1;
			static float idx_pos = -1.0f, idx_lvl = -1.0f;
			if (!idx_cv)
				idx_cv = ui_canvas(-1, 0, 0, IDX_CWMAX, SCREEN_H);
			idx_update(idx, n, sel);
			if (idx_cv && LT->index && s_idx_a > 0.0f && (idx_ver != s_idx_ver || idx_gen != s_theme_gen + rbx_lt_gen() ||
			    idx_pos != s_idx_pos || idx_lvl != s_idx_lvl || idx_la != la || idx_lb != lb)) {
				ui_clear(idx_cv);
				gl_index(idx_cv, la, lb);
				ui_commit(idx_cv);
				idx_ver = s_idx_ver;
				idx_gen = s_theme_gen + rbx_lt_gen();
				idx_pos = s_idx_pos;
				idx_lvl = s_idx_lvl;
				idx_la = la;
				idx_lb = lb;
			}
			hdr_sel = sel;
			hdr_bat = bat;
			bar_scr = scr;
			bar_n = n;
			// the fade bands at the top and bottom of the rows: the background over them, opaque at the edge
			static UiCanvas *fade_w[2][2], *fade_sys[2];   // (the games' column, the systems')
			static int fade_cw[2][2], fade_ch[2][2], fsys_cw[2], fsys_ch[2];
#define fade_cv fade_w[gl_all()]
			static int fade_gen = -1, fade_rw = -1;
			if (fade_gen != s_theme_gen || fade_rw != rw) {
				fade_rw = rw;
				for (int e = 0; e < 4; e++) {
					UiCanvas **fc = e < 2 ? &fade_cv[e] : &fade_sys[e - 2];
					const int fw = e < 2 ? rw : SYS_W - 4, top = !(e & 1);
					// (as wide as the column at least: a layout theme's narrower list draws its part, the rest clear)
					*fc = e < 2 ? cv_fit(*fc, &fade_cw[gl_all()][e], &fade_ch[gl_all()][e], fw, fade)
					            : cv_fit(*fc, &fsys_cw[e - 2], &fsys_ch[e - 2], fw, fade);
					if (!*fc)
						continue;
					ui_clear(*fc);
					for (int k = 0; k < fade; k++) {
						const unsigned al = (unsigned)(255 - (k + 1) * 255 / (fade + 1));
						const int y = top ? k : fade - 1 - k;
						ui_rect(*fc, 0, y, fw, 1, (bgr[top ? la + k : lb - 1 - k] & 0xFFFFFFu) | (al << 24));
					}
					ui_commit(*fc);
				}
				fade_gen = s_theme_gen;
			}
			// rows on screen, the selected one with its focus (blinking while fully inside the rows area, else a
			// steady outline in the row) and its scrolling title
			s_row_frame++;
			ReiStrip st[RBX_NSTRIP];
			const int ldim = 255 - (int)(LT->list_op * 255.0f + 0.5f), sdim = 255 - (int)(LT->sys_op * 255.0f + 0.5f);   // (each its own opacity)
			int ns = 0;
			focus_begin();
			const int i0 = (int)floorf(scr - foc_ext / GL_LINE) - 1, i1 = (int)ceilf(scr + rows_f + 2.0f * lpad / GL_LINE);   // (i0: the
				// focused row above the area pushes the next ones down into it: they start earlier)
			const int fext = (int)(foc_ext + 0.5f);
			for (int i = i0 < 0 ? 0 : i0; i < n && i <= i1 && ns < RBX_NSTRIP - 3; i++) {
				const int ty = la + lpad + (int)floorf(((float)i - scr) * GL_LINE + 0.5f) + GL_LINE / 2 + 7 + (i > sel ? fext : 0);
				int var = 0, off = 0;
				if (i == sel) {
					const int by = ty - 7 - (GL_BAR) / 2, bh = GL_BAR + fext;
					const int inside = by - 2 >= la && by + bh + 2 <= lb;
					var = s_gl_col == 0 ? 4 : inside ? 3 : 2;   // (the systems focused: the bar only, no shadow)
					if (inside && s_gl_col == 1 && LT->foc_glow) {
						s_focus_cy0 = la;
						s_focus_cy1 = lb;
						focus_at(c, GL_X + 12, by, rw - 24, bh);
						s_focus_cy0 = 0;
						s_focus_cy1 = SCREEN_H;
					}
					// (the title as that row draws it, in the room its clip leaves: the card's when grown)
					const int card = fext > 0;
					if (mq_sel != idx[i] || mq_card != card || mq_gen != rbx_lt_gen() + s_theme_gen) {   // (or the theme, its font)
						if (mq_sel != idx[i])
							mq_t0 = rbx_time_us();
						mq_sel = idx[i];
						mq_card = card;
						mq_gen = rbx_lt_gen() + s_theme_gen;
						char up[200];
						mq_tw = ui_text_width(GL_SC, card ? gl_title(idx[i]) : gl_row_title(idx[i], up, sizeof(up)));
					}
					int x0, x1;
					if (card)
						card_span(0, rw, idx[i], foc_shift, &x0, &x1);
					else
						gl_row_span(0, rw, idx[i], var, &x0, &x1);
					const int over = mq_tw - (x1 - x0);
					const int on = g_settings.list_marquee == RBX_MARQUEE_THEME ? LT->mq_on : g_settings.list_marquee == RBX_MARQUEE_ON;
					if (on && over > 0) { // hold (ms) -> speed px/s to the end -> hold -> from the start (the theme's)
						const int64_t hold = LT->mq_hold, run = (int64_t)over * 1000 / LT->mq_speed;
						const int64_t t = (int64_t)((rbx_time_us() - mq_t0) / 1000) % (hold + run + hold + 1);
						off = t < hold ? 0 : t < hold + run ? (int)((t - hold) * LT->mq_speed / 1000) : over;
					}
				}
				const ReiTex *t = i == sel && fext > 0 ? card_tex(idx[i], var, off, rw, fext, foc_shift) : row_tex(idx[i], var, off, rw);
				if (t)
					st[ns++] = (ReiStrip){ t, GL_X, ty - ROW_TY, 0, 0, ldim };
			}
			if (!n)
				mq_sel = -1;
			for (int e = 0; e < 2; e++)
				if (!see && fade_cv[e] && ui_tex(fade_cv[e]))   // (over the neon corridor: no fade of the theme's colour, user 11-22)
					st[ns++] = (ReiStrip){ ui_tex(fade_cv[e]), GL_X, e ? lb - fade : la, 0, 0, ldim };
			if (bar_cv && ui_tex(bar_cv) && ns < RBX_NSTRIP)
				st[ns++] = (ReiStrip){ ui_tex(bar_cv), BAR_X, la, 0, 0, ldim };
			if (LT->index && n && s_idx_a > 0.0f && idx_cv && ui_tex(idx_cv) && ns < RBX_NSTRIP)   // (its opacity: the strip's)
				st[ns++] = (ReiStrip){ ui_tex(idx_cv), IDX_X, la, la + 2, lb - 2,
					255 - (int)(s_idx_a * (float)(255 - ldim) + 0.5f), 1 };   // (over the focus)
			const int sa = SYS_A(la), sb = SYS_B(lb);   // (the column's band)
			sys_ease(sa, sb, 1);   // the systems column: its rows as strips, its focus while it has it
			{	// its scroll bar (user 11-20), left of the line between the columns, when its rows do not all fit
				static UiCanvas *sbar_cv;
				static float sbar_scr = -1;
				static int sbar_n = -1;
				const float srows = (float)(sb - sa - 2 * GL_LPAD) / GL_LINE;
				const int show = !gl_all() && (float)s_gl_ntabs > srows;
				if (!sbar_cv)
					sbar_cv = ui_canvas(-1, 0, 0, 6, SCREEN_H);
				if (sbar_cv && show && (full || sbar_scr != s_sys_scr || sbar_n != s_gl_ntabs)) {
					ui_clear(sbar_cv);
					sys_scrollbar(sbar_cv, srows, sa, sb, sa);
					ui_commit(sbar_cv);
					sbar_scr = s_sys_scr;
					sbar_n = s_gl_ntabs;
				}
				if (show && sbar_cv && ui_tex(sbar_cv) && ns < RBX_NSTRIP)
					st[ns++] = (ReiStrip){ ui_tex(sbar_cv), SYS_X + SYS_X_BAR, sa, sa, sb, sdim };
			}
			s_sys_frame++;
			for (int t = 0; !gl_all() && t < s_gl_ntabs && ns < RBX_NSTRIP - 2; t++) {
				const int ty = sys_row_ty(sa, t);
				if (ty - ROW_TY + ROW_H <= sa || ty - ROW_TY >= sb)
					continue;
				const ReiTex *tt = sys_tex(t);
				if (tt)
					st[ns++] = (ReiStrip){ tt, SYS_X, ty - ROW_TY, sa, sb, sdim };
				int by, bw;
				sys_bar(ty, &by, &bw);
				if (t == s_gl_tab && s_gl_col == 0 && LT->foc_glow && by - 2 >= sa && by + GL_BAR + 2 <= sb) {
					s_focus_cy0 = sa;
					s_focus_cy1 = sb;
					focus_at(c, SYS_X + 12, by, bw, GL_BAR);
					s_focus_cy0 = 0;
					s_focus_cy1 = SCREEN_H;
				}
			}
			for (int e = 0; e < 2; e++)   // (the column's fades, as the games')
				if (!see && !gl_all() && fade_sys[e] && ui_tex(fade_sys[e]) && ns < RBX_NSTRIP)
					st[ns++] = (ReiStrip){ ui_tex(fade_sys[e]), SYS_X, e ? sb - fade : sa, sa, sb, sdim };
			rbx_video_strips(st, ns, la, lb);
			focus_end();
			// after a full redraw the other two textures still need the whole canvas: copied on frames with nothing
			// else to do (the screen is still then), not on the next cursor move
			if (drawn || sync_left > 0) {
				ui_commit(c);
				sync_left = full ? 2 : sync_left > 0 ? sync_left - 1 : 0;
			} else
				rbx_lang_warm(3000);   // (a still list: the menus' letters made now, not when a menu first shows them)
		}
		rbx_osd_tick(); // (notices from the options, such as a key used twice, time out here too)
#ifdef RBX_ENABLE_LOG
		const uint64_t lf_t1 = rbx_time_us();
#endif
		rbx_video_present();
#ifdef RBX_ENABLE_LOG
		const uint64_t lf_t2 = rbx_time_us();
		{
			if (lf_t2 - lf_t0 > 40000)
				RBX_LOG("list: slow frame %u us: work %u, present %u; sel %d->%d drag %d ext %.0f full %d snap %d",
					(unsigned)(lf_t2 - lf_t0), (unsigned)(lf_t1 - lf_t0), (unsigned)(lf_t2 - lf_t1), lf_sel, sel, drag,
					foc_ext, full, rbx_snap_kind());
		}
#endif
		shot_check(c);
#ifdef RBX_ENABLE_LOG
		lf_end = rbx_time_us();
		if (lf_end - lf_t2 > 30000)
			RBX_LOG("list: slow tail %u us", (unsigned)(lf_end - lf_t2));
#endif
		{ // keep the system from suspending the app after a while without input (as in the game, main.c)
			static unsigned pt;
			if (++pt % 30 == 0)
				sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);
		}
#ifdef RBX_ENABLE_LOG
		static unsigned beat;
		static uint64_t beat_t;
		static uint64_t last_t;
		static uint32_t gap_max;
		const uint64_t now = rbx_time_us();
		if (last_t && now - last_t > gap_max)
			gap_max = (uint32_t)(now - last_t);
		last_t = now;
		if (++beat % 120 == 0) {
			RBX_LOG("list: %u frames, %.1f ms/frame, longest %u us", beat, (now - beat_t) / 120000.0, (unsigned)gap_max);
			beat_t = now;
			gap_max = 0;
		}
#endif
	}
}

// test (log builds): the shotfb screen capture while a game runs (called once per frame; "shotgame" never exists)
void rbx_menu_shot_poll(void)
{
	shot_check_as(s_cv, RBX_DATA_DIR "shotgame");
}
