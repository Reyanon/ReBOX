// The theme store (Content Download > Theme Store, user 11-29): the UI themes published as GitHub releases tagged
// "theme-<id>" (storelist.c), shown full screen as cards with their pictures, four a row, ten a page. Included by
// menu.c (its theme, shapes, keys and touch). This file is part of ReBOX. GPL-2.0-or-later.
//
// A thread of its own reads the list, then the pictures of the page shown, one after another (each downloaded once to
// themes/.store/<tag>.png and read from there after), made card-sized there and handed over one at a time; the screen
// paints the card into a texture of its own and places the cards with the GPU (rbx_video_strips, as the folder
// browser), so the page moves at the display's rate: a drag scrolls with the finger and goes on with inertia (a soft
// stop past the ends), the view eases to keep the card in focus in sight. L / R, the footer's buttons or a sideways
// swipe turn the page; nothing more is read at a page's end. A card's confirm asks, downloads the zip to
// themes/<id>.zip with a progress window and offers to use the theme at once.

#include <psp2/kernel/threadmgr.h>
#include "frontend/storelist.h"
#include "frontend/threads.h"

#define TS_API      "https://api.github.com/repos/Reyanon/ReBOX/releases?per_page=100"
#define TS_DIR      RBX_DATA_DIR "themes/"
#define TS_CACHE    TS_DIR ".store/"       // (a name with a dot: not listed as a theme)
#define TS_PER_PAGE 10
#define TS_COLS     4
#define TS_CW       212                    // a card's texture: the card, and round it the focus ring's room
#define TS_CH       156
#define TS_RING     4
#define TS_GAP      8                      // between two textures (the cards 16 apart)
#define TS_X0       ((SCREEN_W - TS_COLS * TS_CW - (TS_COLS - 1) * TS_GAP) / 2)
#define TS_Y0       72                     // the cards' area
#define TS_Y1       (SCREEN_H - 52)
#define TS_VIEW     (TS_Y1 - TS_Y0)
#define TS_PAD      8                      // above the first row and below the last
#define TS_STEP     (TS_CH + TS_GAP)
#define TS_PW       188                    // the picture in the card (16:9)
#define TS_PH       106
#define TS_PSIZE    ((size_t)TS_PW * TS_PH * 4)
#define TS_DLG_H    136                    // the dialog: in the focus outline's layer (slot 1, over the cards)
#define TS_LIST_AGE (10ull * 60 * 1000000)  // the list read again after 10 minutes

enum { TS_NONE, TS_LOADING, TS_READY, TS_FAILED };

// ---- shared with the store's thread
static rbx_store_item *s_ts_items;           // (malloc'd once, kept for the run with the thread)
static volatile int s_ts_n, s_ts_state, s_ts_list_req;
static SceUID s_ts_sema = -1;
static volatile int s_ts_gen, s_ts_first, s_ts_need[TS_PER_PAGE];   // the page shown and the pictures it still wants
static volatile int s_ts_hand = -1, s_ts_hand_gen, s_ts_hand_ok;   // a picture handed over (card, page, read or not)
static uint8_t *s_ts_thumb;                   // its pixels (TS_PW x TS_PH RGBA)

// a picture made card-sized: it fills the box, the part past it cut evenly (each pixel the mean of its source area;
// see-through parts over black)
static void ts_scale(const uint8_t *src, int sw, int sh, uint8_t *dst)
{
	int cw = sw, ch = sh, cx = 0, cy = 0;
	if ((long long)sw * TS_PH > (long long)sh * TS_PW) {
		cw = (int)((long long)sh * TS_PW / TS_PH);
		cx = (sw - cw) / 2;
	} else {
		ch = (int)((long long)sw * TS_PH / TS_PW);
		cy = (sh - ch) / 2;
	}
	for (int y = 0; y < TS_PH; y++) {
		const int y0 = cy + y * ch / TS_PH, y1e = cy + (y + 1) * ch / TS_PH, y1 = y1e > y0 ? y1e : y0 + 1;
		for (int x = 0; x < TS_PW; x++) {
			const int x0 = cx + x * cw / TS_PW, x1e = cx + (x + 1) * cw / TS_PW, x1 = x1e > x0 ? x1e : x0 + 1;
			unsigned r = 0, g = 0, b = 0, n = 0;
			for (int yy = y0; yy < y1 && yy < sh; yy++) {
				const uint8_t *s = src + ((size_t)yy * sw + x0) * 4;
				for (int xx = x0; xx < x1 && xx < sw; xx++, s += 4) {
					r += s[0] * s[3];
					g += s[1] * s[3];
					b += s[2] * s[3];
					n++;
				}
			}
			uint8_t *d = dst + ((size_t)y * TS_PW + x) * 4;
			n = n ? n * 255 : 1;
			d[0] = (uint8_t)(r / n);
			d[1] = (uint8_t)(g / n);
			d[2] = (uint8_t)(b / n);
			d[3] = 0xFF;
		}
	}
}

// (the thread) the picture of item it, card-sized into s_ts_thumb; 0 when there is none or it could not be read
static int ts_thumb(const rbx_store_item *it)
{
	if (!it->png[0])
		return 0;
	char path[128];
	SceIoStat st;
	snprintf(path, sizeof(path), TS_CACHE "%s.png", it->tag);
	if (sceIoGetstat(path, &st) < 0) {
		const char *err = rbx_http_download(it->png, path, "\x89PNG", NULL);
		if (err) {
			RBX_LOG("store: %s: %s", it->png, err);
			return 0;
		}
	}
	int w = 0, h = 0;
	uint8_t *px = rbx_video_load_png(path, &w, &h);
	if (!px || w <= 0 || h <= 0) {
		free(px);
		sceIoRemove(path);   // (not a picture: downloaded again next time)
		return 0;
	}
	ts_scale(px, w, h, s_ts_thumb);
	free(px);
	return 1;
}

// (the thread) the pictures the page shown wants, one after another; each waits until the screen took it. Starts again
// when the page changes
static void ts_previews(void)
{
	for (;;) {
		const int g = s_ts_gen;
		__sync_synchronize();
		const int first = s_ts_first;
		int i = 0;
		for (; i < TS_PER_PAGE && g == s_ts_gen; i++) {
			if (!s_ts_need[i] || s_ts_state != TS_READY || first + i >= s_ts_n)
				continue;
			const int ok = ts_thumb(&s_ts_items[first + i]);
			if (g != s_ts_gen)
				break;
			s_ts_hand_gen = g;
			s_ts_hand_ok = ok;
			__sync_synchronize();
			s_ts_hand = i;
			while (s_ts_hand >= 0 && g == s_ts_gen)
				sceKernelDelayThread(5 * 1000);
		}
		if (i >= TS_PER_PAGE && g == s_ts_gen)
			return;
	}
}

static int ts_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	for (;;) {
		sceKernelWaitSema(s_ts_sema, 1, NULL);
		if (s_ts_list_req) {
			s_ts_list_req = 0;
			char *buf = NULL;
			size_t len = 0;
			int n = -1;
			if (rbx_http_fetch(TS_API, &buf, &len, 20))
				n = rbx_store_parse(buf, len, s_ts_items, RBX_STORE_MAX);
			RBX_LOG("store: list %u bytes, %d themes", (unsigned)len, n);
			free(buf);
			s_ts_n = n < 0 ? 0 : n;
			__sync_synchronize();
			s_ts_state = n < 0 ? TS_FAILED : TS_READY;
		}
		ts_previews();
	}
	return 0;
}

static int ts_start(void)   // the thread and its memory, once a run
{
	if (s_ts_sema >= 0)
		return 1;
	if (!s_ts_items)
		s_ts_items = (rbx_store_item *)malloc(RBX_STORE_MAX * sizeof(rbx_store_item));
	if (!s_ts_thumb)
		s_ts_thumb = (uint8_t *)malloc(TS_PSIZE);
	if (!s_ts_items || !s_ts_thumb)
		return 0;
	const SceUID sema = sceKernelCreateSema("rbx_store", 0, 0, 64, NULL);
	if (sema < 0)
		return 0;
	s_ts_sema = sema;
	// (CPU3 when it is open, else CPU1: as the update check)
	const SceUID t = sceKernelCreateThread("rbx_store", ts_thread, 0x10000100 + 30, 0x20000, 0,
		rbx_cpu3_mask_or(SCE_KERNEL_CPU_MASK_USER_1), NULL);
	if (t < 0 || sceKernelStartThread(t, 0, NULL) < 0) {
		RBX_LOG("store: thread 0x%08x", t);
		sceKernelDeleteSema(sema);
		s_ts_sema = -1;
		return 0;
	}
	return 1;
}

static void ts_list_request(void)
{
	s_ts_state = TS_LOADING;
	s_ts_list_req = 1;
	__sync_synchronize();
	sceKernelSignalSema(s_ts_sema, 1);
}

// ---- the screen (main thread)
static ReiTex *s_ts_tex[TS_PER_PAGE], *s_ts_ring;   // the page's cards, the focus ring (kept for the run: pool textures)
static UiCanvas *s_ts_cv;                          // a card is drawn here, then copied to its texture
static uint8_t *s_ts_pix;                          // the page's pictures while the store is open
static int s_ts_have[TS_PER_PAGE], s_ts_inst[TS_PER_PAGE];   // picture: 0 waiting, 1 shown, 2 none; theme installed

static int ts_installed(const rbx_store_item *it)   // themes/<id>.zip or the folder themes/<id>/
{
	char p[128];
	SceIoStat st;
	snprintf(p, sizeof(p), TS_DIR "%s.zip", it->id);
	if (sceIoGetstat(p, &st) >= 0)
		return 1;
	snprintf(p, sizeof(p), TS_DIR "%s", it->id);
	return sceIoGetstat(p, &st) >= 0 && SCE_S_ISDIR(st.st_mode);
}

static void ts_picture(UiCanvas *c, const uint8_t *rgba, int x, int y)   // (opaque, the corners rounded)
{
	uint32_t *px = ui_pixels(c);
	const int r = 8;
	for (int yy = 0; yy < TS_PH; yy++) {
		int in = 0;
		const int d = yy < r ? r - yy : (yy >= TS_PH - r ? yy - (TS_PH - r - 1) : 0);
		if (d > 0) {
			const float dy = (float)d - 0.5f;
			in = r - (int)sqrtf((float)(r * r) - dy * dy);
		}
		uint32_t *row = px + (size_t)(y + yy) * TS_CW + x;
		const uint8_t *s = rgba + (size_t)yy * TS_PW * 4;
		for (int xx = in; xx < TS_PW - in; xx++)
			row[xx] = (uint32_t)s[xx * 4] | ((uint32_t)s[xx * 4 + 1] << 8) | ((uint32_t)s[xx * 4 + 2] << 16) | 0xFF000000u;
	}
	ui_touch_rect(c, x, y, TS_PW, TS_PH);
}

// card i of the page (item it) painted into its texture: the picture (or its place), the title, "Installed"
static void ts_card(int i, const rbx_store_item *it)
{
	UiCanvas *c = s_ts_cv;
	if (!c || !s_ts_tex[i])
		return;
	const Theme *th = theme();
	ui_clear(c);
	const int bx = TS_RING, by = TS_RING, bw = TS_CW - 2 * TS_RING, bh = TS_CH - 2 * TS_RING;
	rrect(c, bx, by, bw, bh, 12, (th->band & 0x00FFFFFFu) | 0xE8000000u);
	rrect_outline(c, bx, by, bw, bh, 12, 1, (th->edge & 0x00FFFFFFu) | 0x60000000u);
	const int px = bx + 8, py = by + 8;
	if (s_ts_have[i] == 1 && s_ts_pix)
		ts_picture(c, s_ts_pix + (size_t)i * TS_PSIZE, px, py);
	else {
		rrect(c, px, py, TS_PW, TS_PH, 8, UI_RGBA(0, 0, 0, 0x60));
		const char *m = s_ts_have[i] == 2 ? T("No preview") : "...";
		ui_text(c, px + (TS_PW - ui_text_width(0.8f, m)) / 2, py + TS_PH / 2 + 6, COL_DIM, 0.8f, m);
	}
	if (s_ts_inst[i]) {   // (a pill on the picture's corner)
		const char *m = T("Installed");
		const int w = ui_text_width(0.7f, m) + 18, h = 22, x = px + TS_PW - w - 6, y = py + 6;
		rrect(c, x, y, w, h, h / 2, (th->sel & 0x00FFFFFFu) | 0xF0000000u);
		ui_text(c, x + 9, y + 16, UI_RGBA(0x14, 0x14, 0x18, 0xFF), 0.7f, m);
	}
	// the title under the picture: centred, or from the left and cut when it is too long
	const int tw = ui_text_width(0.9f, it->title), ty = py + TS_PH + 25;
	if (tw <= bw - 16)
		ui_text(c, bx + (bw - tw) / 2, ty, COL_TEXT, 0.9f, it->title);
	else
		ui_text_clip(c, bx + 8, ty, COL_TEXT, 0.9f, it->title, bx + 8, bx + bw - 8);
	ui_commit_to(c, s_ts_tex[i]);
}

static void ts_ring_paint(void)
{
	UiCanvas *c = s_ts_cv;
	if (!c || !s_ts_ring)
		return;
	ui_clear(c);
	rrect_outline(c, 0, 0, TS_CW, TS_CH, 16, 2, theme()->focus_glow);
	rrect_outline(c, 2, 2, TS_CW - 4, TS_CH - 4, 14, 2, theme()->focus_bright);
	ui_commit_to(c, s_ts_ring);
}

typedef struct { int x0, y0, x1, y1, act; } TsBtn;   // a button that can be tapped (screen pixels)
enum { TSA_OPEN = 1, TSA_BACK, TSA_PREV, TSA_NEXT, TSA_RETRY };

// a pill button: the key (0x10..0x13 the face buttons, else a letter such as 'L') and its label. Its width
static int ts_pill_w(int key, const char *label)
{
	const char kl[2] = { (char)key, 0 };
	const int iw = key >= 0x10 && key <= 0x13 ? 20 : ui_text_width(0.8f, kl);
	return 12 + iw + 6 + ui_text_width(0.8f, label) + 12;
}
static int ts_pill(UiCanvas *c, int x, int top, int h, int key, const char *label, int dim)
{
	static const int keys[4] = { RBX_KEY_TRIANGLE, RBX_KEY_CIRCLE, RBX_KEY_CROSS, RBX_KEY_SQUARE };
	const char kl[2] = { (char)key, 0 };
	const int face = key >= 0x10 && key <= 0x13, iw = face ? 20 : ui_text_width(0.8f, kl), y = top + h / 2 + 6;
	const int w = ts_pill_w(key, label);
	const uint32_t tc = dim ? COL_DIM : COL_TEXT;
	foot_button(c, x, top, w, h);
	if (face)
		draw_key(c, x + 12, y - 6, y, keys[key - 0x10], tc);
	else
		ui_text(c, x + 12, y, dim ? COL_DIM : COL_SEL, 0.8f, kl);
	ui_text(c, x + 12 + iw + 6, y, tc, 0.8f, label);
	return w;
}

// the screen under the cards: background, header (title, how many), the state's message, the footer's buttons
static void ts_paint(UiCanvas *c, int state, int n, int page, int pages, TsBtn *bt, int *nbt, int ok_key, int back_key)
{
	const Theme *th = theme();
	ui_fill_rows(c, theme_rows(0), 0, 0, SCREEN_W, SCREEN_H);
	ui_rect(c, 0, 0, SCREEN_W, TS_Y0 - 12, (th->band & 0x00FFFFFFu) | 0x90000000u);
	ui_rect(c, 0, TS_Y0 - 12, SCREEN_W, 2, (th->edge & 0x00FFFFFFu) | 0xB0000000u);
	ui_rect(c, 0, TS_Y1 + 8, SCREEN_W, SCREEN_H - TS_Y1 - 8, (th->band & 0x00FFFFFFu) | 0x90000000u);
	ui_rect(c, 0, TS_Y1 + 6, SCREEN_W, 2, (th->edge & 0x00FFFFFFu) | 0xB0000000u);
	for (int k = 0; k < 4; k++)   // (the icon: four small cards)
		rrect(c, 40 + (k & 1) * 16, 18 + (k >> 1) * 13, 13, 10, 3, k ? th->toggle_on : COL_SEL);
	ui_text(c, 84, 38, COL_TEXT, 1.0f, T("Theme Store"));
	if (state == TS_READY && n) {
		char info[48];
		snprintf(info, sizeof(info), T("%d themes"), n);
		ui_text(c, SCREEN_W - 40 - ui_text_width(0.85f, info), 38, COL_SEL, 0.85f, info);
	}
	*nbt = 0;
	const int my = TS_Y0 + TS_VIEW / 2;
	if (state == TS_LOADING || state == TS_NONE) {
		const char *m = T("Loading themes...");
		ui_text(c, (SCREEN_W - ui_text_width(1.0f, m)) / 2, my - 20, COL_ITEM, 1.0f, m);
	} else if (state == TS_FAILED) {
		const char *m1 = T("Could not load the theme list"), *m2 = T("Check the network and try again");
		ui_text(c, (SCREEN_W - ui_text_width(1.0f, m1)) / 2, my - 34, COL_ITEM, 1.0f, m1);
		ui_text(c, (SCREEN_W - ui_text_width(0.85f, m2)) / 2, my - 6, COL_DIM, 0.85f, m2);
		const int w1 = ts_pill_w(ok_key, T("Retry")), w2 = ts_pill_w(back_key, T("Back")), top = my + 18, h = 32;
		int x = (SCREEN_W - w1 - 12 - w2) / 2;
		ts_pill(c, x, top, h, ok_key, T("Retry"), 0);
		bt[(*nbt)++] = (TsBtn){ x, top - 6, x + w1, top + h + 6, TSA_RETRY };
		x += w1 + 12;
		ts_pill(c, x, top, h, back_key, T("Back"), 0);
		bt[(*nbt)++] = (TsBtn){ x, top - 6, x + w2, top + h + 6, TSA_BACK };
	} else if (!n) {
		const char *m = T("No themes found");
		ui_text(c, (SCREEN_W - ui_text_width(1.0f, m)) / 2, my, COL_DIM, 1.0f, m);
	}
	// the footer (as the folder browser's: the pills centred in the band under its line)
	const int band0 = TS_Y1 + 8, h = 28, top = band0 + (SCREEN_H - band0 - h) / 2, y = top + h / 2 + 6;
	int x = 40 - 8;
	struct { int key, act, dim; const char *label; } b[4] = {
		{ ok_key, TSA_OPEN, 0, "Download" }, { back_key, TSA_BACK, 0, "Back" },
		{ 'L', TSA_PREV, page <= 0, "< Prev" }, { 'R', TSA_NEXT, page >= pages - 1, "Next >" } };
	for (int i = 0; i < 4; i++) {
		if ((b[i].act == TSA_OPEN && (state != TS_READY || !n)) || ((b[i].act == TSA_PREV || b[i].act == TSA_NEXT) && pages < 2))
			continue;
		const int w = ts_pill(c, x, top, h, b[i].key, T(b[i].label), b[i].dim);
		bt[(*nbt)++] = (TsBtn){ x, band0, x + w, SCREEN_H, b[i].act };
		x += w + 10;
	}
	if (state == TS_READY && pages > 0) {
		char pg[32];
		snprintf(pg, sizeof(pg), T("Page %d / %d"), page + 1, pages);
		ui_text(c, SCREEN_W - 40 - ui_text_width(0.8f, pg), y, COL_DIM, 0.8f, pg);
	}
}

// the loading icon (as the loading screen's), drawn again each frame over its own patch of the background
static void ts_spinner(UiCanvas *c, int cx, int cy)
{
	const int box = 36;
	const float r = 11.0f;
	ui_fill_rows(c, theme_rows(0), cx - box / 2, cy - box / 2, box, box);
	const uint32_t spc = theme()->spinner;
	const int ph = (int)((rbx_time_us() / 70000) % 12);
	for (int i = 0; i < 12; i++) {
		const float a = i * 6.2832f / 12.0f;
		const int age = (ph - i + 12) % 12, al = 0xFF - age * 0x14;
		ui_circle(c, cx + r * sinf(a), cy - r * cosf(a), 3.0f, (spc & 0xFFFFFFu) | ((uint32_t)(al < 0x20 ? 0x20 : al) << 24));
	}
}

// ---- the dialog: a window in the focus outline's layer (slot 1: over the cards)
static UiCanvas *ts_dlg(void)
{
	if (!s_focus_cv)
		s_focus_cv = ui_canvas(1, 0, 0, SCREEN_W, TS_DLG_H);   // (the size focus_at makes it)
	return s_focus_cv;
}
static void ts_dlg_show(UiCanvas *d)
{
	ui_canvas_move(d, 0, (SCREEN_H - TS_DLG_H) / 2);
	rbx_video_layer_alpha(1, 1.0f);   // (the focus outline's blink left its opacity anywhere)
	ui_commit(d);
}
static void ts_dlg_hide(void)
{
	if (s_focus_cv)
		ui_hide(s_focus_cv);
	s_focus_on = 0;
	s_focus_x = -1;   // (the menu's focus outline drawn again in its layer)
}
#define TS_WX 170
#define TS_WY 10
#define TS_WW (SCREEN_W - 2 * TS_WX)
#define TS_WH 110
// a message and up to two buttons (yes NULL: the no button alone). Button rects in screen pixels
static void ts_dlg_paint(UiCanvas *d, const char *line, const char *yes, const char *no, int ok_key, int back_key, TsBtn *bt,
                         int *nbt)
{
	ui_clear(d);
	window_box(d, TS_WX, TS_WY, TS_WW, TS_WH, COL_SEL, COL_PANEL);
	const int lw = ui_text_width(1.0f, line);
	if (lw <= TS_WW - 48)
		ui_text(d, TS_WX + (TS_WW - lw) / 2, TS_WY + 40, COL_TEXT, 1.0f, line);
	else
		ui_text_clip(d, TS_WX + 24, TS_WY + 40, COL_TEXT, 1.0f, line, TS_WX + 24, TS_WX + TS_WW - 24);
	const int h = 32, top = TS_WY + 62, oy = (SCREEN_H - TS_DLG_H) / 2;
	const int w1 = yes ? ts_pill_w(ok_key, yes) : 0, w2 = ts_pill_w(back_key, no);
	int x = TS_WX + (TS_WW - w1 - (yes ? 14 : 0) - w2) / 2;
	*nbt = 0;
	if (yes) {
		ts_pill(d, x, top, h, ok_key, yes, 0);
		bt[(*nbt)++] = (TsBtn){ x, oy + top - 6, x + w1, oy + top + h + 6, TSA_OPEN };
		x += w1 + 14;
	}
	ts_pill(d, x, top, h, back_key, no, 0);
	bt[(*nbt)++] = (TsBtn){ x, oy + top - 6, x + w2, oy + top + h + 6, TSA_BACK };
	ts_dlg_show(d);
}
// the dialog until a button: 1 yes, 0 no (the back button and START too)
static int ts_ask(const char *line, const char *yes, const char *no, int ok_key, int back_key, uint32_t ok, uint32_t back)
{
	UiCanvas *d = ts_dlg();
	if (!d)
		return 0;
	TsBtn bt[2];
	int nbt = 0, r = -1, t_down = 0, t_x0 = 0, t_y0 = 0;
	ts_dlg_paint(d, line, yes, no, ok_key, back_key, bt, &nbt);
	uint32_t prev = 0xffffffffu;
	for (unsigned fr = 0; r < 0; fr++) {
		SceCtrlData pad;
		re_pad_poll();
		re_pad_read_all(&pad);
		const uint32_t b = pad.buttons | rbx_testpad_step(), pr = b & ~prev;
		prev = b;
		if (pr & ok)
			r = yes ? 1 : 0;
		else if (pr & (back | SCE_CTRL_START))
			r = 0;
		int tx[6], ty[6];
		if (touch_read(tx, ty)) {
			if (!t_down) {
				t_down = 1;
				t_x0 = tx[0];
				t_y0 = ty[0];
			}
		} else if (t_down) {
			t_down = 0;
			for (int i = 0; i < nbt; i++)
				if (t_x0 >= bt[i].x0 && t_x0 < bt[i].x1 && t_y0 >= bt[i].y0 && t_y0 < bt[i].y1)
					r = bt[i].act == TSA_OPEN ? 1 : 0;
		}
		rbx_video_present();
		if ((fr & 31) == 0)
			sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);
	}
	ts_dlg_hide();
	return r;
}

// the zip's download: its progress in the dialog's window (as Content Download's)
static const char *s_ts_dl_title;
static void ts_progress(const char *stage, int pct)
{
	UiCanvas *d = ts_dlg();
	if (!d)
		return;
	ui_clear(d);
	window_box(d, TS_WX, TS_WY, TS_WW, TS_WH, COL_SEL, COL_PANEL);
	char t[128];
	if (pct >= 0)
		snprintf(t, sizeof(t), "%s %s  %d%%", T(stage), s_ts_dl_title, pct);
	else
		snprintf(t, sizeof(t), "%s %s ...", T(stage), s_ts_dl_title);
	ui_text_clip(d, TS_WX + 24, TS_WY + 40, COL_TEXT, 1.0f, t, TS_WX + 24, TS_WX + TS_WW - 24);
	rrect(d, TS_WX + 24, TS_WY + 58, TS_WW - 48, 14, 6, UI_RGBA(0xFF, 0xFF, 0xFF, 0x20));
	if (pct > 0)
		rrect(d, TS_WX + 24, TS_WY + 58, (TS_WW - 48) * (pct > 100 ? 100 : pct) / 100, 14, 6, COL_SEL);
	ui_text(d, TS_WX + 24, TS_WY + TS_WH - 14, COL_DIM, 0.8f, "Do not turn the Vita off");
	ts_dlg_show(d);
	rbx_video_present();
}

// the theme chosen as Settings > Theme does (read again when it is the one in use: a newer copy was downloaded)
static void ts_apply(const char *id)
{
	if (!strcasecmp(g_settings.layout, id)) {
		g_settings.layout[0] = 0;
		rbx_lt();
	}
	snprintf(g_settings.layout, sizeof(g_settings.layout), "%s", id);
	s_lt = rbx_lt();
	s_changed = 1;
	s_drawn_h = 0;
	RBX_LOG("store: theme %s in use", id);
}

static void theme_store(void)
{
	ensure_canvases();
	UiCanvas *c = s_cv;
	if (!ts_start()) {
		rbx_osd_show("%s", T("Not enough memory"));
		return;
	}
	for (int i = 0; i < TS_PER_PAGE; i++)
		if (!s_ts_tex[i])
			s_ts_tex[i] = rbx_video_tex(TS_CW, TS_CH);
	if (!s_ts_ring)
		s_ts_ring = rbx_video_tex(TS_CW, TS_CH);
	if (!s_ts_cv)
		s_ts_cv = ui_canvas(-1, 0, 0, TS_CW, TS_CH);
	s_ts_pix = (uint8_t *)malloc(TS_PER_PAGE * TS_PSIZE);
	focus_off();
	rbx_video_strips_keep(1);
	{	// the list: read when there is none (or it failed, or it is old); else the one read before
		static uint64_t read_at;
		if (s_ts_state == TS_NONE || s_ts_state == TS_FAILED ||
			(s_ts_state == TS_READY && rbx_time_us() - read_at > TS_LIST_AGE)) {
			ts_list_request();
			read_at = rbx_time_us();
		}
	}
	const int o_ok = g_settings.menu_confirm == RBX_CONFIRM_CIRCLE;
	const uint32_t ok = o_ok ? SCE_CTRL_CIRCLE : SCE_CTRL_CROSS, back = o_ok ? SCE_CTRL_CROSS : SCE_CTRL_CIRCLE;
	const int ok_key = o_ok ? 0x11 : 0x12, back_key = o_ok ? 0x12 : 0x11;
	int state = -1, page = 0, pages = 0, cnt = 0, sel = 0, painted = 0, done = 0, gen_drawn = -1;
	float pos = 0, vel = 0, slide = 0, fx = 0, fy = 0, stick = 0;
	int follow = 1, t_down = 0, t_moved = 0, t_x0 = 0, t_y0 = 0, t_last = 0, t_lastx = 0, dragging = 0;
	float t_pos0 = 0;
	uint64_t t_time = 0, rep = 0;
	TsBtn bt[6];
	int nbt = 0;
	unsigned frame = 0;
	uint32_t prev = 0xffffffffu;   // (the press that opened it: not taken)
	while (!done) {
		frame++;
		theme();   // (a theme applied: its colours)
		// ---- the list's state; a page set up when it is ready
		const int now_state = s_ts_state;
		if (now_state != state) {
			state = now_state;
			if (state == TS_READY) {
				pages = (s_ts_n + TS_PER_PAGE - 1) / TS_PER_PAGE;
				page = page < pages ? page : 0;
			} else
				pages = 0;
			gen_drawn = -1;   // (the page set up below)
		}
		if (gen_drawn != s_theme_gen) {   // a new page, or a new theme: the cards and the background drawn again
			if (state == TS_READY && gen_drawn == -1) {
				const int first = page * TS_PER_PAGE;
				cnt = s_ts_n - first < TS_PER_PAGE ? (s_ts_n - first > 0 ? s_ts_n - first : 0) : TS_PER_PAGE;
				s_ts_first = first;
				for (int i = 0; i < TS_PER_PAGE; i++) {
					s_ts_have[i] = 0;
					s_ts_need[i] = s_ts_pix && i < cnt;
					s_ts_inst[i] = i < cnt && ts_installed(&s_ts_items[first + i]);
				}
				__sync_synchronize();
				s_ts_gen++;
				s_ts_hand = -1;
				sceKernelSignalSema(s_ts_sema, 1);
				sel = sel < cnt ? sel : 0;
				pos = 0;
				vel = 0;
				follow = 1;
				fx = (float)((sel % TS_COLS) * (TS_CW + TS_GAP));
				fy = (float)(TS_PAD + (sel / TS_COLS) * TS_STEP);
			}
			if (state != TS_READY)
				cnt = 0;
			for (int i = 0; i < cnt; i++)
				ts_card(i, &s_ts_items[s_ts_first + i]);
			ts_ring_paint();
			gen_drawn = s_theme_gen;
			painted = 0;
		}
		// ---- a picture from the thread
		if (s_ts_hand >= 0) {
			__sync_synchronize();
			const int i = s_ts_hand;
			if (s_ts_hand_gen == s_ts_gen && i < cnt) {
				s_ts_have[i] = s_ts_hand_ok && s_ts_pix ? 1 : 2;
				if (s_ts_have[i] == 1)
					memcpy(s_ts_pix + (size_t)i * TS_PSIZE, s_ts_thumb, TS_PSIZE);
				s_ts_need[i] = 0;
				ts_card(i, &s_ts_items[s_ts_first + i]);
			}
			__sync_synchronize();
			s_ts_hand = -1;
		}
		if (!painted) {
			ts_paint(c, state, state == TS_READY ? s_ts_n : 0, page, pages, bt, &nbt, ok_key, back_key);
			if (state == TS_LOADING || state == TS_NONE)
				ts_spinner(c, SCREEN_W / 2, TS_Y0 + TS_VIEW / 2 + 24);
			ui_commit(c);
			painted = 1;
		} else if (state == TS_LOADING) {
			ts_spinner(c, SCREEN_W / 2, TS_Y0 + TS_VIEW / 2 + 24);
			ui_commit(c);
		}
		// ---- input
		SceCtrlData pad;
		re_pad_poll();
		re_pad_read_all(&pad);
		const uint32_t b = pad.buttons | rbx_testpad_step();
		const int dy_stick = (int)pad.ly - 128;
		const uint32_t pressed_raw = b & ~prev;
		const uint32_t pressed = key_repeat(b, pressed_raw, &rep);
		prev = b;
		int act = 0, move = 0;
		if (pressed & SCE_CTRL_UP) move = -TS_COLS;
		if (pressed & SCE_CTRL_DOWN) move = TS_COLS;
		if (pressed & SCE_CTRL_LEFT) move = -1;
		if (pressed & SCE_CTRL_RIGHT) move = 1;
		if (pressed_raw & ok) act = state == TS_FAILED ? TSA_RETRY : TSA_OPEN;
		else if (pressed_raw & back) act = TSA_BACK;
		else if (pressed_raw & SCE_CTRL_LTRIGGER) act = TSA_PREV;
		else if (pressed_raw & SCE_CTRL_RTRIGGER) act = TSA_NEXT;
		else if (pressed_raw & SCE_CTRL_START) done = 1;
		if (dy_stick < -40 || dy_stick > 40) {   // the stick: the view scrolls as far as it is pushed
			const float f = (float)(abs(dy_stick) - 40) / 88.0f;
			stick = (dy_stick < 0 ? -1.0f : 1.0f) * (2.0f + f * f * 14.0f);
			pos += stick;
			follow = 0;
			vel = 0;
		}
		if (move && cnt) {
			if (!follow) {   // (after a drag the focus may be out of sight: from the row nearest it)
				const int r0 = (int)ceilf((pos - TS_PAD) / TS_STEP), r1 = (int)floorf((pos + TS_VIEW - TS_PAD - TS_CH) / TS_STEP);
				const int r = sel / TS_COLS;
				if (r < r0 && r0 * TS_COLS < cnt) sel = r0 * TS_COLS + sel % TS_COLS;
				if (r > r1 && r1 >= 0) sel = r1 * TS_COLS + sel % TS_COLS;
				sel = sel < cnt ? sel : cnt - 1;
			}
			const int to = sel + move;
			if (move == TS_COLS && to >= cnt && sel / TS_COLS < (cnt - 1) / TS_COLS)
				sel = cnt - 1;   // (down to a shorter last row: its last card)
			else if (to >= 0 && to < cnt)
				sel = to;
			follow = 1;
			vel = 0;
		}
		// touch: the cards (a drag scrolls with inertia, a tap picks, a tap on the card in focus opens it; a swipe to
		// the side turns the page), the buttons
		{
			int tx[6], ty[6];
			const int tn = touch_read(tx, ty);
			if (tn) {
				if (!t_down) {
					t_down = 1;
					t_moved = 0;
					t_x0 = t_lastx = tx[0];
					t_y0 = t_last = ty[0];
					t_pos0 = pos;
					t_time = rbx_time_us();
					dragging = ty[0] >= TS_Y0 && ty[0] < TS_Y1 && state == TS_READY;
					if (dragging)
						vel = 0;
				} else {
					if (abs(ty[0] - t_y0) > 12 || abs(tx[0] - t_x0) > 12)
						t_moved = 1;
					if (dragging && t_moved) {
						follow = 0;
						const float d = (float)(t_last - ty[0]);
						vel = vel * 0.4f + d * 0.6f;   // (the finger's speed, smoothed: kept when it leaves)
						pos = t_pos0 + (float)(t_y0 - ty[0]);
					}
					t_last = ty[0];
					t_lastx = tx[0];
				}
			} else if (t_down) {
				t_down = 0;
				const int dx = t_lastx - t_x0, dy = t_last - t_y0;
				if (!t_moved && rbx_time_us() - t_time < 500000) {
					int hit = 0;
					for (int i = 0; i < nbt; i++)
						if (t_x0 >= bt[i].x0 && t_x0 < bt[i].x1 && t_y0 >= bt[i].y0 && t_y0 < bt[i].y1) {
							act = bt[i].act;
							hit = 1;
						}
					if (!hit && dragging && cnt) {   // a card
						const int gx = t_x0 - TS_X0, gy = (int)((float)(t_y0 - TS_Y0) + pos) - TS_PAD;
						const int col = gx / (TS_CW + TS_GAP), row = gy / TS_STEP;
						if (gx >= 0 && gy >= 0 && col < TS_COLS && gx % (TS_CW + TS_GAP) < TS_CW && gy % TS_STEP < TS_CH) {
							const int i = row * TS_COLS + col;
							if (i < cnt) {
								if (i == sel)
									act = TSA_OPEN;
								sel = i;
								follow = 1;
								vel = 0;
							}
						}
					}
				} else if (dragging && abs(dx) > 90 && abs(dx) > 2 * abs(dy) && rbx_time_us() - t_time < 600000) {
					act = dx < 0 ? TSA_NEXT : TSA_PREV;   // (a quick swipe to the side)
					vel = 0;
				} else if (dragging)
					vel = flick_boost(vel);
				dragging = 0;
			}
		}
		// ---- actions
		if (act == TSA_BACK)
			done = 1;
		else if (act == TSA_RETRY && state == TS_FAILED)
			ts_list_request();
		else if ((act == TSA_PREV || act == TSA_NEXT) && state == TS_READY) {
			const int np = page + (act == TSA_NEXT ? 1 : -1);
			if (np >= 0 && np < pages) {
				page = np;
				sel = 0;
				slide = act == TSA_NEXT ? 90.0f : -90.0f;
				gen_drawn = -1;
			}
		} else if (act == TSA_OPEN && state == TS_READY && sel < cnt) {
			const rbx_store_item *it = &s_ts_items[s_ts_first + sel];
			char line[160];
			snprintf(line, sizeof(line), T("Download %s?"), it->title);
			// (the cards dimmed under the window: the strips as they were drawn last, fainter)
			ReiStrip dst[TS_PER_PAGE + 1];
			int dn = 0;
			for (int i = 0; i < cnt && dn < TS_PER_PAGE; i++) {
				const int x = TS_X0 + (i % TS_COLS) * (TS_CW + TS_GAP), y = TS_Y0 + TS_PAD + (i / TS_COLS) * TS_STEP - (int)floorf(pos + 0.5f);
				dst[dn++] = (ReiStrip){ .t = s_ts_tex[i], .x = x, .y = y, .dim = 170 };
			}
			rbx_video_strips(dst, dn, TS_Y0, TS_Y1);
			if (ts_ask(line, T("Download"), T("Cancel"), ok_key, back_key, ok, back)) {
				char dest[128];
				snprintf(dest, sizeof(dest), TS_DIR "%s.zip", it->id);
				s_ts_dl_title = it->title;
				ts_progress("Downloading", 0);   // (at once: the store's thread may finish a picture first)
				const char *err = rbx_http_download(it->zip, dest, "PK", ts_progress);
				RBX_LOG("store: %s to %s: %s", it->zip, dest, err ? err : "done");
				if (err) {
					snprintf(line, sizeof(line), T("Download failed: %s"), T(err));
					ts_ask(line, NULL, T("Close"), ok_key, back_key, ok, back);
				} else {
					s_lt_count = 0;   // (Settings > Theme lists it)
					s_ts_inst[sel] = 1;
					ts_card(sel, it);   // (its "Installed": the texture under the window, drawn again)
					if (ts_ask(T("Installed. Choose it in Settings > Theme."), T("Apply now"), T("Close"), ok_key, back_key, ok,
						back))
						ts_apply(it->id);
				}
			}
			ts_dlg_hide();
			prev = 0xffffffffu;   // (the button that closed the window, still down)
			t_down = 0;
			painted = 0;
		}
		if (done)
			break;
		// ---- motion
		const int rows = (cnt + TS_COLS - 1) / TS_COLS;
		const int content = rows ? TS_PAD * 2 + rows * TS_STEP - TS_GAP : 0;
		const float maxp = content > TS_VIEW ? (float)(content - TS_VIEW) : 0.0f;
		if (follow) {   // the view eases to keep the card in focus in sight
			const float sy = (float)(TS_PAD + (sel / TS_COLS) * TS_STEP), margin = 10.0f;
			float tgt = pos;
			if (sy - margin < tgt) tgt = sy - margin;
			if (sy + TS_CH + margin > tgt + TS_VIEW) tgt = sy + TS_CH + margin - TS_VIEW;
			tgt = tgt < 0 ? 0 : tgt > maxp ? maxp : tgt;
			pos += (tgt - pos) * 0.25f;
			if (fabsf(tgt - pos) < 0.3f)
				pos = tgt;
		} else if (!t_down) {   // inertia, then a soft stop back inside the ends
			pos += vel;
			vel *= 0.95f;
			if (fabsf(vel) < 0.05f)
				vel = 0;
			if (pos < 0) { pos += (0 - pos) * 0.25f; vel *= 0.5f; }
			if (pos > maxp) { pos += (maxp - pos) * 0.25f; vel *= 0.5f; }
		} else {   // (dragged past an end: it gives way at half the finger's speed)
			if (pos < 0) pos *= 0.5f;
			if (pos > maxp) pos = maxp + (pos - maxp) * 0.5f;
		}
		const float tfx = (float)((sel % TS_COLS) * (TS_CW + TS_GAP)), tfy = (float)(TS_PAD + (sel / TS_COLS) * TS_STEP);
		fx += (tfx - fx) * 0.35f;
		fy += (tfy - fy) * 0.35f;
		if (fabsf(tfx - fx) < 0.3f) fx = tfx;
		if (fabsf(tfy - fy) < 0.3f) fy = tfy;
		slide *= 0.78f;
		if (fabsf(slide) < 0.5f)
			slide = 0;
		// ---- the strips: the cards, the focus ring over the card in focus (its glow beating as the menu's)
		ReiStrip st[TS_PER_PAGE + 1];
		int ns = 0;
		const int xo = TS_X0 + (int)slide, yo = TS_Y0 - (int)floorf(pos + 0.5f);
		for (int i = 0; i < cnt; i++)
			if (s_ts_tex[i])
				st[ns++] = (ReiStrip){ .t = s_ts_tex[i], .x = xo + (i % TS_COLS) * (TS_CW + TS_GAP), .y = yo + TS_PAD + (i / TS_COLS) * TS_STEP };
		if (cnt && s_ts_ring) {
			const float p = 0.5f + 0.5f * sinf((float)(rbx_time_us() % 1000000) * 6.2832f / 1e6f);
			st[ns++] = (ReiStrip){ .t = s_ts_ring, .x = xo + (int)floorf(fx + 0.5f), .y = yo + (int)floorf(fy + 0.5f),
				.dim = (int)(150.0f * (1.0f - p)) };
		}
		rbx_video_strips(st, ns, TS_Y0, TS_Y1);
		shot_check(c);   // (log builds: vita.py shot)
		rbx_video_present();
		if ((frame & 31) == 0)
			sceKernelPowerTick(SCE_KERNEL_POWER_TICK_DEFAULT);
	}
	// closed: the thread stops after what it is doing; the page's pictures freed (the textures stay for the next time)
	for (int i = 0; i < TS_PER_PAGE; i++)
		s_ts_need[i] = 0;
	__sync_synchronize();
	s_ts_gen++;
	s_ts_hand = -1;
	free(s_ts_pix);
	s_ts_pix = NULL;
	ts_dlg_hide();
	rbx_video_strips(NULL, 0, 0, 0);
	rbx_video_strips_keep(0);
	ui_clear(c);
	s_drawn_h = 0;
	s_dirty = 1;
	s_mt_block = rbx_time_us() + 300000;   // (the finger that tapped a button: not a tap on the menu)
	s_prev_buttons = 0xffffffffu;   // (the button that closed it, still down: not a press in the menu)
}
