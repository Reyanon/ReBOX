// Drawing layer for menu, notices, FPS (ported from ReSys12 / ReST-V). See ui.h.
#include "ui.h"

#include <math.h>
#include <psp2/pgf.h>
#include <psp2/pvf.h>
#include <psp2/sysmodule.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "platform/log.h"
#include "frontend/video.h"

// a UI theme's own font (TTF / OTF, ui_font_set): stb_truetype (public domain / MIT, from VitaSDK's headers)
#include <psp2/kernel/clib.h>
#define STB_TRUETYPE_IMPLEMENTATION
#define STBTT_STATIC
#include <stb_truetype.h>
static stbtt_fontinfo s_tt;
static unsigned char *s_ttbuf;
static float s_ttsc;   // (its pixels per unit: the system font's capital height, times the theme's scale)
static int s_tt_on, s_tt_dy, s_sys_cap;

// ---- font: system default PGF (Latin); ASCII 32..126 glyphs unpacked once up front ----
typedef struct {
	uint8_t *px; // 8-bit coverage (0..255)
	int w, h, left, top;
	float adv;
} Glyph;
static Glyph s_glyph[96];
static SceFontLibHandle s_lib;
static SceFontHandle s_font;
// (user 11-22, the menus in 14 languages: any letter, UTF-8. ASCII stays in s_glyph; the others are made from the
// system's Latin, Japanese or Korean font when first drawn and kept in a table)
static SceFontHandle s_font_jp, s_font_kr;
static int s_jp_tried, s_kr_tried, s_cn_tried;
// (Chinese: the system has no Chinese PGF; its Chinese vector font is a PVF, opened when first needed)
static ScePvfLibId s_pvf_lib;
static ScePvfFontId s_font_cn;
static int s_han_cn; // Han letters from the Chinese font first (a Chinese menu language)
#define SC_MAX 16   // (sizes of letters kept; one more takes the oldest slot over: a theme may use many)
#define SC_PH 4
typedef struct { uint8_t *px; int w, h, dx, dy; } SGlyph;
typedef struct { uint32_t cp; Glyph g; SGlyph *sc[SC_MAX]; } DGlyph;
#define DG_N 4096   // (open addressing; a menu in Japanese uses a few hundred letters)
static DGlyph *s_dg;

static void *font_alloc(void *u, unsigned int n) { (void)u; return malloc(n); }
static void font_free(void *u, void *p) { (void)u; free(p); }

void ui_init(void)
{
	if (s_lib)
		return;
	sceSysmoduleLoadModule(SCE_SYSMODULE_PGF);
	SceFontNewLibParams params;
	memset(&params, 0, sizeof(params));
	params.numFonts = 4;
	params.allocFunc = font_alloc;
	params.freeFunc = font_free;
	unsigned int err = 0;
	s_lib = sceFontNewLib(&params, &err);
	if (!s_lib) {
		RBX_LOG("ui: sceFontNewLib failed %08x", err);
		return;
	}
	SceFontStyle style;
	memset(&style, 0, sizeof(style));
	style.fontH = 10.0f; // same conditions as vita2d_load_default_pgf (checked by disassembly)
	style.fontV = 10.0f;
	style.fontLanguage = SCE_FONT_LANGUAGE_LATIN;
	const int idx = sceFontFindOptimumFont(s_lib, &style, &err);
	s_font = sceFontOpen(s_lib, idx >= 0 ? idx : 0, 0, &err);
	if (!s_font) {
		RBX_LOG("ui: sceFontOpen failed %08x", err);
		return;
	}
	for (int ch = 32; ch < 128; ch++) {
		Glyph *g = &s_glyph[ch - 32];
		SceFontCharInfo ci;
		if (sceFontGetCharInfo(s_font, (unsigned)ch, &ci) < 0)
			continue;
		g->w = (int)ci.bitmapWidth;
		g->h = (int)ci.bitmapHeight;
		g->left = (int)ci.bitmapLeft;
		g->top = (int)ci.bitmapTop;
		g->adv = (float)ci.sfp26AdvanceH / 64.0f;
		if (g->w <= 0 || g->h <= 0)
			continue;
		g->px = (uint8_t *)calloc((size_t)g->w * g->h, 1);
		SceFontGlyphImage im;
		memset(&im, 0, sizeof(im));
		im.pixelFormat = SCE_FONT_PIXELFORMAT_8;
		// xPos64/yPos64 = top-left of the glyph image within the buffer (vita2d passes the atlas cell position << 6)
		im.xPos64 = 0;
		im.yPos64 = 0;
		im.bufWidth = (unsigned short)g->w;
		im.bufHeight = (unsigned short)g->h;
		im.bytesPerLine = (unsigned short)g->w;
		im.bufferPtr = (unsigned int)(uintptr_t)g->px;
		sceFontGetCharGlyphImage(s_font, (unsigned)ch, &im);
	}
	s_sys_cap = s_glyph['H' - 32].top > 0 ? s_glyph['H' - 32].top : 14;
	RBX_LOG("ui: system font ok ('A' %dx%d top %d adv %.1f)", s_glyph['A' - 32].w, s_glyph['A' - 32].h, s_glyph['A' - 32].top,
		(double)s_glyph['A' - 32].adv);
}

static SceFontHandle open_lang(int lang)
{
	if (!s_lib)
		return NULL;
	SceFontStyle style;
	memset(&style, 0, sizeof(style));
	style.fontH = 10.0f;
	style.fontV = 10.0f;
	style.fontLanguage = (unsigned short)lang;
	unsigned int err = 0;
	const int idx = sceFontFindOptimumFont(s_lib, &style, &err);
	SceFontHandle f = idx >= 0 ? sceFontOpen(s_lib, idx, 0, &err) : NULL;
	RBX_LOG("ui: font for language %d: %s (%08x)", lang, f ? "open" : "none", err);
	return f;
}

// a letter from the theme's font; 0 when it has none (the system's fonts then)
static int glyph_tt(uint32_t cp, Glyph *g)
{
	const int gi = stbtt_FindGlyphIndex(&s_tt, (int)cp);
	if (!gi && cp != ' ')
		return 0;
	int adv, lsb, x0, y0, x1, y1;
	stbtt_GetGlyphHMetrics(&s_tt, gi, &adv, &lsb);
	stbtt_GetGlyphBitmapBox(&s_tt, gi, s_ttsc, s_ttsc, &x0, &y0, &x1, &y1);
	g->w = x1 - x0;
	g->h = y1 - y0;
	g->left = x0;
	g->top = -y0 + s_tt_dy;
	g->adv = (float)adv * s_ttsc;
	g->px = NULL;
	if (g->w > 0 && g->h > 0) {
		if (!(g->px = (uint8_t *)calloc((size_t)g->w * g->h, 1)))
			return 0;
		stbtt_MakeGlyphBitmap(&s_tt, g->px, g->w, g->h, g->w, s_ttsc, s_ttsc, gi);
	} else
		g->w = g->h = 0;
	return 1;
}
static int glyph_from(SceFontHandle f, uint32_t cp, Glyph *g);
static void *pvf_alloc(void *u, unsigned int n) { (void)u; return malloc(n); }
static void *pvf_realloc(void *u, void *p, unsigned int n) { (void)u; return realloc(p, n); }
static void pvf_free(void *u, void *p) { (void)u; free(p); }
// the system's Chinese font, sized as the Japanese one (the same advance for a Han letter)
static void open_cn(void)
{
	ScePvfInitRec ir;
	memset(&ir, 0, sizeof(ir));
	ir.maxNumFonts = 2;
	ir.allocFunc = pvf_alloc;
	ir.reallocFunc = pvf_realloc;
	ir.freeFunc = pvf_free;
	ScePvfError err = 0;
	s_pvf_lib = scePvfNewLib(&ir, &err);
	if (!s_pvf_lib) {
		RBX_LOG("ui: scePvfNewLib failed %08x", (unsigned)err);
		return;
	}
	scePvfSetResolution(s_pvf_lib, 72.0f, 72.0f);
	ScePvfFontStyleInfo st;
	memset(&st, 0, sizeof(st));
	st.languageCode = SCE_PVF_LANGUAGE_C;
	const ScePvfFontIndex idx = scePvfFindOptimumFont(s_pvf_lib, &st, &err);
	s_font_cn = idx >= 0 ? scePvfOpen(s_pvf_lib, idx, 0, &err) : 0;
	if (!s_font_cn) {
		RBX_LOG("ui: Chinese font: none (%08x)", (unsigned)err);
		return;
	}
	float size = 10.0f;
	scePvfSetCharSize(s_font_cn, size, size);
	ScePvfCharInfo ci;
	Glyph jg;
	memset(&jg, 0, sizeof(jg));
	if (!s_jp_tried) { s_jp_tried = 1; s_font_jp = open_lang(SCE_FONT_LANGUAGE_JAPANESE); }
	if (scePvfGetCharInfo(s_font_cn, 0x4E2D, &ci) >= 0 && ci.glyphMetrics.horizontalAdvance64 > 0 &&
		glyph_from(s_font_jp, 0x4E2D, &jg) && jg.adv > 0.0f) {
		size *= jg.adv * 64.0f / (float)ci.glyphMetrics.horizontalAdvance64;
		scePvfSetCharSize(s_font_cn, size, size);
	}
	free(jg.px);
	RBX_LOG("ui: Chinese font open (size %.2f)", size);
}
static int glyph_cn(uint32_t cp, Glyph *g)
{
	ScePvfCharInfo ci;
	if (!s_font_cn || scePvfGetCharInfo(s_font_cn, cp, &ci) < 0)
		return 0;
	// (the PVF leaves the bitmap fields empty: the box from the outline's metrics, in 1/64 pixels)
	const ScePvfIGlyphMetricsInfo *m = &ci.glyphMetrics;
	const int bx = m->horizontalBearingX64, by = m->horizontalBearingY64;
	g->left = bx >> 6;
	g->top = (by + 63) >> 6;
	g->w = ((bx + (int)m->width64 + 63) >> 6) - g->left;
	g->h = g->top - ((by - (int)m->height64) >> 6);
	g->adv = (float)m->horizontalAdvance64 / 64.0f;
	if (g->adv <= 0.0f && (g->w <= 0 || g->h <= 0))
		return 0;
	g->px = NULL;
	if (g->w > 0 && g->h > 0) {
		if (!(g->px = (uint8_t *)calloc((size_t)g->w * g->h, 1)))
			return 0;
		ScePvfUserImageBufferRec im;
		memset(&im, 0, sizeof(im));
		im.pixelFormat = SCE_PVF_USERIMAGE_DIRECT8;
		im.xPos64 = -g->left * 64;
		im.yPos64 = g->top * 64;
		im.rect.width = (ScePvfU16)g->w;
		im.rect.height = (ScePvfU16)g->h;
		im.bytesPerLine = (ScePvfU16)g->w;
		im.buffer = g->px;
		scePvfGetCharGlyphImage(s_font_cn, cp, &im);
	}
	return 1;
}
static int glyph_from(SceFontHandle f, uint32_t cp, Glyph *g)
{
	SceFontCharInfo ci;
	if (!f || sceFontGetCharInfo(f, cp, &ci) < 0)
		return 0;
	g->w = (int)ci.bitmapWidth;
	g->h = (int)ci.bitmapHeight;
	g->left = (int)ci.bitmapLeft;
	g->top = (int)ci.bitmapTop;
	g->adv = (float)ci.sfp26AdvanceH / 64.0f;
	if (g->adv <= 0.0f && (g->w <= 0 || g->h <= 0))
		return 0;   // (the font has no such letter)
	g->px = NULL;
	if (g->w > 0 && g->h > 0) {
		g->px = (uint8_t *)calloc((size_t)g->w * g->h, 1);
		if (!g->px)
			return 0;
		SceFontGlyphImage im;
		memset(&im, 0, sizeof(im));
		im.pixelFormat = SCE_FONT_PIXELFORMAT_8;
		im.bufWidth = (unsigned short)g->w;
		im.bufHeight = (unsigned short)g->h;
		im.bytesPerLine = (unsigned short)g->w;
		im.bufferPtr = (unsigned int)(uintptr_t)g->px;
		sceFontGetCharGlyphImage(f, cp, &im);
	}
	return 1;
}

static int is_hangul(uint32_t cp) { return (cp >= 0xAC00 && cp <= 0xD7A3) || (cp >= 0x1100 && cp <= 0x11FF) || (cp >= 0x3130 && cp <= 0x318F); }
static int is_cjk(uint32_t cp)
{
	return (cp >= 0x3000 && cp <= 0x30FF) || (cp >= 0x3400 && cp <= 0x9FFF) || (cp >= 0xFF00 && cp <= 0xFFEF) ||
		(cp >= 0x31F0 && cp <= 0x31FF);
}

// a letter outside ASCII: the table's, made the first time (Korean letters from the Korean font, Japanese and the other
// CJK ones from the Japanese font, the rest from the Latin font, then the others when it has none)
static DGlyph *dglyph(uint32_t cp)
{
	if (!s_dg && !(s_dg = (DGlyph *)calloc(DG_N, sizeof(DGlyph))))
		return NULL;
	unsigned h = (cp * 2654435761u) & (DG_N - 1);
	for (int n = 0; n < DG_N; n++, h = (h + 1) & (DG_N - 1)) {
		DGlyph *d = &s_dg[h];
		if (d->cp == cp)
			return d->g.adv > 0.0f || d->g.px ? d : NULL;
		if (d->cp)
			continue;
		d->cp = cp;   // (a free slot: made now; a letter no font has stays as an empty entry)
		if (is_hangul(cp) && !s_kr_tried) { s_kr_tried = 1; s_font_kr = open_lang(SCE_FONT_LANGUAGE_KOREAN); }
		if ((is_cjk(cp) || is_hangul(cp)) && !s_jp_tried) { s_jp_tried = 1; s_font_jp = open_lang(SCE_FONT_LANGUAGE_JAPANESE); }
		if (is_cjk(cp) && s_han_cn && !s_cn_tried) { s_cn_tried = 1; open_cn(); }
		SceFontHandle order[3] = { s_font, s_font_jp, s_font_kr };
		if (is_hangul(cp)) { order[0] = s_font_kr; order[1] = s_font_jp; order[2] = s_font; }
		else if (is_cjk(cp)) { order[0] = s_font_jp; order[1] = s_font_kr; order[2] = s_font; }
		if (s_tt_on && glyph_tt(cp, &d->g))
			return d;
		if (is_cjk(cp) && s_han_cn && glyph_cn(cp, &d->g)) // (a Chinese menu: Han letters in their Chinese forms)
			return d;
		for (int k = 0; k < 3; k++)
			if (glyph_from(order[k], cp, &d->g))
				return d;
		if (is_cjk(cp) && glyph_cn(cp, &d->g))
			return d;
		memset(&d->g, 0, sizeof(d->g));
		return NULL;
	}
	return NULL;
}

// the next letter of UTF-8 text (a byte that is not valid UTF-8: taken as it is)
static uint32_t utf8_next(const char **ps)
{
	const unsigned char *s = (const unsigned char *)*ps;
	uint32_t c = s[0];
	int n = c < 0x80 ? 0 : c >= 0xF0 ? 3 : c >= 0xE0 ? 2 : c >= 0xC0 ? 1 : 0;
	if (n) {
		c &= 0x3F >> n;
		for (int i = 1; i <= n; i++) {
			if ((s[i] & 0xC0) != 0x80) {
				n = 0;
				c = s[0];
				break;
			}
			c = (c << 6) | (s[i] & 0x3F);
		}
	}
	*ps = (const char *)(s + 1 + n);
	return c;
}

void ui_fini(void)
{
	if (s_font)
		sceFontClose(s_font);
	if (s_lib)
		sceFontDoneLib(s_lib);
	s_font = NULL;
	s_lib = NULL;
}

// ---- canvas ----
// colors kept as premultiplied RGBA; compositing is only mul/add (no divide). vita2d blends straight alpha
// (SRC_ALPHA, ONE_MINUS_SRC_ALPHA), so the copy into the texture divides the colours by alpha again (ui_commit).
// Only the changed area (dirty) is copied to the GPU texture (3 textures rotate, so union of the last 3 areas)
#define NBUF 4 // GPU may still be reading an earlier texture (CPU up to 2 frames ahead, 3 with the frame buffer: ADR-195)
typedef struct { int x0, y0, x1, y1; } Rect;
struct UiCanvas {
	int slot, x, y, w, h;
	uint32_t *px; // cached CPU copy (RGBA, premultiplied)
	ReiTex *tex[NBUF];
	int cur;
	Rect dirty;        // area changed since the last commit
	Rect hist[NBUF];   // area per commit (to know what changed since texture i last got data)
	int full[NBUF];    // whole texture not yet in sync
	int cy0, cy1;      // drawing rows limit (ui_clip_y; rect, line, circle, text)
	int cx0, cx1;      // drawing columns limit (ui_clip_x; rects only)
};

static void dirty_add(UiCanvas *c, int x0, int y0, int x1, int y1);
void ui_image(UiCanvas *c, const uint8_t *rgba, int w, int h, unsigned level)
{
	if (!c || !rgba || w <= 0 || h <= 0)
		return;
	// bilinear (smooth, not blocky), worked out once for this image, size and level, then copied
	static uint32_t *cache;
	static const uint8_t *c_src;
	static int c_w, c_h;
	static unsigned c_level;
	if (!cache || c_src != rgba || c_w != c->w || c_h != c->h || c_level != level) {
		free(cache);
		cache = (uint32_t *)malloc((size_t)c->w * c->h * 4);
		if (!cache)
			return;
		c_src = rgba; c_w = c->w; c_h = c->h; c_level = level;
		for (int y = 0; y < c->h; y++) {
			// source position of the pixel centre, 8 fractional bits
			int sy = (int)(((2 * y + 1) * h * 128) / c->h) - 128;
			if (sy < 0) sy = 0;
			int y0 = sy >> 8, fy = sy & 255, y1 = y0 + 1 < h ? y0 + 1 : h - 1;
			if (y0 >= h) { y0 = y1 = h - 1; fy = 0; }
			const uint8_t *r0 = rgba + (size_t)y0 * w * 4, *r1 = rgba + (size_t)y1 * w * 4;
			uint32_t *o = cache + (size_t)y * c->w;
			for (int x = 0; x < c->w; x++) {
				int sx = (int)(((2 * x + 1) * w * 128) / c->w) - 128;
				if (sx < 0) sx = 0;
				int x0 = sx >> 8, fx = sx & 255, x1 = x0 + 1 < w ? x0 + 1 : w - 1;
				if (x0 >= w) { x0 = x1 = w - 1; fx = 0; }
				const uint8_t *a = r0 + x0 * 4, *b = r0 + x1 * 4, *cc = r1 + x0 * 4, *d = r1 + x1 * 4;
				uint32_t px = 0xFF000000u;
				for (int k = 0; k < 3; k++) {
					const unsigned top = a[k] * (256 - fx) + b[k] * fx, bot = cc[k] * (256 - fx) + d[k] * fx;
					const unsigned v = (top * (256 - fy) + bot * fy) >> 16;
					px |= (v * level >> 8) << (8 * k);
				}
				o[x] = px;
			}
		}
	}
	memcpy(c->px, cache, (size_t)c->w * c->h * 4);
	dirty_add(c, 0, 0, c->w, c->h);
}

void ui_blit(UiCanvas *c, const uint32_t *px)
{
	if (!c || !px)
		return;
	memcpy(c->px, px, (size_t)c->w * c->h * 4);
	dirty_add(c, 0, 0, c->w, c->h);
}
void ui_blit_rect(UiCanvas *c, const uint32_t *px, int x, int y, int w, int h)
{
	if (!c || !px)
		return;
	if (x < 0) { w += x; x = 0; }
	if (y < 0) { h += y; y = 0; }
	if (x + w > c->w) w = c->w - x;
	if (y + h > c->h) h = c->h - y;
	if (w <= 0 || h <= 0)
		return;
	for (int yy = y; yy < y + h; yy++)
		memcpy(c->px + (size_t)yy * c->w + x, px + (size_t)yy * c->w + x, (size_t)w * 4);
	dirty_add(c, x, y, x + w, y + h);
}

static void dirty_add(UiCanvas *c, int x0, int y0, int x1, int y1)
{
	if (x0 < 0) x0 = 0;
	if (y0 < 0) y0 = 0;
	if (x1 > c->w) x1 = c->w;
	if (y1 > c->h) y1 = c->h;
	if (x1 <= x0 || y1 <= y0)
		return;
	Rect *d = &c->dirty;
	if (d->x1 <= d->x0) {
		d->x0 = x0; d->y0 = y0; d->x1 = x1; d->y1 = y1;
		return;
	}
	if (x0 < d->x0) d->x0 = x0;
	if (y0 < d->y0) d->y0 = y0;
	if (x1 > d->x1) d->x1 = x1;
	if (y1 > d->y1) d->y1 = y1;
}

UiCanvas *ui_canvas(int slot, int x, int y, int w, int h)
{
	UiCanvas *c = (UiCanvas *)calloc(1, sizeof(UiCanvas));
	c->slot = slot;
	c->x = x;
	c->y = y;
	c->w = w;
	c->h = h;
	c->px = (uint32_t *)calloc((size_t)w * h, 4);
	c->cy0 = 0;
	c->cy1 = h;
	c->cx0 = 0;
	c->cx1 = w;
	for (int i = 0; i < NBUF; i++) {
		c->tex[i] = rbx_video_tex(w, h);
		c->full[i] = 1;
	}
	c->cur = -1;
	RBX_LOG("ui: canvas slot %d %dx%d tex %p %p %p", slot, w, h, (void *)c->tex[0], (void *)c->tex[1], (void *)c->tex[2]);
	return c;
}

uint32_t *ui_pixels(UiCanvas *c) { return c->px; }
int ui_canvas_w(const UiCanvas *c) { return c->w; }
int ui_canvas_h(const UiCanvas *c) { return c->h; }
const struct ReiTex *ui_tex(UiCanvas *c) { return c->cur >= 0 ? c->tex[c->cur] : NULL; }
void ui_clip_y(UiCanvas *c, int y0, int y1)
{
	c->cy0 = y0 < 0 ? 0 : y0;
	c->cy1 = y1 > c->h ? c->h : y1;
}

void ui_clip_x(UiCanvas *c, int x0, int x1)
{
	c->cx0 = x0 < 0 ? 0 : x0;
	c->cx1 = x1 > c->w ? c->w : x1;
}

void ui_canvas_move(UiCanvas *c, int x, int y)
{
	c->x = x;
	c->y = y;
}

void ui_touch(UiCanvas *c) { dirty_add(c, 0, 0, c->w, c->h); }
void ui_touch_rect(UiCanvas *c, int x, int y, int w, int h) { dirty_add(c, x, y, x + w, y + h); }

void ui_clear(UiCanvas *c)
{
	memset(c->px, 0, (size_t)c->w * c->h * 4);
	dirty_add(c, 0, 0, c->w, c->h);
}

// rectangle set to colour col (replaced, not blended; premultiplied here): no reads, as fast as a clear
static inline uint32_t premul(uint32_t col, unsigned cov);
void ui_fill(UiCanvas *c, int x, int y, int w, int h, uint32_t col)
{
	int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y, x1 = x + w > c->w ? c->w : x + w, y1 = y + h > c->h ? c->h : y + h;
	if (x1 <= x0 || y1 <= y0)
		return;
	const uint32_t s = premul(col, 255);
	for (int yy = y0; yy < y1; yy++) {
		uint32_t *row = c->px + (size_t)yy * c->w;
		for (int xx = x0; xx < x1; xx++)
			row[xx] = s;
	}
	dirty_add(c, x0, y0, x1, y1);
}

// as ui_fill, within the clip (ui_clip_x / ui_clip_y): a see-through colour set as it is, not blended over what is there
void ui_set_rect(UiCanvas *c, int x, int y, int w, int h, uint32_t col)
{
	int x0 = x < c->cx0 ? c->cx0 : x, y0 = y < c->cy0 ? c->cy0 : y, x1 = x + w > c->cx1 ? c->cx1 : x + w, y1 = y + h > c->cy1 ? c->cy1 : y + h;
	if (x1 <= x0 || y1 <= y0)
		return;
	const uint32_t s = premul(col, 255);
	for (int yy = y0; yy < y1; yy++) {
		uint32_t *row = c->px + (size_t)yy * c->w;
		for (int xx = x0; xx < x1; xx++)
			row[xx] = s;
	}
	dirty_add(c, x0, y0, x1, y1);
}

void ui_clear_rect(UiCanvas *c, int x, int y, int w, int h)
{
	int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y, x1 = x + w > c->w ? c->w : x + w, y1 = y + h > c->h ? c->h : y + h;
	for (int yy = y0; yy < y1; yy++)
		memset(c->px + (size_t)yy * c->w + x0, 0, (size_t)(x1 - x0) * 4);
	dirty_add(c, x0, y0, x1, y1);
}

// premultiplied -> straight alpha (vita2d blending): colour * 255 / alpha, with a reciprocal table
static uint32_t s_inv[256];
static void unpremul_row(uint32_t *dst, const uint32_t *src, int n)
{
	if (!s_inv[1])
		for (int a = 1; a < 256; a++)
			s_inv[a] = (255u * 65536u + (unsigned)a / 2) / (unsigned)a;
	for (int i = 0; i < n; i++) {
		const uint32_t p = src[i], a = p >> 24;
		if (a == 255 || a == 0) {
			dst[i] = p;
			continue;
		}
		const uint32_t k = s_inv[a];
		uint32_t r = ((p & 255) * k + 32768) >> 16, g = (((p >> 8) & 255) * k + 32768) >> 16, b = (((p >> 16) & 255) * k + 32768) >> 16;
		r = r > 255 ? 255 : r;
		g = g > 255 ? 255 : g;
		b = b > 255 ? 255 : b;
		dst[i] = r | (g << 8) | (b << 16) | (a << 24);
	}
}

void ui_commit(UiCanvas *c)
{
	const int n = (c->cur + 1) % NBUF;
	ReiTex *t = c->tex[n];
	if (!t)
		return;
	// changes since texture n last got data = current area + areas the other textures got in between
	Rect u = c->dirty;
	for (int k = 0; k < NBUF; k++) {
		if (k == n)
			continue;
		const Rect *h = &c->hist[k];
		if (h->x1 <= h->x0)
			continue;
		if (u.x1 <= u.x0) { u = *h; continue; }
		if (h->x0 < u.x0) u.x0 = h->x0;
		if (h->y0 < u.y0) u.y0 = h->y0;
		if (h->x1 > u.x1) u.x1 = h->x1;
		if (h->y1 > u.y1) u.y1 = h->y1;
	}
	if (c->full[n]) {
		u.x0 = 0; u.y0 = 0; u.x1 = c->w; u.y1 = c->h;
		c->full[n] = 0;
	}
	if (rbx_video_premul()) // (the layers are drawn premultiplied: copied as they are)
		for (int y = u.y0; y < u.y1; y++)
			memcpy(t->data + (size_t)y * t->stride + u.x0, c->px + (size_t)y * c->w + u.x0, (size_t)(u.x1 - u.x0) * 4);
	else {
		// (each row made in cached memory, then one copy to the texture: word stores to texture memory are slow)
		static uint32_t row[2048];
		for (int y = u.y0; y < u.y1; y++) {
			uint32_t *dst = t->data + (size_t)y * t->stride + u.x0;
			for (int x = 0; x < u.x1 - u.x0; x += 2048) {
				const int w = u.x1 - u.x0 - x < 2048 ? u.x1 - u.x0 - x : 2048;
				unpremul_row(row, c->px + (size_t)y * c->w + u.x0 + x, w);
				memcpy(dst + x, row, (size_t)w * 4);
			}
		}
	}
	c->hist[n] = c->dirty;
	c->dirty.x0 = c->dirty.y0 = c->dirty.x1 = c->dirty.y1 = 0;
	c->cur = n;
	rbx_video_layer(c->slot, t, c->x, c->y, c->w, c->h);
}

void ui_commit_to(UiCanvas *c, struct ReiTex *t)
{
	if (!c || !t || t->w != c->w || t->h != c->h)
		return;
	static uint32_t row[2048];
	for (int y = 0; y < c->h; y++) {
		uint32_t *dst = t->data + (size_t)y * t->stride;
		const uint32_t *src = c->px + (size_t)y * c->w;
		if (rbx_video_premul())
			memcpy(dst, src, (size_t)c->w * 4);
		else
			for (int x = 0; x < c->w; x += 2048) {
				const int w = c->w - x < 2048 ? c->w - x : 2048;
				unpremul_row(row, src + x, w);
				memcpy(dst + x, row, (size_t)w * 4);
			}
	}
}

void ui_hide(UiCanvas *c)
{
	rbx_video_layer(c->slot, NULL, 0, 0, 0, 0);
}

// (x * y) / 255 rounded (0..255)
static inline unsigned mul255(unsigned x, unsigned y)
{
	const unsigned t = x * y + 128;
	return (t + (t >> 8)) >> 8;
}

// premultiplied color src over dst (premultiplied over)
static inline uint32_t over(uint32_t dst, uint32_t src)
{
	const unsigned ia = 255 - (src >> 24);
	if (ia == 255)
		return dst;
	if (!ia)
		return src;
	const uint32_t rb = ((dst & 0x00FF00FFu) * ia + 0x00800080u), ag = (((dst >> 8) & 0x00FF00FFu) * ia + 0x00800080u);
	const uint32_t rb2 = ((rb + ((rb >> 8) & 0x00FF00FFu)) >> 8) & 0x00FF00FFu;
	const uint32_t ag2 = ((ag + ((ag >> 8) & 0x00FF00FFu)) >> 8) & 0x00FF00FFu;
	return src + (rb2 | (ag2 << 8));
}

// non-premultiplied color col to premultiplied with coverage cov (0..255)
static inline uint32_t premul(uint32_t col, unsigned cov)
{
	const unsigned a = mul255(col >> 24, cov);
	return mul255(col & 255, a) | (mul255((col >> 8) & 255, a) << 8) | (mul255((col >> 16) & 255, a) << 16) | (a << 24);
}

static inline void blend(uint32_t *d, uint32_t col, unsigned cov)
{
	*d = over(*d, premul(col, cov));
}

void ui_rect(UiCanvas *c, int x, int y, int w, int h, uint32_t col)
{
	int x0 = x < c->cx0 ? c->cx0 : x, y0 = y < c->cy0 ? c->cy0 : y, x1 = x + w > c->cx1 ? c->cx1 : x + w, y1 = y + h > c->cy1 ? c->cy1 : y + h;
	if (x1 <= x0 || y1 <= y0)
		return;
	dirty_add(c, x0, y0, x1, y1);
	const uint32_t s = premul(col, 255);
	if ((s >> 24) == 0xFF) { // opaque: a plain fill (no reads)
		for (int yy = y0; yy < y1; yy++) {
			uint32_t *row = c->px + (size_t)yy * c->w;
			for (int xx = x0; xx < x1; xx++)
				row[xx] = s;
		}
		return;
	}
	for (int yy = y0; yy < y1; yy++) {
		uint32_t *row = c->px + (size_t)yy * c->w;
		uint32_t memo_in = row[x0] ^ 1, memo_out = 0;
		for (int xx = x0; xx < x1; xx++) {
			const uint32_t d = row[xx];
			if (d != memo_in) {
				memo_in = d;
				memo_out = over(d, s);
			}
			row[xx] = memo_out;
		}
	}
}

// thick line, coverage from distance to the segment (round caps)
void ui_line(UiCanvas *c, float x0, float y0, float x1, float y1, float width, uint32_t col)
{
	const float hw = width * 0.5f;
	int bx0 = (int)floorf((x0 < x1 ? x0 : x1) - hw - 1), bx1 = (int)ceilf((x0 > x1 ? x0 : x1) + hw + 1);
	int by0 = (int)floorf((y0 < y1 ? y0 : y1) - hw - 1), by1 = (int)ceilf((y0 > y1 ? y0 : y1) + hw + 1);
	if (bx0 < 0) bx0 = 0;
	if (by0 < c->cy0) by0 = c->cy0;
	if (bx1 > c->w) bx1 = c->w;
	if (by1 > c->cy1) by1 = c->cy1;
	dirty_add(c, bx0, by0, bx1, by1);
	const float dx = x1 - x0, dy = y1 - y0, len2 = dx * dx + dy * dy;
	for (int y = by0; y < by1; y++)
		for (int x = bx0; x < bx1; x++) {
			const float px = (float)x + 0.5f - x0, py = (float)y + 0.5f - y0;
			float t = len2 > 0 ? (px * dx + py * dy) / len2 : 0;
			t = t < 0 ? 0 : t > 1 ? 1 : t;
			const float ex = px - t * dx, ey = py - t * dy;
			const float d = sqrtf(ex * ex + ey * ey);
			float cov = hw + 0.5f - d;
			if (cov <= 0)
				continue;
			if (cov > 1)
				cov = 1;
			blend(&c->px[(size_t)y * c->w + x], col, (unsigned)(cov * 255.0f));
		}
}

void ui_circle(UiCanvas *c, float cx, float cy, float r, uint32_t col)
{
	int bx0 = (int)floorf(cx - r - 1), bx1 = (int)ceilf(cx + r + 1), by0 = (int)floorf(cy - r - 1), by1 = (int)ceilf(cy + r + 1);
	if (bx0 < 0) bx0 = 0;
	if (by0 < c->cy0) by0 = c->cy0;
	if (bx1 > c->w) bx1 = c->w;
	if (by1 > c->cy1) by1 = c->cy1;
	dirty_add(c, bx0, by0, bx1, by1);
	for (int y = by0; y < by1; y++)
		for (int x = bx0; x < bx1; x++) {
			const float px = (float)x + 0.5f - cx, py = (float)y + 0.5f - cy;
			float cov = r + 0.5f - sqrtf(px * px + py * py);
			if (cov <= 0)
				continue;
			if (cov > 1)
				cov = 1;
			blend(&c->px[(size_t)y * c->w + x], col, (unsigned)(cov * 255.0f));
		}
}

void ui_save_ppm(UiCanvas *c, const char *path, uint32_t bg)
{
	FILE *f = fopen(path, "wb");
	if (!f)
		return;
	fprintf(f, "P6\n%d %d\n255\n", c->w, c->h);
	uint8_t *row = (uint8_t *)malloc((size_t)c->w * 3);
	for (int y = 0; y < c->h; y++) {
		for (int x = 0; x < c->w; x++) {
			const uint32_t d = over(bg | 0xFF000000u, c->px[(size_t)y * c->w + x]);
			row[x * 3] = (uint8_t)d;
			row[x * 3 + 1] = (uint8_t)(d >> 8);
			row[x * 3 + 2] = (uint8_t)(d >> 16);
		}
		fwrite(row, 1, (size_t)c->w * 3, f);
	}
	free(row);
	fclose(f);
}

int ui_text_width(float scale, const char *s)
{
	s = ui_tr(s);
	float w = 0;
	while (*s) {
		const uint32_t ch = utf8_next(&s);
		if (ch >= 32 && ch < 128)
			w += s_glyph[ch - 32].adv * scale;
		else if (ch >= 128) {
			const DGlyph *d = dglyph(ch);
			if (d)
				w += d->g.adv * scale;
		}
	}
	return (int)(w + 0.5f);
}

int ui_text(UiCanvas *c, int x, int y, uint32_t col, float scale, const char *s)
{
	return ui_text_clip(c, x, y, col, scale, s, 0, c->w);
}

// scaled glyphs: made once per scale and quarter-pixel phase, by the same bilinear sampling as before. Filtering every
// pixel at each draw took 5 ms for one title line. The baseline stays exact (y offset baked in)
static float s_sc[SC_MAX];
static int s_nsc;
static SGlyph *s_sg[SC_MAX]; // 96 glyphs x SC_PH phases each

static const SGlyph *scaled_glyph_of(int si, const Glyph *g, SGlyph *sg, int ph)
{
	if (sg->px || sg->w < 0)
		return sg;
	const float scale = s_sc[si], inv = 1.0f / scale;
	const float ox = (float)ph / SC_PH + g->left * scale, oy = -g->top * scale;
	const int x0 = (int)floorf(ox), y0 = (int)floorf(oy), x1 = (int)ceilf(ox + g->w * scale), y1 = (int)ceilf(oy + g->h * scale);
	sg->w = x1 - x0;
	sg->h = y1 - y0;
	sg->dx = x0;
	sg->dy = y0;
	sg->px = sg->w > 0 && sg->h > 0 ? (uint8_t *)malloc((size_t)sg->w * sg->h) : NULL;
	if (!sg->px) {
		sg->w = -1;
		return sg;
	}
	for (int py = y0; py < y1; py++)
		for (int px = x0; px < x1; px++) {
			const float sx = ((float)px + 0.5f - ox) * inv - 0.5f, sy = ((float)py + 0.5f - oy) * inv - 0.5f;
			const int ix = (int)floorf(sx), iy = (int)floorf(sy);
			const float fx = sx - (float)ix, fy = sy - (float)iy;
			float v = 0;
			for (int q = 0; q < 4; q++) {
				const int xx = ix + (q & 1), yy = iy + (q >> 1);
				if (xx < 0 || yy < 0 || xx >= g->w || yy >= g->h)
					continue;
				v += ((q & 1) ? fx : 1 - fx) * ((q >> 1) ? fy : 1 - fy) * g->px[yy * g->w + xx];
			}
			const int a = (int)(v + 0.5f);
			sg->px[(py - y0) * sg->w + (px - x0)] = (uint8_t)(a > 255 ? 255 : a);
		}
	return sg;
}

// noipa: with LTO, GCC 15.2 took cx0 as always 0 here (the left clip became the canvas edge: scrolling help ran out
// of its window). Kept out of interprocedural guesses, the clip is read as passed
__attribute__((noipa)) static void cov_blit(UiCanvas *c, const uint8_t *cov, int gw, int gh, int x0, int y0, uint32_t col,
	int cx0, int cx1)
{
	const int bx0 = x0 < cx0 ? cx0 : x0, bx1 = x0 + gw > cx1 ? cx1 : x0 + gw;
	if (bx1 <= bx0)
		return;
	dirty_add(c, bx0, y0, bx1, y0 + gh);
	for (int py = 0; py < gh; py++) {
		const int yy = y0 + py;
		if (yy < c->cy0 || yy >= c->cy1)
			continue;
		uint32_t *row = c->px + (size_t)yy * c->w;
		const uint8_t *cr = cov + py * gw; // (indexed from the glyph's own start: a pointer before it let the compiler
		                                   // drop the left clip)
		for (int px = bx0; px < bx1; px++) {
			const int a = cr[px - x0];
			if (a)
				row[px] = over(row[px], premul(col, (uint8_t)a));
		}
	}
}

static int sc_recycle(float scale);
// the slot of scaled letters for a size (-1 for 1.0: the font's own bitmaps)
static int scale_slot(float scale)
{
	int si = -1;
	if (scale != 1.0f) {
		for (int i = 0; i < s_nsc && si < 0; i++)
			if (s_sc[i] == scale)
				si = i;
		if (si < 0 && s_nsc < SC_MAX) {
			s_sg[s_nsc] = (SGlyph *)calloc(96 * SC_PH, sizeof(SGlyph));
			if (s_sg[s_nsc]) {
				s_sc[s_nsc] = scale;
				si = s_nsc++;
			}
		}
		if (si < 0)   // (every slot taken: the oldest one emptied and given this size; its copies were another size's)
			si = sc_recycle(scale);
	}
	return si;
}

uint32_t ui_utf8_next(const char **ps) { return utf8_next(ps); }

void ui_glyph_warm(uint32_t cp, float scale)
{
	if (cp < 128)
		return;
	DGlyph *d = dglyph(cp);
	if (!d || !d->g.px || scale == 1.0f)
		return;
	const int si = scale_slot(scale);
	if (si < 0)
		return;
	if (!d->sc[si] && !(d->sc[si] = (SGlyph *)calloc(SC_PH, sizeof(SGlyph))))
		return;
	for (int ph = 0; ph < SC_PH; ph++)
		scaled_glyph_of(si, &d->g, &d->sc[si][ph], ph);
}

int ui_text_clip(UiCanvas *c, int x, int y, uint32_t col, float scale, const char *s, int cx0, int cx1)
{
	if (cx0 < 0) cx0 = 0;
	if (cx1 > c->w) cx1 = c->w;
	// every letter sits on one exact baseline; scale 1 is the font's own bitmap
	const int si = scale_slot(scale);
	s = ui_tr(s);
	float pen = (float)x;
	while (*s) {
		const uint32_t ch = utf8_next(&s);
		if (ch < 32)
			continue;
		const Glyph *g;
		SGlyph *scs = NULL;   // (the letter's scaled copies at scale si: SC_PH of them)
		if (ch < 128) {
			g = &s_glyph[ch - 32];
			if (si >= 0 && s_sg[si])
				scs = &s_sg[si][(ch - 32) * SC_PH];
		} else {
			DGlyph *d = dglyph(ch);
			if (!d)
				continue;
			g = &d->g;
			if (si >= 0 && scale != 1.0f) {
				if (!d->sc[si])
					d->sc[si] = (SGlyph *)calloc(SC_PH, sizeof(SGlyph));
				scs = d->sc[si];
			}
		}
		if (g->px) {
			if (scale == 1.0f)
				cov_blit(c, g->px, g->w, g->h, (int)floorf(pen + g->left + 0.5f), y - g->top, col, cx0, cx1);
			else {
				int ip = (int)floorf(pen), ph = (int)((pen - (float)ip) * SC_PH + 0.5f);
				if (ph >= SC_PH) {
					ph = 0;
					ip++;
				}
				const SGlyph *sg = scs ? scaled_glyph_of(si, g, &scs[ph], ph) : NULL;
				if (sg && sg->px)
					cov_blit(c, sg->px, sg->w, sg->h, ip + sg->dx, y + sg->dy, col, cx0, cx1);
			}
		}
		pen += g->adv * scale;
	}
	return (int)(pen - x + 0.5f);
}

// rows of opaque colours (rows[y] for canvas row y, not premultiplied: alpha 0xFF) over a rectangle
void ui_fill_rows(UiCanvas *c, const uint32_t *rows, int x, int y, int w, int h)
{
	if (x < 0) { w += x; x = 0; }
	if (y < 0) { h += y; y = 0; }
	if (x + w > c->w) w = c->w - x;
	if (y + h > c->h) h = c->h - y;
	if (w <= 0 || h <= 0)
		return;
	for (int yy = y; yy < y + h; yy++) {
		uint32_t *row = c->px + (size_t)yy * c->w + x;
		const uint32_t v = rows[yy];
		for (int xx = 0; xx < w; xx++)
			row[xx] = v;
	}
	dirty_add(c, x, y, x + w, y + h);
}

// ---- the UI theme's font ----
static int sc_recycle(float scale)   // (a slot of scaled letters made free for another size, oldest first)
{
	static int next;
	const int si = next++ % SC_MAX;
	RBX_LOG("ui: letter size %.3f takes the slot of %.3f", scale, s_sc[si]);
	for (int k = 0; s_sg[si] && k < 96 * SC_PH; k++) {
		free(s_sg[si][k].px);
		memset(&s_sg[si][k], 0, sizeof(s_sg[si][k]));
	}
	for (int h = 0; s_dg && h < DG_N; h++) {
		DGlyph *d = &s_dg[h];
		if (!d->cp || !d->sc[si])
			continue;
		for (int q = 0; q < SC_PH; q++)
			free(d->sc[si][q].px);
		free(d->sc[si]);
		d->sc[si] = NULL;
	}
	s_sc[si] = scale;
	return s_sg[si] ? si : 0;
}
static void glyph_cache_drop(void)   // (every letter made again: from the theme's font or the system's)
{
	for (int i = 0; i < s_nsc; i++) {
		for (int k = 0; s_sg[i] && k < 96 * SC_PH; k++)
			free(s_sg[i][k].px);
		free(s_sg[i]);
		s_sg[i] = NULL;
	}
	s_nsc = 0;
	for (int h = 0; s_dg && h < DG_N; h++) {
		DGlyph *d = &s_dg[h];
		if (!d->cp)
			continue;
		free(d->g.px);
		for (int k = 0; k < SC_MAX; k++)
			if (d->sc[k]) {
				for (int q = 0; q < SC_PH; q++)
					free(d->sc[k][q].px);
				free(d->sc[k]);
			}
		memset(d, 0, sizeof(*d));
	}
	for (int ch = 32; ch < 128; ch++) {
		Glyph *g = &s_glyph[ch - 32];
		free(g->px);
		memset(g, 0, sizeof(*g));
		if (s_tt_on && glyph_tt((uint32_t)ch, g))
			continue;
		glyph_from(s_font, (uint32_t)ch, g);
	}
}
void ui_font_han_cn(int on)
{
	if (!on == !s_han_cn)
		return;
	s_han_cn = on;
	if (s_lib)
		glyph_cache_drop();
}
int ui_font_set(const char *path, float scale, int dy)
{
	static char cur[200] = "";
	static float cur_sc;
	static int cur_dy;
	if (!strcmp(path ? path : "", cur) && scale == cur_sc && dy == cur_dy)
		return 0;
	snprintf(cur, sizeof(cur), "%s", path ? path : "");
	cur_sc = scale;
	cur_dy = dy;
	s_tt_on = 0;
	free(s_ttbuf);
	s_ttbuf = NULL;
	FILE *f = path && path[0] ? fopen(path, "rb") : NULL;
	if (f) {
		fseek(f, 0, SEEK_END);
		const long n = ftell(f);
		fseek(f, 0, SEEK_SET);
		s_ttbuf = n > 0 && n < 32 * 1024 * 1024 ? (unsigned char *)malloc((size_t)n) : NULL;
		if (s_ttbuf && fread(s_ttbuf, 1, (size_t)n, f) == (size_t)n &&
			stbtt_InitFont(&s_tt, s_ttbuf, stbtt_GetFontOffsetForIndex(s_ttbuf, 0))) {
			int x0, y0, x1, y1;
			const int cap = stbtt_GetCodepointBox(&s_tt, 'H', &x0, &y0, &x1, &y1) && y1 > 0 ? y1 : 0;
			s_ttsc = cap ? (float)s_sys_cap / (float)cap : stbtt_ScaleForPixelHeight(&s_tt, 20.0f);
			s_ttsc *= scale > 0.2f && scale < 4.0f ? scale : 1.0f;
			s_tt_dy = dy;
			s_tt_on = 1;
		} else {
			RBX_LOG("ui: font %s not read", path);
			free(s_ttbuf);
			s_ttbuf = NULL;
		}
		fclose(f);
	}
	glyph_cache_drop();
	RBX_LOG("ui: font %s", s_tt_on ? path : "(the system's)");
	return 1;
}
