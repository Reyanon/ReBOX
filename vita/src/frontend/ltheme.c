// Layout themes: theme.json read into rbx_ltheme (ltheme.h, THEMES.md). GPL-2.0-or-later.
#include "frontend/ltheme.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#ifdef __vita__
#include <psp2/io/dirent.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include "frontend/settings.h"
#include "platform/log.h"
#define LT_LOG RBX_LOG
#else
#include <dirent.h>
#include <sys/stat.h>
#define LT_LOG(...) (fprintf(stderr, __VA_ARGS__), fputc('\n', stderr))
#define RBX_THEME_COUNT 7
#endif

// ---- a small JSON reader: the text parsed into nodes (strings closed and unescaped in place) ----
enum { J_NULL, J_BOOL, J_NUM, J_STR, J_ARR, J_OBJ };
typedef struct { int type; const char *key; const char *str; double num; int first, next; } jnode;
#define J_MAX 2048
static jnode s_j[J_MAX];
static int s_nj;

static char *skip_ws(char *p)
{
	for (;;) {
		while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
			p++;
		if (p[0] == '/' && p[1] == '/') {   // (comments allowed: a theme file is written by hand)
			while (*p && *p != '\n')
				p++;
		} else if (p[0] == '/' && p[1] == '*') {
			p += 2;
			while (*p && !(p[0] == '*' && p[1] == '/'))
				p++;
			if (*p)
				p += 2;
		} else
			return p;
	}
}

static void put_utf8(char **w, unsigned c)
{
	char *o = *w;
	if (c < 0x80) *o++ = (char)c;
	else if (c < 0x800) { *o++ = (char)(0xC0 | c >> 6); *o++ = (char)(0x80 | (c & 63)); }
	else { *o++ = (char)(0xE0 | c >> 12); *o++ = (char)(0x80 | (c >> 6 & 63)); *o++ = (char)(0x80 | (c & 63)); }
	*w = o;
}

// p after the opening quote; the string closed in place; NULL on an error
static char *j_string(char *p, const char **out)
{
	char *w = p;
	*out = p;
	while (*p && *p != '"') {
		if (*p == '\\' && p[1]) {
			p++;
			switch (*p) {
			case 'n': *w++ = '\n'; p++; break;
			case 't': *w++ = '\t'; p++; break;
			case 'r': p++; break;
			case 'u': {
				unsigned c = 0;
				int k;
				for (k = 1; k <= 4 && isxdigit((unsigned char)p[k]); k++)
					c = c * 16 + (unsigned)(isdigit((unsigned char)p[k]) ? p[k] - '0' : (tolower((unsigned char)p[k]) - 'a' + 10));
				put_utf8(&w, c);
				p += k;
				break;
			}
			default: *w++ = *p++; break;
			}
		} else
			*w++ = *p++;
	}
	if (*p != '"')
		return NULL;
	*w = 0;
	return p + 1;
}

static char *j_value(char *p, int *idx, int depth);
static int j_new(int type)
{
	if (s_nj >= J_MAX)
		return -1;
	jnode *n = &s_j[s_nj];
	memset(n, 0, sizeof(*n));
	n->type = type;
	n->first = n->next = -1;
	return s_nj++;
}
static char *j_value(char *p, int *idx, int depth)
{
	p = skip_ws(p);
	*idx = -1;
	if (depth > 16)
		return NULL;
	if (*p == '{' || *p == '[') {
		const int obj = *p == '{';
		const int me = j_new(obj ? J_OBJ : J_ARR);
		if (me < 0)
			return NULL;
		p = skip_ws(p + 1);
		int last = -1;
		while (*p && *p != (obj ? '}' : ']')) {
			const char *key = NULL;
			if (obj) {
				if (*p != '"' || !(p = j_string(p + 1, &key)))
					return NULL;
				p = skip_ws(p);
				if (*p != ':')
					return NULL;
				p++;
			}
			int child;
			if (!(p = j_value(p, &child, depth + 1)) || child < 0)
				return NULL;
			s_j[child].key = key;
			if (last < 0)
				s_j[me].first = child;
			else
				s_j[last].next = child;
			last = child;
			p = skip_ws(p);
			if (*p == ',')
				p = skip_ws(p + 1);
		}
		if (!*p)
			return NULL;
		*idx = me;
		return p + 1;
	}
	if (*p == '"') {
		const int me = j_new(J_STR);
		if (me < 0 || !(p = j_string(p + 1, &s_j[me].str)))
			return NULL;
		*idx = me;
		return p;
	}
	if (!strncmp(p, "true", 4) || !strncmp(p, "false", 5)) {
		const int me = j_new(J_BOOL);
		if (me < 0)
			return NULL;
		s_j[me].num = *p == 't';
		*idx = me;
		return p + (*p == 't' ? 4 : 5);
	}
	if (!strncmp(p, "null", 4)) {
		*idx = j_new(J_NULL);
		return *idx < 0 ? NULL : p + 4;
	}
	char *e;
	const double v = strtod(p, &e);
	if (e == p)
		return NULL;
	const int me = j_new(J_NUM);
	if (me < 0)
		return NULL;
	s_j[me].num = v;
	*idx = me;
	return e;
}

static int j_get(int obj, const char *key)
{
	if (obj < 0 || s_j[obj].type != J_OBJ)
		return -1;
	for (int c = s_j[obj].first; c >= 0; c = s_j[c].next)
		if (s_j[c].key && !strcmp(s_j[c].key, key))
			return c;
	return -1;
}
static const char *j_str(int obj, const char *key)
{
	const int n = j_get(obj, key);
	return n >= 0 && s_j[n].type == J_STR ? s_j[n].str : NULL;
}
static int j_int(int obj, const char *key, int def, int lo, int hi)
{
	const int n = j_get(obj, key);
	if (n < 0 || (s_j[n].type != J_NUM && s_j[n].type != J_BOOL))
		return def;
	const double v = s_j[n].num;
	return v < lo ? lo : v > hi ? hi : (int)(v + (v < 0 ? -0.5 : 0.5));
}
static float j_float(int obj, const char *key, float def, float lo, float hi)
{
	const int n = j_get(obj, key);
	if (n < 0 || s_j[n].type != J_NUM)
		return def;
	const float v = (float)s_j[n].num;
	return v < lo ? lo : v > hi ? hi : v;
}
static int j_bool(int obj, const char *key, int def)
{
	const int n = j_get(obj, key);
	return n >= 0 && (s_j[n].type == J_BOOL || s_j[n].type == J_NUM) ? s_j[n].num != 0 : def;
}

// ---- values ----
static int hexv(const char *s, int n)
{
	int v = 0;
	for (int i = 0; i < n; i++) {
		const int c = tolower((unsigned char)s[i]);
		if (!isxdigit(c))
			return -1;
		v = v * 16 + (isdigit(c) ? c - '0' : c - 'a' + 10);
	}
	return v;
}
// "#RRGGBB" / "#RRGGBBAA" -> rgb (and alpha); 0 when it is not one
static int parse_hex(const char *s, uint8_t rgb[3], int *alpha)
{
	if (!s || s[0] != '#')
		return 0;
	const size_t l = strlen(s + 1);
	if (l != 6 && l != 8)
		return 0;
	for (int k = 0; k < 3; k++) {
		const int v = hexv(s + 1 + 2 * k, 2);
		if (v < 0)
			return 0;
		rgb[k] = (uint8_t)v;
	}
	*alpha = l == 8 ? hexv(s + 7, 2) : 255;
	return *alpha >= 0;
}
static rbx_lt_color color_of(const char *s, int def_kind)
{
	rbx_lt_color c = { def_kind, 0 };
	static const char *const names[] = { "", "text", "item", "dim", "accent", "edge", "panel" };
	if (!s)
		return c;
	for (int k = 1; k < (int)(sizeof(names) / sizeof(names[0])); k++)
		if (!strcasecmp(s, names[k])) {
			c.kind = k;
			return c;
		}
	uint8_t rgb[3];
	int a;
	if (parse_hex(s, rgb, &a)) {
		c.kind = RBX_LT_C_RGBA;
		c.rgba = (uint32_t)rgb[0] | (uint32_t)rgb[1] << 8 | (uint32_t)rgb[2] << 16 | (uint32_t)a << 24;
	} else
		LT_LOG("theme: colour \"%s\"?", s);
	return c;
}
static int media_of(const char *s)
{
	static const char *const names[RBX_MEDIA_COUNT] = { "marquee", "snap", "video", "boxart" };
	for (int k = 0; s && k < RBX_MEDIA_COUNT; k++)
		if (!strcasecmp(s, names[k]))
			return k;
	LT_LOG("theme: media \"%s\"?", s ? s : "");
	return -1;
}
static int media_list(int arr, int *out)
{
	int n = 0;
	if (arr >= 0 && s_j[arr].type == J_STR) {   // (one name as a string)
		const int m = media_of(s_j[arr].str);
		if (m >= 0)
			out[n++] = m;
		return n;
	}
	for (int c = arr >= 0 && s_j[arr].type == J_ARR ? s_j[arr].first : -1; c >= 0 && n < RBX_LT_MEDIA; c = s_j[c].next) {
		const int m = s_j[c].type == J_STR ? media_of(s_j[c].str) : -1;
		int dup = 0;
		for (int i = 0; i < n; i++)
			dup |= out[i] == m;
		if (m >= 0 && !dup)
			out[n++] = m;
	}
	return n;
}
static int pick(const char *s, const char *const *names, int n, int def)
{
	for (int k = 0; s && k < n; k++)
		if (!strcasecmp(s, names[k]))
			return k;
	if (s)
		LT_LOG("theme: \"%s\"?", s);
	return def;
}

static const char *const k_palette[RBX_THEME_COUNT] = { "Red", "Blue", "Green", "Purple", "Orange", "Graphite", "Pink" };

void rbx_lt_defaults(rbx_ltheme *t)
{
	memset(t, 0, sizeof(*t));
	snprintf(t->id, sizeof(t->id), "default");
	snprintf(t->name, sizeof(t->name), "Default");
	t->palette = -1;
	t->background = RBX_LT_BG_NEON;
	t->systems = 1;
	t->tabs = 1;
	t->row_h = 44;
	t->row_scale = 1.0f;
	t->focus = RBX_LT_FOCUS_GROW;
	t->pv_delay = 600;
	t->pv_media[0] = RBX_MEDIA_VIDEO;
	t->pv_media[1] = RBX_MEDIA_SNAP;
	t->pv_nmedia = 2;
	t->in_size = 0.36f;
	t->in_wide = 0.8f;
	t->pv_border = 1;
}
void rbx_lt_free(rbx_ltheme *t)
{
	for (int i = 0; i < t->nimage; i++) {
		free(t->image[i].png);
		t->image[i].png = NULL;
	}
}

// base64 (a data URL's text after the comma, or bare) into bytes (malloc'd); NULL when it is not base64
static unsigned char *b64_decode(const char *s, int *len)
{
	const char *c = strstr(s, "base64,");
	if (c)
		s = c + 7;
	const size_t n = strlen(s);
	unsigned char *o = (unsigned char *)malloc(n / 4 * 3 + 4);
	if (!o)
		return NULL;
	unsigned v = 0;
	int bits = 0, k = 0;
	for (const char *p = s; *p && *p != '='; p++) {
		const int ch = (unsigned char)*p;
		const int d = ch >= 'A' && ch <= 'Z' ? ch - 'A' : ch >= 'a' && ch <= 'z' ? ch - 'a' + 26 : ch >= '0' && ch <= '9'
			? ch - '0' + 52 : ch == '+' || ch == '-' ? 62 : ch == '/' || ch == '_' ? 63 : -1;
		if (d < 0) {
			if (ch == ' ' || ch == '\r' || ch == '\n' || ch == '\t')
				continue;
			free(o);
			return NULL;
		}
		v = v << 6 | (unsigned)d;
		bits += 6;
		if (bits >= 8) {
			bits -= 8;
			o[k++] = (unsigned char)(v >> bits);
		}
	}
	*len = k;
	return o;
}

#define SCR_W 960
#define SCR_H 544
static void read_rect(int o, int *x, int *y, int *w, int *h, int dw, int dh)
{
	*x = j_int(o, "x", 0, 0, SCR_W - 8);
	*y = j_int(o, "y", 0, 0, SCR_H - 8);
	*w = j_int(o, "width", dw, 0, SCR_W - *x);
	*h = j_int(o, "height", dh, 0, SCR_H - *y);
}

int rbx_lt_parse(rbx_ltheme *t, char *json, int pictures)
{
	char id[32];
	snprintf(id, sizeof(id), "%s", t->id);
	rbx_lt_defaults(t);
	snprintf(t->id, sizeof(t->id), "%s", id[0] ? id : "default");
	s_nj = 0;
	int root = -1;
	char *end = json ? j_value(json, &root, 0) : NULL;
	if (!end || root < 0 || s_j[root].type != J_OBJ) {
		LT_LOG("theme %s: not a JSON object (near byte %d)", t->id, end ? (int)(end - json) : -1);
		return -1;
	}
	const char *s;
	if ((s = j_str(root, "name")) != NULL)
		snprintf(t->name, sizeof(t->name), "%s", s);
	else
		snprintf(t->name, sizeof(t->name), "%s", t->id);
	if ((s = j_str(root, "author")) != NULL)
		snprintf(t->author, sizeof(t->author), "%s", s);
	{	// the colours: a built-in palette by name, or seven colours of its own (those not given from Graphite)
		const int p = j_get(root, "palette");
		if (p >= 0 && s_j[p].type == J_STR)
			t->palette = pick(s_j[p].str, k_palette, RBX_THEME_COUNT, -1);
		else if (p >= 0 && s_j[p].type == J_OBJ) {
			static const char *const keys[7] = { "top", "bottom", "panel", "accent", "dim", "item", "edge" };
			static const uint8_t graphite[7][3] = { { 24, 24, 28 }, { 70, 72, 82 }, { 0x26, 0x28, 0x2E }, { 0xE0, 0xE6, 0xF0 },
				{ 0xA8, 0xAC, 0xB4 }, { 0xE2, 0xE4, 0xE8 }, { 0x90, 0x94, 0xA0 } };
			memcpy(t->pal, graphite, sizeof(t->pal));
			for (int k = 0; k < 7; k++) {
				int a;
				const char *v = j_str(p, keys[k]);
				if (v && !parse_hex(v, t->pal[k], &a))
					LT_LOG("theme %s: palette %s \"%s\"?", t->id, keys[k], v);
			}
			t->palette = RBX_THEME_COUNT;
		}
	}
	{
		static const char *const bg[2] = { "neon", "gradient" };
		t->background = pick(j_str(root, "background"), bg, 2, RBX_LT_BG_NEON);
	}
	t->systems = j_bool(root, "systems", 1);
	t->tabs = j_bool(root, "tabs", 1);
	const int l = j_get(root, "list");
	if (l >= 0) {
		static const char *const foc[3] = { "grow", "two-line", "bar" };
		t->list_x = j_int(l, "x", 0, 0, SCR_W - 200);
		t->list_w = j_int(l, "width", 0, 0, SCR_W - 16 - t->list_x);
		if (t->list_w && t->list_w < 200)
			t->list_w = 200;
		t->row_h = j_int(l, "row_height", 44, 36, 72);
		t->row_scale = j_float(l, "text_scale", 1.0f, 0.7f, 1.6f);
		t->focus = pick(j_str(l, "focus"), foc, 3, RBX_LT_FOCUS_GROW);
		t->list_h = j_int(l, "height", 0, 0, SCR_H);
		if (t->list_h) {   // (a band of its own, at least two rows high)
			t->list_y = j_int(l, "y", 96, 0, SCR_H - 100);
			if (t->list_h < 100)
				t->list_h = 100;
			if (t->list_y + t->list_h > SCR_H)
				t->list_h = SCR_H - t->list_y;
		}
	}
	const int im = j_get(root, "images");
	for (int c = im >= 0 && s_j[im].type == J_ARR ? s_j[im].first : -1; c >= 0 && t->nimage < RBX_LT_IMAGES; c = s_j[c].next) {
		if (s_j[c].type != J_OBJ)
			continue;
		const char *p = j_str(c, "path"), *d = j_str(c, "data");
		rbx_lt_image *g = &t->image[t->nimage];
		memset(g, 0, sizeof(*g));
		read_rect(c, &g->x, &g->y, &g->w, &g->h, SCR_W, SCR_H);
		if (g->w <= 0 || g->h <= 0)
			continue;
		if (d && d[0]) {   // (the PNG in the file: the theme editor's)
			if (pictures && (g->png = b64_decode(d, &g->png_len)) == NULL)
				LT_LOG("theme %s: picture %d: not base64", t->id, t->nimage);
			if (pictures && !g->png)
				continue;
			snprintf(g->path, sizeof(g->path), "(data)");
		} else if (p && p[0] && !strstr(p, "..") && !strchr(p, ':'))   // (a file in the theme's folder)
			snprintf(g->path, sizeof(g->path), "%s", p);
		else
			continue;
		t->nimage++;
	}
	if ((s = j_str(root, "music")) != NULL && s[0] && !strstr(s, "..") && !strchr(s, ':'))
		snprintf(t->music, sizeof(t->music), "%s", s);
	t->music_volume = j_int(root, "music_volume", 70, 0, 100);
	const int pv = j_get(root, "preview");
	if (pv >= 0 && s_j[pv].type == J_OBJ) {
		t->panel = 1;
		read_rect(pv, &t->pv_x, &t->pv_y, &t->pv_w, &t->pv_h, 400, 300);
		if (t->pv_w < 32 || t->pv_h < 24)
			t->panel = 0;
		t->pv_delay = j_int(pv, "delay_ms", 600, 300, 5000);   // (a video opened for every row passed broke the decoder)
		static const char *const fit[2] = { "contain", "cover" };
		t->pv_cover = pick(j_str(pv, "fit"), fit, 2, 0);
		t->pv_border = j_bool(pv, "border", 1);
		const int m = j_get(pv, "media");
		if (m >= 0) {
			const int n = media_list(m, t->pv_media);
			t->pv_nmedia = n ? n : t->pv_nmedia;
		}
		const int in = j_get(pv, "inset");
		if (in >= 0 && s_j[in].type == J_OBJ) {
			static const char *const anc[4] = { "bottom-right", "bottom-left", "top-right", "top-left" };
			t->in_nmedia = media_list(j_get(in, "media"), t->in_media);
			t->in_size = j_float(in, "size", 0.36f, 0.1f, 0.8f);
			t->in_wide = j_float(in, "wide_size", 0.8f, 0.1f, 1.0f);
			t->in_anchor = pick(j_str(in, "anchor"), anc, 4, 0);
			const int off = j_get(in, "offset");
			if (off >= 0 && s_j[off].type == J_ARR && s_j[off].first >= 0) {
				const int a = s_j[off].first, b = s_j[a].next;
				t->in_dx = s_j[a].type == J_NUM ? (int)s_j[a].num : 0;
				t->in_dy = b >= 0 && s_j[b].type == J_NUM ? (int)s_j[b].num : 0;
			}
		}
	}
	const int gb = j_get(root, "group_bar");
	if (gb >= 0 && s_j[gb].type == J_OBJ) {
		read_rect(gb, &t->gb_x, &t->gb_y, &t->gb_w, &t->gb_h, 300, 36);
		if (t->gb_w < 60 || t->gb_h < 20)
			t->gb_h = 0;
	}
	const int bx = j_get(root, "boxes");
	for (int c = bx >= 0 && s_j[bx].type == J_ARR ? s_j[bx].first : -1; c >= 0 && t->nbox < RBX_LT_BOXES; c = s_j[c].next) {
		if (s_j[c].type != J_OBJ)
			continue;
		rbx_lt_box *b = &t->box[t->nbox];
		read_rect(c, &b->x, &b->y, &b->w, &b->h, 100, 100);
		if (b->w <= 0 || b->h <= 0)
			continue;
		b->radius = j_int(c, "radius", 0, 0, 40);
		b->fill = color_of(j_str(c, "color"), RBX_LT_C_PANEL);
		b->border_w = j_int(c, "border_width", j_str(c, "border") ? 2 : 0, 0, 8);
		b->border = color_of(j_str(c, "border"), RBX_LT_C_EDGE);
		t->nbox++;
	}
	const int tx = j_get(root, "texts");
	for (int c = tx >= 0 && s_j[tx].type == J_ARR ? s_j[tx].first : -1; c >= 0 && t->ntext < RBX_LT_TEXTS; c = s_j[c].next) {
		if (s_j[c].type != J_OBJ)
			continue;
		static const char *const binds[] = { "title", "year", "publisher", "board", "genre", "rom", "set", "description",
			"meta", "text" };
		static const char *const al[3] = { "left", "center", "right" };
		rbx_lt_text *e = &t->text[t->ntext];
		const char *lit = j_str(c, "text");
		e->bind = pick(j_str(c, "bind"), binds, (int)(sizeof(binds) / sizeof(binds[0])), lit ? RBX_LT_B_TEXT : RBX_LT_B_TITLE);
		if (lit)
			snprintf(e->text, sizeof(e->text), "%s", lit);
		read_rect(c, &e->x, &e->y, &e->w, &e->h, 300, 0);
		if (e->w < 16)
			continue;
		e->scale = j_float(c, "scale", 1.0f, 0.5f, 3.0f);
		e->color = color_of(j_str(c, "color"), e->bind == RBX_LT_B_TITLE || e->bind == RBX_LT_B_DESC ? RBX_LT_C_TEXT : RBX_LT_C_DIM);
		e->align = pick(j_str(c, "align"), al, 3, RBX_LT_LEFT);
		e->lines = j_int(c, "lines", e->bind == RBX_LT_B_DESC ? 30 : 1, 1, 60);
		e->upper = j_bool(c, "uppercase", 0);
		e->follow = t->ntext > 0 && j_bool(c, "follow", 0);
		if (e->follow)   // (y is the gap under the text before: small, may be 0)
			e->y = j_int(c, "y", 4, 0, 200);
		t->ntext++;
	}
	return 0;
}

// ---- the themes on the memory card ----
#ifdef __vita__
#define USER_DIR RBX_DATA_DIR "themes/"
#define APP_DIR "app0:themes/"
static char s_ids[RBX_LT_MAX][32], s_names[RBX_LT_MAX][48];
static int s_n;
static rbx_ltheme s_cur;
static int s_cur_ok, s_gen;

static char *read_file(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (!f)
		return NULL;
	fseek(f, 0, SEEK_END);
	const long n = ftell(f);
	fseek(f, 0, SEEK_SET);
	char *b = n >= 0 && n < 16 * 1024 * 1024 ? (char *)malloc((size_t)n + 1) : NULL;
	if (b && fread(b, 1, (size_t)n, f) == (size_t)n)
		b[n] = 0;
	else {
		free(b);
		b = NULL;
	}
	fclose(f);
	return b;
}
// the theme's file (the user's folder first); its folder in dir (may be NULL)
static int theme_path(const char *id, char *out, int size)
{
	SceIoStat st;
	snprintf(out, (size_t)size, USER_DIR "%s/theme.json", id);
	if (sceIoGetstat(out, &st) >= 0)
		return 1;
	snprintf(out, (size_t)size, USER_DIR "%s.json", id);   // (a file alone: the theme editor's, pictures in it)
	if (sceIoGetstat(out, &st) >= 0)
		return 1;
	snprintf(out, (size_t)size, APP_DIR "%s/theme.json", id);
	return sceIoGetstat(out, &st) >= 0;
}
static void theme_dir(const char *path, char *dir, int size)
{
	snprintf(dir, (size_t)size, "%s", path);
	char *e = strrchr(dir, '/');
	if (e)
		e[1] = 0;
}
static void add_dir(const char *dir)
{
	const SceUID d = sceIoDopen(dir);
	if (d < 0)
		return;
	SceIoDirent e;
	while (s_n < RBX_LT_MAX && sceIoDread(d, &e) > 0) {
		char name[64];
		snprintf(name, sizeof(name), "%s", e.d_name);
		const size_t nl = strlen(name);
		if (!SCE_S_ISDIR(e.d_stat.st_mode)) {   // (<id>.json)
			if (nl < 6 || strcasecmp(name + nl - 5, ".json"))
				continue;
			name[nl - 5] = 0;
		}
		if (name[0] == '.' || !name[0] || strlen(name) >= sizeof(s_ids[0]))
			continue;
		int dup = 0;
		for (int i = 0; i < s_n; i++)
			dup |= !strcasecmp(s_ids[i], name);
		char path[160];
		if (dup || !theme_path(name, path, sizeof(path)))
			continue;
		snprintf(s_ids[s_n], sizeof(s_ids[0]), "%s", name);
		s_names[s_n][0] = 0;
		char *j = read_file(path);
		if (j) {   // (its name: the file read once more when it is chosen)
			rbx_ltheme t;
			snprintf(t.id, sizeof(t.id), "%s", name);
			rbx_lt_parse(&t, j, 0);
			snprintf(s_names[s_n], sizeof(s_names[0]), "%s", t.name);
			free(j);
		}
		if (!s_names[s_n][0])
			snprintf(s_names[s_n], sizeof(s_names[0]), "%s", name);
		s_n++;
	}
	sceIoDclose(d);
}
int rbx_lt_list(void)
{
	s_n = 0;
	snprintf(s_ids[0], sizeof(s_ids[0]), "default");
	snprintf(s_names[0], sizeof(s_names[0]), "Default");
	s_n = 1;
	add_dir(USER_DIR);
	add_dir(APP_DIR);
	return s_n;
}
const char *rbx_lt_id(int i) { return i >= 0 && i < s_n ? s_ids[i] : "default"; }
const char *rbx_lt_name(int i) { return i >= 0 && i < s_n ? s_names[i] : "Default"; }

const rbx_ltheme *rbx_lt(void)
{
	const char *want = g_settings.layout[0] ? g_settings.layout : "default";
	if (!s_cur_ok || strcasecmp(s_cur.id, want)) {
		char path[160];
		char *j = theme_path(want, path, sizeof(path)) ? read_file(path) : NULL;
		rbx_lt_free(&s_cur);
		snprintf(s_cur.id, sizeof(s_cur.id), "%s", want);
		if (!j || rbx_lt_parse(&s_cur, j, 1) < 0) {
			if (strcasecmp(want, "default"))
				LT_LOG("theme %s: not found or not readable, the default layout", want);
			rbx_lt_defaults(&s_cur);
			snprintf(s_cur.id, sizeof(s_cur.id), "%s", want);   // (not looked for again each frame)
		} else {
			theme_dir(path, s_cur.dir, sizeof(s_cur.dir));
			LT_LOG("theme %s (%s) in %s: %d texts, %d boxes, %d images, panel %d, systems %d, music \"%s\"", s_cur.id, s_cur.name,
				s_cur.dir, s_cur.ntext, s_cur.nbox, s_cur.nimage, s_cur.panel, s_cur.systems, s_cur.music);
		}
		free(j);
		s_cur_ok = 1;
		s_gen++;
	}
	return &s_cur;
}
int rbx_lt_gen(void) { rbx_lt(); return s_gen; }

// the shipped themes' files copied to the user's folder when missing (examples to edit; a user's copy is never written)
static void copy_file(const char *from, const char *to)
{
	SceIoStat st;
	if (sceIoGetstat(to, &st) >= 0)
		return;
	FILE *f = fopen(from, "rb");
	if (!f)
		return;
	FILE *o = fopen(to, "wb");
	if (o) {
		char buf[4096];
		size_t n;
		while ((n = fread(buf, 1, sizeof(buf), f)) > 0)
			fwrite(buf, 1, n, o);
		fclose(o);
	}
	fclose(f);
}
void rbx_lt_install(void)
{
	sceIoMkdir(USER_DIR, 0777);
	const SceUID d = sceIoDopen(APP_DIR);
	if (d < 0)
		return;
	SceIoDirent e;
	while (sceIoDread(d, &e) > 0) {
		if (!SCE_S_ISDIR(e.d_stat.st_mode) || e.d_name[0] == '.')
			continue;
		char a[160], b[160];
		snprintf(b, sizeof(b), USER_DIR "%s", e.d_name);
		sceIoMkdir(b, 0777);
		const SceUID f = (snprintf(a, sizeof(a), APP_DIR "%s", e.d_name), sceIoDopen(a));
		if (f < 0)
			continue;
		SceIoDirent fe;
		while (sceIoDread(f, &fe) > 0) {
			if (SCE_S_ISDIR(fe.d_stat.st_mode))
				continue;
			char from[200], to[200];
			snprintf(from, sizeof(from), "%s/%s", a, fe.d_name);
			snprintf(to, sizeof(to), "%s/%s", b, fe.d_name);
			copy_file(from, to);
		}
		sceIoDclose(f);
	}
	sceIoDclose(d);
}
#endif
