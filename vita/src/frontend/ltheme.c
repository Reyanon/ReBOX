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
#include <psp2/kernel/threadmgr.h>
#include "frontend/bgm.h"
#include "rbx_games.h"
#include "frontend/settings.h"
#include "platform/log.h"
#include "zip.h"
#include <zlib.h>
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
	static const char *const names[] = { "", "text", "item", "dim", "accent", "edge", "panel", "hilite", "none" };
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

static rbx_lt_color col_k(int kind) { rbx_lt_color c = { kind, 0 }; return c; }
static rbx_lt_color col_rgba(int r, int g, int b, int a)
{
	rbx_lt_color c = { RBX_LT_C_RGBA, (uint32_t)r | (uint32_t)g << 8 | (uint32_t)b << 16 | (uint32_t)a << 24 };
	return c;
}

// the built-in look (the "default" theme's file says the same, key by key)
void rbx_lt_defaults(rbx_ltheme *t)
{
	memset(t, 0, sizeof(*t));
	snprintf(t->id, sizeof(t->id), "default");
	snprintf(t->name, sizeof(t->name), "ReBOX");
	t->palette = -1;
	t->background = RBX_LT_BG_NEON;
	t->hdr_show = 1;
	t->hdr_h = 56;
	t->hdr_brand = 1;
	t->hdr_battery = 1;
	t->hdr_title_x = 24;
	t->hdr_title_scale = 1.1f;
	t->hdr_band = col_rgba(8, 6, 14, 200);
	t->hdr_line = col_k(RBX_LT_C_EDGE);   // (the built-in line: the palette's edge, rbx_menu_accent)
	t->hdr_color = col_k(RBX_LT_C_TEXT);
	t->hdr_bat_color = col_k(RBX_LT_C_NONE);
	t->tabs = 1;
	t->tab_h = 40;
	t->tab_ind = RBX_LT_IND_UNDERLINE;
	t->tab_gap = 6;
	t->tab_x = 16;
	t->tab_y = -1;
	t->tab_scale = 0.95f;
	t->tab_color = col_k(RBX_LT_C_DIM);
	t->tab_active = col_k(RBX_LT_C_TEXT);
	t->tab_ind_color = col_k(RBX_LT_C_ACCENT);
	t->systems = 1;
	t->sys_w = 232;
	t->sys_scale = 1.0f;
	t->sys_color = col_k(RBX_LT_C_ITEM);
	t->sys_active = col_k(RBX_LT_C_TEXT);
	t->row_h = 44;
	t->row_scale = 1.0f;
	t->row_color = col_k(RBX_LT_C_ITEM);
	t->focus = RBX_LT_FOCUS_GROW;
	t->foc_details = 1;
	t->foc_det[0] = RBX_LT_B_PUBLISHER;
	t->foc_det[1] = RBX_LT_B_YEAR;
	t->foc_det[2] = RBX_LT_B_BOARD;
	t->foc_ndet = 3;
	t->foc_snap = RBX_LT_RSNAP_LEFT;
	t->rsnap.cover = 1;   // (the row's snap fills its box, as it always did)
	t->rsnap.border = 1;
	t->rsnap.op = 1.0f;
	t->star = 1;
	t->scrollbar = 1;
	t->index = 1;
	t->idx_size = 32;
	t->idx_zoom = 1;
	t->idx_zmax = 1.45f;
	t->idx_zmin = 0.6f;
	t->idx_op = 0.8f;
	t->idx_sop = 0.4f;
	t->idx_sc = 1.0f;
	t->idx_ssc = 0.8f;
	t->idx_rad = 0.34f;
	t->idx_fill = t->idx_border = t->idx_color = t->idx_focus = col_k(RBX_LT_C_NONE);
	t->fade = 20;
	t->row_indent = 48;
	t->row_inset = 12;
	t->mq_on = 1;
	t->mq_speed = 60;
	t->mq_hold = 1000;
	t->row_sep = col_k(RBX_LT_C_NONE);
	t->foc_radius = 6;
	t->foc_glow = 1;
	t->foc_shadow = 1;
	t->foc_alpha = -1;
	t->foc_fill = col_k(RBX_LT_C_HILITE);
	t->foc_border = col_k(RBX_LT_C_NONE);
	{	// the actions' buttons: as the list always had them (groups and pages: Left / Right as before, no button of their own)
		static const uint32_t def[RBX_LT_A_COUNT] = { RBX_LT_K_CONFIRM, RBX_LT_K_CANCEL, 0x8000u /* square */,
			0x1000u /* triangle */, 0x1u /* select */, 0x8u /* start */, 0, 0, 0x100u /* L */, 0x200u /* R */, 0, 0, 0, 0 };
		memcpy(t->ctl, def, sizeof(def));
	}
	t->ft_show = 1;
	t->ft_h = 40;
	t->ft_gear = 1;
	for (int i = 0; i < RBX_LT_BT_COUNT; i++)
		t->ft_btn[i] = i;
	t->ft_nbtn = RBX_LT_BT_COUNT;
	t->ft_band = t->hdr_band;
	t->ft_line = t->hdr_line;
	t->pill.radius = -1;
	t->pill.fill = col_rgba(0, 0, 0, 0x48);
	t->pill.border = col_rgba(0xFF, 0xFF, 0xFF, 0x38);
	t->pill.text = col_k(RBX_LT_C_ITEM);
	t->pill.border_w = 1;
	t->pill.op = 1.0f;
	t->list_op = 1.0f;
	t->sys_op = 1.0f;
	t->ft_text_scale = 1.0f;
	t->ft_x = 16;
	t->ft_gap = 8;
	t->ft_y = -1;
	for (int o = 0; o < RBX_LT_O_COUNT; o++) {
		t->obj[o].z = 20 + o;
		t->obj[o].border = o == RBX_LT_O_SNAP;
		t->obj[o].size = o == RBX_LT_O_MARQUEE ? 0.8f : 0.34f;
		t->obj[o].op = 1.0f;
	}
	t->pv_delay = 600;
	t->ui_z = 0;
	t->list_z = 10;
	t->music_volume = 70;
	t->font_scale = 1.0f;
	t->sfx_volume = 50;
	snprintf(t->sfx_move, sizeof(t->sfx_move), "-");   // (no sound unless the theme gives one, user 11-29)
	t->grp_mode = -1;
	{	// the loading screen as it was: the app's picture at 80%, the name and the stage centred over the bar at the bottom
		rbx_lt_loading *l = &t->ld;
		l->bg_level = 0.8f;
		l->bg_color = col_rgba(0, 0, 0, 255);
		l->title = (rbx_lt_ltext){ 1, 36, 386, 888, 0.9f, col_k(RBX_LT_C_DIM), RBX_LT_CENTER };
		l->stage = (rbx_lt_ltext){ 1, 36, 424, 888, 0.9f, col_k(RBX_LT_C_DIM), RBX_LT_CENTER };
		snprintf(l->txt_load, sizeof(l->txt_load), "Loading ROMs");
		snprintf(l->txt_start, sizeof(l->txt_start), "Starting");
		l->percent = 1;
		l->spin_show = l->spin_auto = 1;
		l->spin_r = 11;
		l->spin_color = col_k(RBX_LT_C_NONE);
		l->bar_show = 1;
		l->bar_x = 36;
		l->bar_y = 494;
		l->bar_w = 888;
		l->bar_h = 14;
		l->bar_stripes = l->bar_glow = 1;
		l->bar_track = l->bar_top = l->bar_bot = col_k(RBX_LT_C_NONE);
	}
}
void rbx_lt_free(rbx_ltheme *t)
{
	for (int i = 0; i < t->nimage; i++) {
		free(t->image[i].png);
		t->image[i].png = NULL;
	}
	free(t->label_pool);
	t->label_pool = NULL;
	t->nlabel = 0;
}
int rbx_lt_panel(const rbx_ltheme *t) { return t->obj[RBX_LT_O_SNAP].on; }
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

static rbx_lt_color j_col(int o, const char *key, rbx_lt_color cur)
{
	const char *s = j_str(o, key);
	return s ? color_of(s, cur.kind) : cur;
}
static int j_obj(int o, const char *key)
{
	const int n = j_get(o, key);
	return n >= 0 && s_j[n].type == J_OBJ ? n : -1;
}
static void read_obj(int o, rbx_lt_obj *m, int kind)
{
	static const char *const anc[4] = { "bottom-right", "bottom-left", "top-right", "top-left" };
	static const char *const fit[2] = { "contain", "cover" };
	m->on = j_bool(o, "show", 1);
	read_rect(o, &m->x, &m->y, &m->w, &m->h, 0, 0);
	m->z = j_int(o, "z", m->z, -100, 100);
	m->cover = pick(j_str(o, "fit"), fit, 2, m->cover);
	m->border = j_bool(o, "border", m->border);
	m->op = j_float(o, "opacity", 1.0f, 0.0f, 1.0f);
	{	// "frame": { "color", "width", "padding", "fill" } round the box, shown with the picture only (none without one)
		const int fr = j_obj(o, "frame");
		if (fr >= 0) {
			m->frame_w = j_int(fr, "width", 3, 0, 20);
			m->frame_pad = j_int(fr, "padding", 6, 0, 40);
			m->frame_color = color_of(j_str(fr, "color"), RBX_LT_C_EDGE);
			m->frame_fill = color_of(j_str(fr, "fill"), RBX_LT_C_NONE);
		}
	}
	{	// "parent": "cursor" (the cursor bar: x, y from its top-left corner) or "screen"
		const char *pr = j_str(o, "parent");
		m->parent = pr && (!strcasecmp(pr, "cursor") || !strcasecmp(pr, "focus"));
	}
	if (kind == RBX_LT_O_SNAP) {
		const int f = j_get(o, "fallback");
		if (f >= 0)
			m->nfb = media_list(f, m->fb);
	} else {
		const int a = j_obj(o, "attach");
		if (a >= 0) {   // (on the snap's corner when the snap is shown)
			m->attach = 1;
			m->anchor = pick(j_str(a, "anchor"), anc, 4, 0);
			m->size = j_float(a, "size", m->size, 0.1f, 1.0f);
			const int off = j_get(a, "offset");
			if (off >= 0 && s_j[off].type == J_ARR && s_j[off].first >= 0) {
				const int x = s_j[off].first, y = s_j[x].next;
				m->dx = s_j[x].type == J_NUM ? (int)s_j[x].num : 0;
				m->dy = y >= 0 && s_j[y].type == J_NUM ? (int)s_j[y].num : 0;
			}
		}
	}
	if (m->w < 16 || m->h < 12) {   // (no box of its own: on the snap only, or none)
		m->w = m->h = 0;
		if (!m->attach)
			m->on = 0;
	}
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
	{	// the background: "neon" / "gradient", or { "type", "neon": { its knobs } }
		static const char *const bg[2] = { "neon", "gradient" };
		const int b = j_get(root, "background");
		if (b >= 0 && s_j[b].type == J_OBJ) {
			t->background = pick(j_str(b, "type"), bg, 2, RBX_LT_BG_NEON);
			const int g = j_obj(b, "gradient");   // { "colors": [...], "angle", "reverse", "style": "linear" / "radial" }
			if (g >= 0) {
				const int cs = j_get(g, "colors");
				for (int c = cs >= 0 && s_j[cs].type == J_ARR ? s_j[cs].first : -1; c >= 0 && t->ngrad < 6; c = s_j[c].next) {
					uint8_t rgb[3];
					int a;
					if (s_j[c].type == J_STR && parse_hex(s_j[c].str, rgb, &a))
						t->grad[t->ngrad++] = (uint32_t)rgb[0] | (uint32_t)rgb[1] << 8 | (uint32_t)rgb[2] << 16 | 0xFF000000u;
				}
				t->grad_angle = j_int(g, "angle", 0, -360, 360);
				static const char *const gs[2] = { "linear", "radial" };
				t->grad_radial = pick(j_str(g, "style"), gs, 2, 0);
				if (j_bool(g, "reverse", 0))
					for (int i = 0; i < t->ngrad / 2; i++) {
						const uint32_t x = t->grad[i];
						t->grad[i] = t->grad[t->ngrad - 1 - i];
						t->grad[t->ngrad - 1 - i] = x;
					}
			}
			const int nn = j_obj(b, "neon");
			static const char *const nk[7] = { "speed", "density", "hue", "glow", "brightness", "pulses", "dust" };
			for (int k = 0; nn >= 0 && k < 7; k++)
				if (j_get(nn, nk[k]) >= 0) {
					t->neon_set[k] = 1;
					t->neon[k] = j_int(nn, nk[k], 0, -1, 1000);
				}
		} else
			t->background = pick(j_str(root, "background"), bg, 2, RBX_LT_BG_NEON);
	}
	int o;
	if ((o = j_obj(root, "header")) >= 0) {
		t->hdr_show = j_bool(o, "show", 1);
		t->hdr_h = t->hdr_show ? j_int(o, "height", 56, 32, 120) : 0;
		t->hdr_bat_color = j_col(o, "battery_color", t->hdr_bat_color);
		t->hdr_battery = j_bool(o, "battery", 1);
		t->hdr_band = j_col(o, "band", t->hdr_band);
		t->hdr_line = j_col(o, "line", t->hdr_line);
		const int ti = j_obj(o, "title");
		if (ti >= 0) {
			t->hdr_title_x = j_int(ti, "x", 24, 0, 900);
			t->hdr_title_scale = j_float(ti, "scale", 1.1f, 0.6f, 2.0f);
			t->hdr_color = j_col(ti, "color", t->hdr_color);
		}
	}
	if ((o = j_obj(root, "tabs")) >= 0) {
		static const char *const ind[3] = { "underline", "pill", "none" };
		t->tabs = j_bool(o, "show", 1);
		t->tab_h = j_int(o, "height", 40, 28, 80);
		t->tab_scale = j_float(o, "text_scale", 0.95f, 0.6f, 1.6f);
		t->tab_gap = j_int(o, "gap", 6, 0, 40);
		t->tab_x = j_int(o, "x", 16, 0, SCR_W - 100);
		t->tab_y = j_get(o, "y") >= 0 ? j_int(o, "y", 56, 0, SCR_H - 28) : -1;
		t->tab_w = j_int(o, "width", 0, 0, SCR_W - t->tab_x);
		if (t->tab_w && t->tab_w < 100)
			t->tab_w = 100;
		t->tab_ind = pick(j_str(o, "indicator"), ind, 3, RBX_LT_IND_UNDERLINE);
		t->tab_color = j_col(o, "color", t->tab_color);
		t->tab_active = j_col(o, "active_color", t->tab_active);
		t->tab_ind_color = j_col(o, "indicator_color", t->tab_ind_color);
	} else if (j_get(root, "tabs") >= 0)
		t->tabs = j_bool(root, "tabs", 1);
	if ((o = j_obj(root, "boards")) >= 0) {
		t->systems = j_bool(o, "show", 1);
		t->sys_w = j_int(o, "width", 232, 120, 480);
		t->sys_op = j_float(o, "opacity", 1.0f, 0.0f, 1.0f);
		t->sys_x = j_int(o, "x", 0, 0, SCR_W - t->sys_w);
		t->sys_h = j_int(o, "height", 0, 0, SCR_H);
		if (t->sys_h) {   // (a band of its own)
			t->sys_y = j_int(o, "y", 96, 0, SCR_H - 100);
			if (t->sys_h < 100)
				t->sys_h = 100;
			if (t->sys_y + t->sys_h > SCR_H)
				t->sys_h = SCR_H - t->sys_y;
		}
		t->sys_scale = j_float(o, "text_scale", 1.0f, 0.6f, 1.6f);
		t->sys_color = j_col(o, "color", t->sys_color);
		t->sys_active = j_col(o, "active_color", t->sys_active);
	} else if (j_get(root, "systems") >= 0)
		t->systems = j_bool(root, "systems", 1);
	const int l = j_obj(root, "list");
	if (l >= 0) {
		static const char *const foc[3] = { "grow", "two-line", "bar" };
		static const char *const rs[3] = { "none", "left", "right" };
		t->list_xset = j_get(l, "x") >= 0;
		t->list_x = j_int(l, "x", 0, 0, SCR_W - 200);
		t->list_w = j_int(l, "width", 0, 0, SCR_W - 16 - t->list_x);
		if (t->list_w && t->list_w < 200)
			t->list_w = 200;
		t->row_h = j_int(l, "row_height", 44, 36, 72);
		t->row_gap = j_int(l, "spacing", 0, 0, 40);
		t->row_scale = j_float(l, "text_scale", 1.0f, 0.7f, 1.6f);
		t->row_color = j_col(l, "color", t->row_color);
		const int f = j_get(l, "focus");
		if (f >= 0 && s_j[f].type == J_OBJ) {   // { "mode", "details", "snap" }
			t->focus = pick(j_str(f, "mode"), foc, 3, RBX_LT_FOCUS_GROW);
			const int dt = j_get(f, "details");   // (true / false, or its items in their order)
			if (dt >= 0 && s_j[dt].type == J_ARR) {
				static const char *const dn[] = { "title", "year", "publisher", "board", "genre", "rom", "set", "description", "meta",
					"rating" };
				t->foc_ndet = 0;
				for (int c = s_j[dt].first; c >= 0 && t->foc_ndet < 6; c = s_j[c].next)
					if (s_j[c].type == J_STR) {
						const int k = pick(s_j[c].str, dn, (int)(sizeof(dn) / sizeof(dn[0])), -1);
						if (k >= 0)
							t->foc_det[t->foc_ndet++] = k;
					}
				t->foc_details = t->foc_ndet > 0;
			} else
				t->foc_details = j_bool(f, "details", 1);
			const int sn = j_get(f, "snap");
			if (sn >= 0 && s_j[sn].type == J_OBJ) {   // { "side", "fit", "border", "opacity", "fallback", "blank", "delay_ms" }
				static const char *const fit[2] = { "contain", "cover" };
				rbx_lt_obj *m = &t->rsnap;
				t->foc_snap = pick(j_str(sn, "side"), rs, 3, RBX_LT_RSNAP_LEFT);
				m->cover = pick(j_str(sn, "fit"), fit, 2, 1);
				m->border = j_bool(sn, "border", 1);
				m->op = j_float(sn, "opacity", 1.0f, 0.0f, 1.0f);
				const int fb = j_get(sn, "fallback");
				if (fb >= 0)
					m->nfb = media_list(fb, m->fb);
				if (j_get(sn, "delay_ms") >= 0)
					t->pv_delay = j_int(sn, "delay_ms", 600, 300, 5000);
				const int b = j_get(sn, "blank");
				if (b >= 0) {
					t->blank_set = 1;
					if ((s_j[b].type == J_BOOL || s_j[b].type == J_NULL) && !s_j[b].num)
						snprintf(t->blank, sizeof(t->blank), "-");
					else if (s_j[b].type == J_STR && s_j[b].str[0] && !strstr(s_j[b].str, "..") && !strchr(s_j[b].str, ':'))
						snprintf(t->blank, sizeof(t->blank), "%s", s_j[b].str);
				}
			} else
				t->foc_snap = pick(j_str(f, "snap"), rs, 3, RBX_LT_RSNAP_LEFT);
		} else
			t->focus = pick(j_str(l, "focus"), foc, 3, RBX_LT_FOCUS_GROW);
		if (t->focus == RBX_LT_FOCUS_TWO) {   // (the old name: grows to two lines, no snap)
			t->focus = RBX_LT_FOCUS_GROW;
			t->foc_snap = RBX_LT_RSNAP_NONE;
		}
		t->star = j_bool(l, "star", 1);
		t->scrollbar = j_bool(l, "scrollbar", 1);
		{	// "index": true / false (unset: shown), or { "show", "size", "zoom", "zoom_max", "zoom_min", "opacity",
			// "scroll_opacity", "text_scale", "scroll_text_scale", "radius", "fill", "border", "color", "focus" }
			const int ix = j_obj(l, "index");
			if (ix >= 0) {
				t->index = j_bool(ix, "show", 1);
				t->idx_size = j_int(ix, "size", 32, 20, 60);
				t->idx_zoom = j_bool(ix, "zoom", 1);
				t->idx_zmax = j_float(ix, "zoom_max", 1.45f, 1.0f, 2.0f);
				t->idx_zmin = j_float(ix, "zoom_min", 0.6f, 0.3f, 1.0f);
				t->idx_op = j_float(ix, "opacity", 0.8f, 0.1f, 1.0f);
				t->idx_sop = j_float(ix, "scroll_opacity", 0.4f, 0.1f, 1.0f);
				t->idx_sc = j_float(ix, "text_scale", 1.0f, 0.5f, 2.0f);
				t->idx_ssc = j_float(ix, "scroll_text_scale", 0.8f, 0.5f, 2.0f);
				t->idx_rad = j_float(ix, "radius", 0.34f, 0.0f, 0.5f);
				t->idx_fill = j_col(ix, "fill", t->idx_fill);
				t->idx_border = j_col(ix, "border", t->idx_border);
				t->idx_color = j_col(ix, "color", t->idx_color);
				t->idx_focus = j_col(ix, "focus", t->idx_focus);
			} else
				t->index = j_bool(l, "index", 1);   // (false only hides it)
		}
		t->fade = j_int(l, "fade", 20, 0, 60);
		t->row_upper = j_bool(l, "uppercase", 0);
		t->row_indent = j_int(l, "text_indent", 48, 8, 200);
		t->row_inset = j_int(l, "bar_inset", 12, 0, 100);
		t->row_sep = j_col(l, "separator", t->row_sep);
		{	// the focused row's long title scrolling: true / false, or { "enable", "speed" (px/s), "hold" (ms at each end) }
			const int m = j_get(l, "marquee");
			if (m >= 0 && s_j[m].type == J_OBJ) {
				t->mq_on = j_bool(m, "enable", 1);
				t->mq_speed = j_int(m, "speed", 60, 10, 300);
				t->mq_hold = j_int(m, "hold", 1000, 0, 5000);
			} else
				t->mq_on = j_bool(l, "marquee", 1);
		}
		t->list_op = j_float(l, "opacity", 1.0f, 0.0f, 1.0f);
		t->list_z = j_int(l, "z", 10, -100, 100);
		t->list_h = j_int(l, "height", 0, 0, SCR_H);
		if (t->list_h) {   // (a band of its own, at least two rows high)
			t->list_y = j_int(l, "y", 96, 0, SCR_H - 100);
			if (t->list_h < 100)
				t->list_h = 100;
			if (t->list_y + t->list_h > SCR_H)
				t->list_h = SCR_H - t->list_y;
		}
	}
	if ((o = j_obj(root, "focus")) >= 0) {
		t->foc_radius = j_int(o, "radius", 6, 0, 40);
		t->foc_glow = j_bool(o, "glow", 1);
		t->foc_arrow = j_bool(o, "arrow", 0);
		t->foc_shadow = j_bool(o, "shadow", 1);
		t->foc_fill = j_col(o, "color", t->foc_fill);
		{	// (a colour without its alpha keeps the built-in bar's glass: 0x30; "opacity" sets it)
			const char *fc = j_str(o, "color");
			if (j_get(o, "opacity") >= 0)
				t->foc_alpha = (int)(j_float(o, "opacity", 0.19f, 0.0f, 1.0f) * 255.0f + 0.5f);
			else if (fc && strlen(fc) != 9 && t->foc_fill.kind != RBX_LT_C_HILITE)
				t->foc_alpha = 0x30;
		}
		t->foc_border = j_col(o, "border", t->foc_border);
	}
	if ((o = j_obj(root, "footer")) >= 0) {
		static const char *const bt[RBX_LT_BT_COUNT] = { "play", "favorite", "search", "filter", "info", "about", "options" };
		t->ft_show = j_bool(o, "show", 1);
		t->ft_h = t->ft_show ? j_int(o, "height", 40, 32, 100) : 0;
		t->ft_gear = j_bool(o, "gear", 1);
		t->ft_text_scale = j_float(o, "text_scale", 1.0f, 0.6f, 1.6f);
		{
			static const char *const st[2] = { "pill", "text" };
			static const char *const al[3] = { "left", "center", "right" };
			t->ft_plain = pick(j_str(o, "style"), st, 2, 0);
			t->ft_align = pick(j_str(o, "align"), al, 3, 0);
			t->ft_x = j_int(o, "x", 16, 0, SCR_W - 40);
			t->ft_gap = j_int(o, "gap", 8, 0, 80);
			t->ft_y = j_int(o, "y", -1, -1, SCR_H - 20);   // (the buttons' row anywhere on the screen; unset: in the band)
			t->ft_upper = j_bool(o, "uppercase", 0);
		}
		t->ft_band = j_col(o, "band", t->ft_band);
		t->ft_line = j_col(o, "line", t->ft_line);
		const int b = j_get(o, "buttons");
		if (b >= 0 && s_j[b].type == J_ARR) {
			t->ft_nbtn = 0;
			for (int c = s_j[b].first; c >= 0 && t->ft_nbtn < RBX_LT_BUTTONS; c = s_j[c].next) {
				const int k = s_j[c].type == J_STR ? pick(s_j[c].str, bt, RBX_LT_BT_COUNT, -1) : -1;
				if (k >= 0)
					t->ft_btn[t->ft_nbtn++] = k;
			}
		}
	}
	if ((o = j_obj(root, "controls")) >= 0) {   // { "action": "button" or ["button", ...] }
		static const char *const an[RBX_LT_A_COUNT] = { "play", "back", "favorite", "search", "filter", "options", "info", "about",
			"prev_tab", "next_tab", "prev_group", "next_group", "page_up", "page_down" };
		static const char *const kn[] = { "select", "start", "up", "right", "down", "left", "l", "r", "triangle", "circle",
			"cross", "square", "rs_up", "rs_down", "rs_left", "rs_right", "confirm", "cancel", "none" };
		static const uint32_t kb[] = { 0x1u, 0x8u, 0x10u, 0x20u, 0x40u, 0x80u, 0x100u, 0x200u, 0x1000u, 0x2000u, 0x4000u, 0x8000u,
			RBX_LT_K_RS_UP, RBX_LT_K_RS_DOWN, RBX_LT_K_RS_LEFT, RBX_LT_K_RS_RIGHT, RBX_LT_K_CONFIRM, RBX_LT_K_CANCEL, 0 };
		const int nk = (int)(sizeof(kb) / sizeof(kb[0]));
		for (int a = 0; a < RBX_LT_A_COUNT; a++) {
			const int v = j_get(o, an[a]);
			if (v < 0)
				continue;
			uint32_t m = 0;
			if (s_j[v].type == J_STR)
				m = kb[pick(s_j[v].str, kn, nk, nk - 1)];
			if (s_j[v].type == J_ARR && s_j[v].first >= 0 && s_j[s_j[v].first].type == J_STR)   // (one button an action: the first)
				m = kb[pick(s_j[s_j[v].first].str, kn, nk, nk - 1)];
			// (O and X stay the game's confirm / cancel: play and back keep them, no other action takes them)
			if (a != RBX_LT_A_PLAY && a != RBX_LT_A_BACK)
				t->ctl[a] = m & ~(0x2000u | 0x4000u | RBX_LT_K_CONFIRM | RBX_LT_K_CANCEL);
		}
	}
	if ((o = j_obj(root, "pill")) >= 0) {
		t->pill.radius = j_int(o, "radius", -1, -1, 40);
		t->pill.fill = j_col(o, "color", t->pill.fill);
		t->pill.border = j_col(o, "border", t->pill.border);
		t->pill.text = j_col(o, "text_color", t->pill.text);
		t->pill.border_w = j_int(o, "border_width", 1, 0, 6);
		t->pill.op = j_float(o, "opacity", 1.0f, 0.0f, 1.0f);
	}
	{	// the labels: { "English text": "shown as" }
		const int lb = j_obj(root, "labels");
		size_t need = 0;
		for (int c = lb >= 0 ? s_j[lb].first : -1; c >= 0; c = s_j[c].next)
			if (s_j[c].type == J_STR && s_j[c].key)
				need += strlen(s_j[c].key) + strlen(s_j[c].str) + 2;
		if (need && (t->label_pool = (char *)malloc(need)) != NULL) {
			char *w = t->label_pool;
			for (int c = s_j[lb].first; c >= 0 && t->nlabel < RBX_LT_LABELS; c = s_j[c].next) {
				if (s_j[c].type != J_STR || !s_j[c].key)
					continue;
				const size_t a = strlen(s_j[c].key) + 1, b = strlen(s_j[c].str) + 1;
				memcpy(w, s_j[c].key, a);
				t->label_from[t->nlabel] = w;
				w += a;
				memcpy(w, s_j[c].str, b);
				t->label_to[t->nlabel++] = w;
				w += b;
			}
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
		g->z = j_int(c, "z", -10, -100, 100);
		g->op = j_float(c, "opacity", 1.0f, 0.0f, 1.0f);
		{	// "confirm": "cross" / "circle": a picture of the buttons drawn for one confirm button setting only
			const char *cf = j_str(c, "confirm");
			g->confirm = !cf ? 0 : !strcasecmp(cf, "cross") ? 1 : !strcasecmp(cf, "circle") ? 2 : 0;
		}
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
	if ((o = j_obj(root, "sounds")) >= 0) {   // { "move": "file.wav" / "builtin" / false, "volume" }
		const int m = j_get(o, "move");
		if (m >= 0 && ((s_j[m].type == J_BOOL && !s_j[m].num) || s_j[m].type == J_NULL ||
			(s_j[m].type == J_STR && (!s_j[m].str[0] || !strcasecmp(s_j[m].str, "none")))))
			snprintf(t->sfx_move, sizeof(t->sfx_move), "-");
		else if (m >= 0 && s_j[m].type == J_STR && !strcasecmp(s_j[m].str, "builtin"))
			t->sfx_move[0] = 0;   // (the built-in tick)
		else if (m >= 0 && s_j[m].type == J_STR && !strstr(s_j[m].str, "..") && !strchr(s_j[m].str, ':'))
			snprintf(t->sfx_move, sizeof(t->sfx_move), "%s", s_j[m].str);
		t->sfx_volume = j_int(o, "volume", 50, 0, 100);
	}
	{	// the font: "file.ttf", or { "file", "scale", "y" }
		const int f = j_get(root, "font");
		const char *fp = f >= 0 && s_j[f].type == J_STR ? s_j[f].str : f >= 0 && s_j[f].type == J_OBJ ? j_str(f, "file") : NULL;
		if (fp && fp[0] && !strstr(fp, "..") && !strchr(fp, ':'))
			snprintf(t->font, sizeof(t->font), "%s", fp);
		t->font_scale = f >= 0 && s_j[f].type == J_OBJ ? j_float(f, "scale", 1.0f, 0.5f, 2.0f) : 1.0f;
		t->font_dy = f >= 0 && s_j[f].type == J_OBJ ? j_int(f, "y", 0, -20, 20) : 0;
	}
	t->ui_z = j_int(root, "ui_z", 0, -100, 100);
	{	// the picture objects
		static const char *const on[RBX_LT_O_COUNT] = { "snap", "boxart", "marquee" };
		for (int k = 0; k < RBX_LT_O_COUNT; k++)
			if ((o = j_obj(root, on[k])) >= 0)
				read_obj(o, &t->obj[k], k);
		if ((o = j_obj(root, "snap")) >= 0) {
			t->pv_delay = j_int(o, "delay_ms", 600, 300, 5000);   // (a video opened for every row passed broke the decoder)
			const int b = j_get(o, "blank");   // (no snap: the built-in picture, a PNG of the theme's, or false: none)
			t->blank_set = b >= 0;
			if (b >= 0 && (s_j[b].type == J_BOOL || s_j[b].type == J_NULL) && !s_j[b].num)
				snprintf(t->blank, sizeof(t->blank), "-");
			else if (b >= 0 && s_j[b].type == J_STR && s_j[b].str[0] && !strstr(s_j[b].str, "..") && !strchr(s_j[b].str, ':'))
				snprintf(t->blank, sizeof(t->blank), "%s", s_j[b].str);
		}
	}
	const int pv = j_obj(root, "preview");
	if (pv >= 0 && !t->obj[RBX_LT_O_SNAP].on) {   // (the first format: "preview" with its media order and an inset)
		rbx_lt_obj *m = &t->obj[RBX_LT_O_SNAP];
		read_obj(pv, m, RBX_LT_O_SNAP);
		t->pv_delay = j_int(pv, "delay_ms", 600, 300, 5000);
		int med[RBX_LT_MEDIA];
		const int n = media_list(j_get(pv, "media"), med);
		m->nfb = 0;
		for (int i = 0; i < n; i++)
			if (med[i] == RBX_MEDIA_BOXART || med[i] == RBX_MEDIA_MARQUEE)
				m->fb[m->nfb++] = med[i];
		const int in = j_obj(pv, "inset");
		if (in >= 0) {
			static const char *const anc[4] = { "bottom-right", "bottom-left", "top-right", "top-left" };
			int im2[RBX_LT_MEDIA];
			const int ni = media_list(j_get(in, "media"), im2);
			for (int i = 0; i < ni; i++) {
				const int k = im2[i] == RBX_MEDIA_BOXART ? RBX_LT_O_BOXART : im2[i] == RBX_MEDIA_MARQUEE ? RBX_LT_O_MARQUEE : -1;
				if (k < 0 || t->obj[k].on)
					continue;
				rbx_lt_obj *q = &t->obj[k];
				q->on = 1;
				q->attach = 1;
				q->x = m->x; q->y = m->y; q->w = m->w; q->h = m->h;
				q->anchor = pick(j_str(in, "anchor"), anc, 4, 0);
				q->size = k == RBX_LT_O_MARQUEE ? j_float(in, "wide_size", 0.8f, 0.1f, 1.0f) : j_float(in, "size", 0.36f, 0.1f, 0.8f);
				const int off = j_get(in, "offset");
				if (off >= 0 && s_j[off].type == J_ARR && s_j[off].first >= 0) {
					const int a = s_j[off].first, b = s_j[a].next;
					q->dx = s_j[a].type == J_NUM ? (int)s_j[a].num : 0;
					q->dy = b >= 0 && s_j[b].type == J_NUM ? (int)s_j[b].num : 0;
				}
				q->w = 0;   // (no box of its own: only on the snap)
			}
		}
	}
	if ((o = j_obj(root, "background_snap")) >= 0) {   // { "show", "fit", "opacity", "z", "hide_ui_after" }
		static const char *const fit[2] = { "contain", "cover" };
		t->bgs_on = j_bool(o, "enable", j_bool(o, "show", 1));   // ("enable", the editor's; "show" the first name)
		t->bgs_cover = pick(j_str(o, "fit"), fit, 2, 1);
		t->bgs_op = j_float(o, "opacity", 1.0f, 0.0f, 1.0f);
		t->bgs_z = j_int(o, "z", -50, -100, 100);
		t->bgs_hide = j_int(o, "hide_ui_after", 0, 0, 600);
	}
	{	// "group": the list's grouping (machine, year, genre, publisher, rating, all) set when the theme is put in use; "lock": fixed
		static const char *const gm[9] = { "machine", "year", "genre", "publisher", "all", "hardware", "maker", "gamemaker",
			"rating" };   // (settings.h RBX_GROUP_*)
		const int g = j_get(root, "group");
		if (g >= 0 && s_j[g].type == J_STR)
			t->grp_mode = pick(s_j[g].str, gm, 9, -1);
		else if (g >= 0 && s_j[g].type == J_OBJ) {
			t->grp_mode = pick(j_str(g, "mode"), gm, 9, -1);
			t->grp_lock = t->grp_mode >= 0 && j_bool(g, "lock", 0);
		}
	}
	if ((o = j_obj(root, "loading")) >= 0) {   // the loading screen
		rbx_lt_loading *l = &t->ld;
		static const char *const al[3] = { "left", "center", "right" };
		int e;
		if ((e = j_obj(o, "background")) >= 0) {
			static const char *const bt[4] = { "app", "color", "gradient", "image" };
			l->bg = pick(j_str(e, "type"), bt, 4, 0);
			l->bg_color = j_col(e, "color", l->bg_color);
			const char *im = j_str(e, "image");
			if (im && im[0] && !strstr(im, "..") && !strchr(im, ':'))
				snprintf(l->bg_image, sizeof(l->bg_image), "%s", im);
			l->bg_level = j_float(e, "brightness", 0.8f, 0.2f, 1.0f);
		}
		for (int k = 0; k < 2; k++) {
			rbx_lt_ltext *x = k ? &l->stage : &l->title;
			if ((e = j_obj(o, k ? "stage" : "title")) < 0)
				continue;
			x->show = j_bool(e, "show", 1);
			x->x = j_int(e, "x", x->x, 0, SCR_W - 16);
			x->y = j_int(e, "y", x->y, 0, SCR_H - 8);
			x->w = j_int(e, "width", x->w, 16, SCR_W - x->x);
			x->scale = j_float(e, "scale", x->scale, 0.5f, 3.0f);
			x->color = j_col(e, "color", x->color);
			x->align = pick(j_str(e, "align"), al, 3, x->align);
			if (k) {
				const char *s1 = j_str(e, "loading_text"), *s2 = j_str(e, "starting_text");
				if (s1)
					snprintf(l->txt_load, sizeof(l->txt_load), "%s", s1);
				if (s2)
					snprintf(l->txt_start, sizeof(l->txt_start), "%s", s2);
				l->percent = j_bool(e, "percent", 1);
			}
		}
		if ((e = j_obj(o, "spinner")) >= 0) {
			l->spin_show = j_bool(e, "show", 1);
			l->spin_auto = j_get(e, "x") < 0 && j_get(e, "y") < 0;
			l->spin_x = j_int(e, "x", 480, 0, SCR_W);
			l->spin_y = j_int(e, "y", 420, 0, SCR_H);
			l->spin_r = j_int(e, "size", 11, 4, 60);
			l->spin_color = j_col(e, "color", l->spin_color);
		}
		if ((e = j_obj(o, "bar")) >= 0) {
			l->bar_show = j_bool(e, "show", 1);
			l->bar_x = j_int(e, "x", l->bar_x, 0, SCR_W - 20);
			l->bar_y = j_int(e, "y", l->bar_y, 0, SCR_H - 4);
			l->bar_w = j_int(e, "width", l->bar_w, 20, SCR_W - l->bar_x);
			l->bar_h = j_int(e, "height", l->bar_h, 4, 60);
			l->bar_stripes = j_bool(e, "stripes", 1);
			l->bar_glow = j_bool(e, "glow", 1);
			l->bar_track = j_col(e, "track_color", l->bar_track);
			l->bar_top = j_col(e, "color", l->bar_top);
			l->bar_bot = j_col(e, "color2", j_get(e, "color") >= 0 ? l->bar_top : l->bar_bot);
		}
	}
	const int gb = j_obj(root, "group_bar");
	if (gb >= 0) {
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
		b->op = j_float(c, "opacity", 1.0f, 0.0f, 1.0f);
		t->nbox++;
	}
	const int tx = j_get(root, "texts");
	for (int c = tx >= 0 && s_j[tx].type == J_ARR ? s_j[tx].first : -1; c >= 0 && t->ntext < RBX_LT_TEXTS; c = s_j[c].next) {
		if (s_j[c].type != J_OBJ)
			continue;
		static const char *const binds[] = { "title", "year", "publisher", "board", "genre", "rom", "set", "description",
			"meta", "rating", "stars", "text" };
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
		if (e->bind == RBX_LT_B_RATING) {   // ("style": "stars" (default) or "number")
			const char *st = j_str(c, "style");
			if (!st || strcmp(st, "number"))
				e->bind = RBX_LT_B_STARS;
		}
		if (e->bind == RBX_LT_B_STARS && !j_str(c, "color")) {   // (the stars yellow unless the theme gives a colour)
			e->color.kind = RBX_LT_C_RGBA;
			e->color.rgba = 0xFF48D2FFu;   // (UI_RGBA(0xFF, 0xD2, 0x48, 0xFF), menu.c COL_STAR)
		}
		e->align = pick(j_str(c, "align"), al, 3, RBX_LT_LEFT);
		e->lines = j_int(c, "lines", e->bind == RBX_LT_B_DESC ? 30 : 1, 1, 60);
		e->wrap = j_bool(c, "wrap", 1);
		if (!e->wrap)
			e->lines = 1;
		e->upper = j_bool(c, "uppercase", 0);
		e->op = j_float(c, "opacity", 1.0f, 0.0f, 1.0f);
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
static char s_cur_zip[160];   // (the theme in use is zipped: its zip, else "")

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
// a theme's manifest.json (small: what the themes' list needs without the main file): "name", "author", "version",
// "main" (the main file's name in the folder, else <id>.json). text: the manifest's JSON; 1 when it is one
static int manifest_of(char *text, char *name, int nsz, char *main, int msz)
{
	s_nj = 0;
	int root = -1;
	if (!text || !j_value(text, &root, 0) || root < 0 || s_j[root].type != J_OBJ)
		return 0;
	const char *v;
	if (name && (v = j_str(root, "name")) != NULL)
		snprintf(name, (size_t)nsz, "%s", v);
	if (main && (v = j_str(root, "main")) != NULL && v[0] && !strstr(v, "..") && !strchr(v, ':') && !strchr(v, '/'))
		snprintf(main, (size_t)msz, "%s", v);
	return 1;
}
static int dir_manifest(const char *base, const char *id, char *name, int nsz, char *main, int msz)
{
	char p[160];
	snprintf(p, sizeof(p), "%s%s/manifest.json", base, id);
	char *t = read_file(p);
	const int ok = manifest_of(t, name, nsz, main, msz);
	free(t);
	return ok;
}
static char *zip_text(rbx_zip *z, int i)
{
	const uint32_t n = i >= 0 ? rbx_zip_entry_size(z, i) : 0;
	char *t = i >= 0 && n < 16u * 1024 * 1024 ? (char *)malloc(n + 1) : NULL;
	if (t && rbx_zip_read(z, i, (uint8_t *)t) < 0) {
		free(t);
		t = NULL;
	}
	if (t)
		t[n] = 0;
	return t;
}
static int theme_path(const char *id, char *out, int size)
{
	SceIoStat st;
	char main[64] = "";
	if (dir_manifest(USER_DIR, id, NULL, 0, main, sizeof(main)) && main[0]) {   // (the manifest names the main file)
		snprintf(out, (size_t)size, USER_DIR "%s/%s", id, main);
		if (sceIoGetstat(out, &st) >= 0)
			return 1;
	}
	snprintf(out, (size_t)size, USER_DIR "%s/%s.json", id, id);   // (a folder: <id>/<id>.json with its pictures and music)
	if (sceIoGetstat(out, &st) >= 0)
		return 1;
	snprintf(out, (size_t)size, USER_DIR "%s/theme.json", id);
	if (sceIoGetstat(out, &st) >= 0)
		return 1;
	snprintf(out, (size_t)size, USER_DIR "%s.json", id);   // (a file alone: the theme editor's, pictures in it)
	if (sceIoGetstat(out, &st) >= 0)
		return 1;
	snprintf(out, (size_t)size, USER_DIR "%s.zip", id);   // (a folder zipped: read from the zip, its files put out once)
	if (sceIoGetstat(out, &st) >= 0)
		return 2;
	main[0] = 0;
	if (dir_manifest(APP_DIR, id, NULL, 0, main, sizeof(main)) && main[0]) {
		snprintf(out, (size_t)size, APP_DIR "%s/%s", id, main);
		if (sceIoGetstat(out, &st) >= 0)
			return 1;
	}
	snprintf(out, (size_t)size, APP_DIR "%s/%s.json", id, id);
	if (sceIoGetstat(out, &st) >= 0)
		return 1;
	snprintf(out, (size_t)size, APP_DIR "%s/theme.json", id);
	return sceIoGetstat(out, &st) >= 0;
}
// a zipped theme: its JSON (<id>.json, theme.json, or the first .json in it) read into memory; with out_dir, its other
// files (pictures, music) put in out_dir when they are not there at their size yet
static char *zip_theme(const char *zpath, const char *id, const char *out_dir)
{
	rbx_zip *z = rbx_zip_open(zpath);
	if (!z)
		return NULL;
	char want[64];
	snprintf(want, sizeof(want), "%s.json", id);
	{	// (its manifest may name the main file)
		char *m = zip_text(z, rbx_zip_find(z, "manifest.json", 0, 0));
		manifest_of(m, NULL, 0, want, sizeof(want));
		free(m);
	}
	int j = rbx_zip_find(z, want, 0, 0);
	if (j < 0)
		j = rbx_zip_find(z, "theme.json", 0, 0);
	for (int i = 0; j < 0 && i < rbx_zip_count(z); i++) {
		const char *n = rbx_zip_entry_path(z, i);
		const size_t l = strlen(n);
		if (l > 5 && !strcasecmp(n + l - 5, ".json") && !(l >= 13 && !strcasecmp(n + l - 13, "manifest.json")))
			j = i;
	}
	char *text = NULL;
	const uint32_t jn = j >= 0 ? rbx_zip_entry_size(z, j) : 0;
	if (j >= 0 && jn < 16u * 1024 * 1024 && (text = (char *)malloc(jn + 1)) != NULL) {
		if (rbx_zip_read(z, j, (uint8_t *)text) < 0) {
			free(text);
			text = NULL;
		} else
			text[jn] = 0;
	}
	if (text && out_dir) {
		sceIoMkdir(USER_DIR ".zip", 0777);
		sceIoMkdir(out_dir, 0777);
		for (int i = 0; i < rbx_zip_count(z); i++) {
			const char *n = rbx_zip_entry_path(z, i), *b = strrchr(n, '/');
			b = b ? b + 1 : n;
			const uint32_t sz = rbx_zip_entry_size(z, i);
			if (i == j || !b[0] || sz == 0 || sz > 32u * 1024 * 1024)
				continue;
			char to[200];
			SceIoStat st;
			snprintf(to, sizeof(to), "%s%s", out_dir, b);
			if (sceIoGetstat(to, &st) >= 0 && (uint32_t)st.st_size == sz)
				continue;
			uint8_t *buf = (uint8_t *)malloc(sz);
			FILE *f;
			if (buf && rbx_zip_read(z, i, buf) >= 0 && (f = fopen(to, "wb")) != NULL) {
				fwrite(buf, 1, sz, f);
				fclose(f);
			}
			free(buf);
		}
	}
	rbx_zip_close(z);
	return text;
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
		int zipped = 0;
		if (!SCE_S_ISDIR(e.d_stat.st_mode)) {   // (<id>.json, <id>.zip)
			zipped = nl > 4 && !strcasecmp(name + nl - 4, ".zip");
			if (!zipped && (nl < 6 || strcasecmp(name + nl - 5, ".json")))
				continue;
			name[nl - (zipped ? 4 : 5)] = 0;
		}
		(void)zipped;
		if (name[0] == '.' || !name[0] || strlen(name) >= sizeof(s_ids[0]))
			continue;
		int dup = !strcasecmp(name, "default");   // (the old copy of the built-in theme: it is rebox.zip now)
		for (int i = 0; i < s_n; i++)
			dup |= !strcasecmp(s_ids[i], name);
		char path[160];
		const int kind = dup ? 0 : theme_path(name, path, sizeof(path));
		if (!kind)
			continue;
		snprintf(s_ids[s_n], sizeof(s_ids[0]), "%s", name);
		s_names[s_n][0] = 0;
		// its name: from its manifest.json (the main file read only when the theme is chosen), else from the main file
		int named = 0;
		if (kind == 2) {
			rbx_zip *z = rbx_zip_open(path);
			char *m = z ? zip_text(z, rbx_zip_find(z, "manifest.json", 0, 0)) : NULL;
			named = manifest_of(m, s_names[s_n], sizeof(s_names[0]), NULL, 0) && s_names[s_n][0];
			free(m);
			rbx_zip_close(z);
		} else if (SCE_S_ISDIR(e.d_stat.st_mode))
			named = dir_manifest(dir, name, s_names[s_n], sizeof(s_names[0]), NULL, 0) && s_names[s_n][0];
		char *j = named ? NULL : kind == 2 ? zip_theme(path, name, NULL) : read_file(path);
		if (j) {
			static rbx_ltheme t;
			snprintf(t.id, sizeof(t.id), "%s", name);
			rbx_lt_parse(&t, j, 0);
			snprintf(s_names[s_n], sizeof(s_names[0]), "%s", t.name);
			rbx_lt_free(&t);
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
	snprintf(s_ids[0], sizeof(s_ids[0]), "rebox");
	snprintf(s_names[0], sizeof(s_names[0]), "ReBOX");
	s_n = 1;
	add_dir(USER_DIR);
	add_dir(APP_DIR);
	return s_n;
}
const char *rbx_lt_id(int i) { return i >= 0 && i < s_n ? s_ids[i] : "rebox"; }
const char *rbx_lt_name(int i) { return i >= 0 && i < s_n ? s_names[i] : "ReBOX"; }

/*  A zipped theme's pictures and music put out in themes/.zip/<id>/ by a thread of its own (user 12-01: a theme copied
    while the app ran, its 6 MB WAV written on the list's thread while the card was busy, stopped the app for a long
    time). The theme is used at once from its JSON; when the files are out the list loads them again (s_gen) */
static volatile int s_unz;   // 0 none, 1 putting out, 2 done
static char s_unz_zip[160], s_unz_id[32], s_unz_dir[96];
static int unz_thread(SceSize args, void *argp)
{
	(void)args;
	(void)argp;
	rbx_games_check_pause(1);   // (the ROM folders' check behind the list waits)
	free(zip_theme(s_unz_zip, s_unz_id, s_unz_dir));
	rbx_games_check_pause(0);
	__atomic_store_n(&s_unz, 2, __ATOMIC_RELEASE);
	return sceKernelExitDeleteThread(0);
}
// a file of the zip not put out yet (at its size)
static int zip_missing(const char *zpath, const char *out_dir)
{
	rbx_zip *z = rbx_zip_open(zpath);
	if (!z)
		return 0;
	int miss = 0;
	for (int i = 0; !miss && i < rbx_zip_count(z); i++) {
		const char *n = rbx_zip_entry_path(z, i), *b = strrchr(n, '/');
		b = b ? b + 1 : n;
		const size_t l = strlen(b);
		const uint32_t sz = rbx_zip_entry_size(z, i);
		if (!b[0] || sz == 0 || sz > 32u * 1024 * 1024 || (l > 5 && !strcasecmp(b + l - 5, ".json")))
			continue;
		char to[200];
		SceIoStat st;
		snprintf(to, sizeof(to), "%s%s", out_dir, b);
		miss = sceIoGetstat(to, &st) < 0 || (uint32_t)st.st_size != sz;
	}
	rbx_zip_close(z);
	return miss;
}
static void unz_start(const char *zpath, const char *id, const char *out_dir)
{
	if (s_unz == 1 || !zip_missing(zpath, out_dir))
		return;
	snprintf(s_unz_zip, sizeof(s_unz_zip), "%s", zpath);
	snprintf(s_unz_id, sizeof(s_unz_id), "%s", id);
	snprintf(s_unz_dir, sizeof(s_unz_dir), "%s", out_dir);
	const SceUID th = sceKernelCreateThread("rbx_themeunz", unz_thread, 0xa0, 0x8000, 0, 0, NULL);   // (low priority)
	if (th >= 0) {
		s_unz = 1;
		sceKernelStartThread(th, 0, NULL);
		LT_LOG("theme %s: its files put out behind the list", id);
	} else
		free(zip_theme(zpath, id, out_dir));   // (no thread: here, as before)
}

const rbx_ltheme *rbx_lt(void)
{
	if (s_unz == 2) {   // (a zipped theme's files are out: the list loads its pictures and music again)
		s_unz = 0;
		LT_LOG("theme %s: files put out", s_unz_id);
		if (s_cur_ok && s_cur_zip[0]) {
			rbx_bgm_stop();   // (its music read again from the folder now that it is there)
			s_gen++;
			unz_start(s_cur_zip, s_cur.id, s_cur.dir);   // (another theme chosen meanwhile: its own files)
		}
	}
	// (the built-in look is the theme "rebox": themes/rebox.zip; "" and the old "default" are it)
	const char *want = g_settings.layout[0] && strcasecmp(g_settings.layout, "default") ? g_settings.layout : "rebox";
	if (!s_cur_ok || strcasecmp(s_cur.id, want)) {
		char path[160], zdir[96] = "";
		const int kind = theme_path(want, path, sizeof(path));
		if (kind == 2)   // (zipped: its files put out in themes/.zip/<id>/, used from there as a folder's)
			snprintf(zdir, sizeof(zdir), USER_DIR ".zip/%s/", want);
		char *j = kind == 2 ? zip_theme(path, want, NULL) : kind ? read_file(path) : NULL;   // (the JSON only: the files
		if (kind == 2 && j)                                                                     // behind the list)
			unz_start(path, want, zdir);
		snprintf(s_cur_zip, sizeof(s_cur_zip), "%s", kind == 2 && j ? path : "");
		rbx_lt_free(&s_cur);
		snprintf(s_cur.id, sizeof(s_cur.id), "%s", want);
		if (!j || rbx_lt_parse(&s_cur, j, 1) < 0) {
			if (strcasecmp(want, "rebox"))
				LT_LOG("theme %s: not found or not readable, the default layout", want);
			rbx_lt_defaults(&s_cur);
			snprintf(s_cur.id, sizeof(s_cur.id), "%s", want);   // (not looked for again each frame)
		} else {
			if (kind == 2)
				snprintf(s_cur.dir, sizeof(s_cur.dir), "%s", zdir);
			else
				theme_dir(path, s_cur.dir, sizeof(s_cur.dir));
			LT_LOG("theme %s (%s) in %s: %d texts, %d boxes, %d images, snap %d, systems %d, music \"%s\"", s_cur.id, s_cur.name,
				s_cur.dir, s_cur.ntext, s_cur.nbox, s_cur.nimage, s_cur.obj[RBX_LT_O_SNAP].on, s_cur.systems, s_cur.music);
		}
		free(j);
		s_cur_ok = 1;
		s_gen++;
	}
	return &s_cur;
}
int rbx_lt_gen(void) { rbx_lt(); return s_gen; }
const char *rbx_lt_label(const char *s)
{
	if (!s_cur_ok || !s)
		return NULL;
	for (int i = 0; i < s_cur.nlabel; i++)
		if (!strcmp(s_cur.label_from[i], s))
			return s_cur.label_to[i];
	return NULL;
}

// a zip of files (stored, not compressed): names[i], datas[i], lens[i]; 0 ok
static int zip_write(const char *path, const char *const *names, const unsigned char *const *datas, const uint32_t *lens, int n)
{
	FILE *f = fopen(path, "wb");
	if (!f)
		return -1;
	uint32_t off[8], crc[8], pos = 0;
	unsigned char h[46];
#define LE16(p, v) ((p)[0] = (unsigned char)(v), (p)[1] = (unsigned char)((v) >> 8))
#define LE32(p, v) (LE16(p, v), LE16((p) + 2, (v) >> 16))
	for (int i = 0; i < n && i < 8; i++) {   // the local headers and the data
		const uint16_t nl = (uint16_t)strlen(names[i]);
		crc[i] = (uint32_t)crc32(0L, datas[i], lens[i]);
		off[i] = pos;
		memset(h, 0, 30);
		LE32(h, 0x04034b50u); LE16(h + 4, 10); LE32(h + 14, crc[i]); LE32(h + 18, lens[i]); LE32(h + 22, lens[i]); LE16(h + 26, nl);
		fwrite(h, 1, 30, f);
		fwrite(names[i], 1, nl, f);
		fwrite(datas[i], 1, lens[i], f);
		pos += 30 + nl + lens[i];
	}
	const uint32_t cd = pos;
	for (int i = 0; i < n && i < 8; i++) {   // the central directory
		const uint16_t nl = (uint16_t)strlen(names[i]);
		memset(h, 0, 46);
		LE32(h, 0x02014b50u); LE16(h + 4, 20); LE16(h + 6, 10); LE32(h + 16, crc[i]); LE32(h + 20, lens[i]); LE32(h + 24, lens[i]);
		LE16(h + 28, nl); LE32(h + 42, off[i]);
		fwrite(h, 1, 46, f);
		fwrite(names[i], 1, nl, f);
		pos += 46 + nl;
	}
	memset(h, 0, 22);
	LE32(h, 0x06054b50u); LE16(h + 8, n); LE16(h + 10, n); LE32(h + 12, pos - cd); LE32(h + 16, cd);
	fwrite(h, 1, 22, f);
#undef LE32
#undef LE16
	const int bad = ferror(f);
	fclose(f);
	return bad ? -1 : 0;
}
// (at start) the built-in theme put in the user's folder as themes/rebox.zip when it is not there (an app update with
// no theme file: it is made again), the folder of shared fonts made
void rbx_lt_install(void)
{
	sceIoMkdir(USER_DIR, 0777);
	sceIoMkdir(RBX_DATA_DIR "fonts", 0777);   // (fonts shared by the themes: "font" by its name alone)
	SceIoStat st;
	if (sceIoGetstat(USER_DIR "rebox.zip", &st) >= 0)
		return;
	char *json = read_file(APP_DIR "default/default.json");
	if (!json)
		return;
	static const char manifest[] = "{ \"name\": \"ReBOX\", \"author\": \"ReBOX\", \"version\": 1, \"main\": \"rebox.json\" }\n";
	const char *const names[2] = { "rebox/rebox.json", "rebox/manifest.json" };
	const unsigned char *const datas[2] = { (const unsigned char *)json, (const unsigned char *)manifest };
	const uint32_t lens[2] = { (uint32_t)strlen(json), (uint32_t)(sizeof(manifest) - 1) };
	if (zip_write(USER_DIR "rebox.zip.tmp", names, datas, lens, 2) == 0) {
		sceIoRemove(USER_DIR "rebox.zip");
		sceIoRename(USER_DIR "rebox.zip.tmp", USER_DIR "rebox.zip");
		LT_LOG("theme: the built-in theme written as %s", USER_DIR "rebox.zip");
	} else
		sceIoRemove(USER_DIR "rebox.zip.tmp");
	free(json);
}
#endif
