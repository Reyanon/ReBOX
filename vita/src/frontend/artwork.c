// MAME artwork layouts (see artwork.h). The layout format is MAME's (src/emu/rendlay.cpp, BSD-3-Clause); this reads the
// little of it a bezel uses. This file is part of ReBOX. GPL-2.0-or-later.
#include "frontend/artwork.h"

#include <stdlib.h>
#include <string.h>

// the value of attribute name in the tag starting at t (up to its '>'), copied to out. 0 when it has none
static int attr(const char *t, const char *name, char *out, int size)
{
	const size_t nl = strlen(name);
	const char *e = strchr(t, '>');
	for (const char *p = t; p && (!e || p < e); p++) {
		if (strncmp(p, name, nl) || (p[-1] != ' ' && p[-1] != '\t' && p[-1] != '\n' && p[-1] != '\r'))
			continue;
		const char *q = p + nl;
		while (*q == ' ')
			q++;
		if (*q != '=')
			continue;
		q++;
		while (*q == ' ')
			q++;
		const char quote = *q;
		if (quote != '"' && quote != '\'')
			continue;
		q++;
		int n = 0;
		while (*q && *q != quote && n < size - 1)
			out[n++] = *q++;
		out[n] = 0;
		return 1;
	}
	return 0;
}

static float fattr(const char *t, const char *name, float def)
{
	char v[32];
	return attr(t, name, v, sizeof(v)) ? (float)atof(v) : def;
}

// <bounds left= top= right= bottom= /> or <bounds x= y= width= height= />
static void bounds(const char *t, rbx_box *b)
{
	char v[32];
	if (attr(t, "x", v, sizeof(v)) || attr(t, "width", v, sizeof(v))) {
		b->x0 = fattr(t, "x", 0.0f);
		b->y0 = fattr(t, "y", 0.0f);
		b->x1 = b->x0 + fattr(t, "width", 1.0f);
		b->y1 = b->y0 + fattr(t, "height", 1.0f);
	} else {
		b->x0 = fattr(t, "left", 0.0f);
		b->y0 = fattr(t, "top", 0.0f);
		b->x1 = fattr(t, "right", 1.0f);
		b->y1 = fattr(t, "bottom", 1.0f);
	}
}

static void join(rbx_box *u, const rbx_box *b, int first)
{
	if (first) {
		*u = *b;
		return;
	}
	if (b->x0 < u->x0) u->x0 = b->x0;
	if (b->y0 < u->y0) u->y0 = b->y0;
	if (b->x1 > u->x1) u->x1 = b->x1;
	if (b->y1 > u->y1) u->y1 = b->y1;
}

// the next tag at or after p ('<' of it), comments skipped; NULL at the end
static const char *next_tag(const char *p)
{
	while ((p = strchr(p, '<'))) {
		if (!strncmp(p, "<!--", 4)) {
			const char *e = strstr(p, "-->");
			if (!e)
				return NULL;
			p = e + 3;
			continue;
		}
		return p;
	}
	return NULL;
}

static int is_tag(const char *t, const char *name)
{
	const size_t l = strlen(name);
	return !strncmp(t + 1, name, l) && (t[1 + l] == ' ' || t[1 + l] == '>' || t[1 + l] == '/' || t[1 + l] == '\t' ||
		t[1 + l] == '\r' || t[1 + l] == '\n');
}

// the picture file of element name (its <image file=...>), "" when it has none
static void element_image(const char *xml, const char *name, char *file, int size)
{
	file[0] = 0;
	for (const char *t = next_tag(xml); t; t = next_tag(t + 1)) {
		if (is_tag(t, "view"))
			break;
		char n[64];
		if (!is_tag(t, "element") || !attr(t, "name", n, sizeof(n)) || strcmp(n, name))
			continue;
		for (const char *u = next_tag(t + 1); u && !is_tag(u, "/element"); u = next_tag(u + 1))
			if (is_tag(u, "image") && attr(u, "file", file, size))
				return;
		return;
	}
}

int rbx_lay_parse(const char *xml, rbx_lay *lay)
{
	memset(lay, 0, sizeof(*lay));
	const char *v = NULL;
	for (const char *t = next_tag(xml); t; t = next_tag(t + 1))
		if (is_tag(t, "view")) {
			v = t;
			break;
		}
	if (!v)
		return 0;
	int items = 0;
	for (const char *t = next_tag(v + 1); t && !is_tag(t, "/view"); t = next_tag(t + 1)) {
		// a screen, an element (version 2), or a version 1 bezel / backdrop / overlay / cpanel / marquee
		const int scr = is_tag(t, "screen");
		char ref[64] = "";
		if (!scr && !(is_tag(t, "element") && attr(t, "ref", ref, sizeof(ref))) &&
			!((is_tag(t, "bezel") || is_tag(t, "backdrop") || is_tag(t, "overlay") || is_tag(t, "cpanel") ||
			is_tag(t, "marquee")) && attr(t, "element", ref, sizeof(ref))))
			continue;
		rbx_box b = { 0.0f, 0.0f, 1.0f, 1.0f };
		const char *e = strchr(t, '>');
		if (e && e[-1] != '/')   // (its <bounds> inside)
			for (const char *u = next_tag(e); u && u[1] != '/'; u = next_tag(u + 1))
				if (is_tag(u, "bounds")) {
					bounds(u, &b);
					break;
				}
		join(&lay->view, &b, !items++);
		if (scr) {
			join(&lay->screen, &b, !lay->nscreen++);
			continue;
		}
		if (lay->nimg == RBX_LAY_IMAGES)
			continue;
		char file[64];
		element_image(xml, ref, file, sizeof(file));
		if (!file[0])
			continue;
		lay->img[lay->nimg].b = b;
		strcpy(lay->img[lay->nimg].file, file);
		lay->img[lay->nimg].over = lay->nscreen > 0;
		lay->nimg++;
	}
	return lay->nscreen && lay->nimg && lay->view.x1 > lay->view.x0 && lay->view.y1 > lay->view.y0 &&
		lay->screen.x1 > lay->screen.x0 && lay->screen.y1 > lay->screen.y0;
}

uint8_t *rbx_art_scale(const uint8_t *src, int w, int h, int dw, int dh)
{
	if (w <= 0 || h <= 0 || dw <= 0 || dh <= 0)
		return NULL;
	uint8_t *d = (uint8_t *)malloc((size_t)dw * dh * 4);
	if (!d)
		return NULL;
	for (int y = 0; y < dh; y++) {
		int y0 = (int)((int64_t)y * h / dh), y1 = (int)((int64_t)(y + 1) * h / dh);
		if (y1 <= y0)
			y1 = y0 + 1;
		for (int x = 0; x < dw; x++) {
			int x0 = (int)((int64_t)x * w / dw), x1 = (int)((int64_t)(x + 1) * w / dw);
			if (x1 <= x0)
				x1 = x0 + 1;
			uint32_t r = 0, g = 0, b = 0, a = 0, n = 0;
			for (int sy = y0; sy < y1; sy++) {
				const uint8_t *s = src + ((size_t)sy * w + x0) * 4;
				for (int sx = x0; sx < x1; sx++, s += 4) {
					r += s[0] * s[3];
					g += s[1] * s[3];
					b += s[2] * s[3];
					a += s[3];
					n++;
				}
			}
			uint8_t *o = d + ((size_t)y * dw + x) * 4;
			if (a) {
				o[0] = (uint8_t)(r / a);
				o[1] = (uint8_t)(g / a);
				o[2] = (uint8_t)(b / a);
			} else
				o[0] = o[1] = o[2] = 0;
			o[3] = (uint8_t)(a / n);
		}
	}
	return d;
}
