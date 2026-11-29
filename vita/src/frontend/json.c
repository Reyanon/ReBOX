// The little JSON the GitHub release lists need (moved here from update.c for the theme store). See json.h.
// This file is part of ReBOX. GPL-2.0-or-later.
#include "frontend/json.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

int rbx_json_str(const char *p, const char *e, const char *key, char *out, size_t outsz)
{
	char k[48];
	snprintf(k, sizeof(k), "\"%s\"", key);
	const size_t kl = strlen(k);
	for (const char *q = p; q + kl < e; q++) {
		if (memcmp(q, k, kl))
			continue;
		const char *v = q + kl;
		while (v < e && (*v == ' ' || *v == ':' || *v == '\t' || *v == '\n' || *v == '\r'))
			v++;
		if (v >= e || *v != '"')
			return 0;
		v++;
		size_t n = 0;
		while (v < e && *v != '"') {
			unsigned ch = (unsigned char)*v++;
			if (ch == '\\' && v < e) {
				const char c = *v++;
				ch = c == 'n' ? '\n' : c == 't' ? ' ' : c == 'r' ? '\r' : c == 'b' || c == 'f' ? ' ' : (unsigned char)c;
				if (c == 'u' && v + 4 <= e) {
					char hx[5] = { v[0], v[1], v[2], v[3], 0 };
					const unsigned u = (unsigned)strtoul(hx, NULL, 16);
					v += 4;
					// (UTF-8; the PGF font shows Latin text)
					if (u < 0x80)
						ch = u;
					else {
						char tmp[3];
						int m = 0;
						if (u < 0x800) {
							tmp[m++] = (char)(0xC0 | (u >> 6));
						} else {
							tmp[m++] = (char)(0xE0 | (u >> 12));
							tmp[m++] = (char)(0x80 | ((u >> 6) & 0x3F));
						}
						for (int i = 0; i < m && n + 1 < outsz; i++)
							out[n++] = tmp[i];
						ch = 0x80 | (u & 0x3F);
					}
				}
			}
			if (ch != '\r' && n + 1 < outsz)
				out[n++] = (char)ch;
		}
		out[n] = 0;
		return 1;
	}
	return 0;
}

const char *rbx_json_end(const char *p, const char *e)
{
	int depth = 0, str = 0;
	for (; p < e; p++) {
		if (str) {
			if (*p == '\\')
				p++;
			else if (*p == '"')
				str = 0;
		} else if (*p == '"')
			str = 1;
		else if (*p == '{' || *p == '[')
			depth++;
		else if (*p == '}' || *p == ']') {
			if (--depth == 0)
				return p + 1;
		}
	}
	return e;
}

static const char *skip_ws(const char *p, const char *e)
{
	while (p < e && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r'))
		p++;
	return p;
}

const char *rbx_json_key(const char *p, const char *e, const char *key)
{
	if (p >= e || *p != '{')
		return NULL;
	const size_t kl = strlen(key);
	int depth = 0;
	for (; p < e; p++) {
		if (*p == '"') {   // a string: a member's name when it is at the object's own level and a ':' follows
			const char *s = p + 1, *q = s;
			while (q < e && *q != '"')
				q += *q == '\\' ? 2 : 1;
			if (q >= e)
				return NULL;
			if (depth == 1) {
				const char *c = skip_ws(q + 1, e);
				if (c < e && *c == ':' && (size_t)(q - s) == kl && !memcmp(s, key, kl))
					return p;
			}
			p = q;
		} else if (*p == '{' || *p == '[')
			depth++;
		else if (*p == '}' || *p == ']') {
			if (--depth == 0)
				return NULL;
		}
	}
	return NULL;
}

const char *rbx_json_value(const char *key, const char *e)
{
	if (!key || key >= e || *key != '"')
		return NULL;
	const char *q = key + 1;
	while (q < e && *q != '"')
		q += *q == '\\' ? 2 : 1;
	if (q >= e)
		return NULL;
	q = skip_ws(q + 1, e);
	if (q >= e || *q != ':')
		return NULL;
	q = skip_ws(q + 1, e);
	return q < e ? q : NULL;
}
