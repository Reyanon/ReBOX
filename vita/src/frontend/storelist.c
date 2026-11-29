// The theme store's list from the GitHub releases (see storelist.h). This file is part of ReBOX. GPL-2.0-or-later.
#include "frontend/storelist.h"
#include "frontend/json.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

static const char *skip_sep(const char *p, const char *e)   // (spaces and the ',' between an array's values)
{
	while (p < e && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r' || *p == ','))
		p++;
	return p;
}

static int ends_with(const char *s, const char *tail)   // (letters' case ignored)
{
	const size_t n = strlen(s), k = strlen(tail);
	if (n < k)
		return 0;
	for (size_t i = 0; i < k; i++)
		if (tolower((unsigned char)s[n - k + i]) != tolower((unsigned char)tail[i]))
			return 0;
	return 1;
}

// a theme's id as a file name: letters, digits, '-', '_', '.', not starting with '.'
static int id_ok(const char *id)
{
	if (!id[0] || id[0] == '.')
		return 0;
	for (const char *p = id; *p; p++)
		if (!isalnum((unsigned char)*p) && *p != '-' && *p != '_' && *p != '.')
			return 0;
	return 1;
}

// the string member key of the object [o, oe) (its own, not one inside its values); 0 if absent
static int member(const char *o, const char *oe, const char *key, char *out, size_t size)
{
	const char *k = rbx_json_key(o, oe, key);
	out[0] = 0;
	return k && rbx_json_str(k, oe, key, out, size);
}

int rbx_store_parse(const char *json, size_t n, rbx_store_item *out, int max)
{
	const char *e = json + n, *p = json;
	while (p < e && (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r'))
		p++;
	if (p >= e || *p != '[')
		return -1;
	int count = 0;
	for (p = skip_sep(p + 1, e); p < e && *p == '{' && count < max; p = skip_sep(p, e)) {
		const char *oe = rbx_json_end(p, e);
		rbx_store_item *it = &out[count];
		char tag[64], name[96];
		const char *dr = rbx_json_value(rbx_json_key(p, oe, "draft"), oe);
		if (member(p, oe, "tag_name", tag, sizeof(tag)) && !strncmp(tag, "theme-", 6) && strlen(tag) < sizeof(it->tag) &&
			!(dr && *dr == 't')) {
			memset(it, 0, sizeof(*it));
			snprintf(it->tag, sizeof(it->tag), "%.*s", (int)sizeof(it->tag) - 1, tag);
			// the assets: the zip (the one named as the tag, else the first) and the picture
			const char *av = rbx_json_value(rbx_json_key(p, oe, "assets"), oe);
			if (av && *av == '[') {
				const char *ae = rbx_json_end(av, oe);
				for (const char *a = skip_sep(av + 1, ae); a < ae && *a == '{'; a = skip_sep(a, ae)) {
					const char *aoe = rbx_json_end(a, ae);
					char an[96], url[256];
					if (member(a, aoe, "name", an, sizeof(an)) && member(a, aoe, "browser_download_url", url, sizeof(url)) &&
						!strncmp(url, "https://", 8) && strlen(url) < sizeof(it->zip) - 1) {
						if (ends_with(an, "_preview.png")) {
							if (!it->png[0])
								snprintf(it->png, sizeof(it->png), "%s", url);
						} else if (ends_with(an, ".zip") && strlen(an) - 4 < sizeof(it->id)) {
							char id[sizeof(it->id)];
							snprintf(id, sizeof(id), "%.*s", (int)(strlen(an) - 4), an);
							if (id_ok(id) && (!it->id[0] || !strcmp(id, tag + 6))) {
								snprintf(it->id, sizeof(it->id), "%s", id);
								snprintf(it->zip, sizeof(it->zip), "%s", url);
							}
						}
					}
					a = aoe;
				}
			}
			// its title: the release's name without "Theme: ", else the id
			member(p, oe, "name", name, sizeof(name));
			const char *t = name;
			if (!strncmp(t, "Theme:", 6))
				t += 6;
			while (*t == ' ')
				t++;
			snprintf(it->title, sizeof(it->title), "%.*s", (int)sizeof(it->title) - 1, *t ? t : it->id);
			{	// (cut inside a letter: that letter dropped)
				const size_t l = strlen(it->title);
				size_t s = l;
				while (s && ((unsigned char)it->title[s - 1] & 0xC0) == 0x80)
					s--;
				if (s && (unsigned char)it->title[s - 1] >= 0xC0) {
					const unsigned lead = (unsigned char)it->title[s - 1];
					const size_t need = lead >= 0xF0 ? 4 : lead >= 0xE0 ? 3 : 2;
					if (l - (s - 1) < need)
						it->title[s - 1] = 0;
				}
			}
			if (it->zip[0])
				count++;
		}
		p = oe;
	}
	return count;
}
