// The theme store's list: the GitHub release of Reyanon/ReBOX tagged "theme" (all the themes: <id>.zip and
// <id>_preview.png each, their author, oldest version and description in the release text's "rebox-themes" comment, one
// JSON object a line), and the older releases tagged "theme-<id>", one theme each. Plain C (json.c), so the PC can test it. This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_FRONTEND_STORELIST_H
#define RBX_FRONTEND_STORELIST_H

#include <stddef.h>

#define RBX_STORE_MAX 100   // (one page of the API's list: per_page=100)

typedef struct {
	char tag[48];     // "theme-pandora" (the cached picture's name)
	char title[64];   // the release's name without "Theme: "
	char id[48];      // the zip's name without ".zip": the file in ux0:data/rebox/themes/
	char zip[256];    // its download URL
	char png[256];    // the preview's download URL ("" none)
	char author[48];  // who made it ("" not known)
	char minver[16];  // the oldest ReBOX it works on, "v0.19.1" ("" not known)
	char desc[640];   // what it looks like ("" none)
	unsigned size;    // the zip's bytes
	char date[24];    // when it was published, "2026-12-03T04:19:01Z" (the list's order: newest first)
} rbx_store_item;

// the themes of the API's reply (a JSON array of releases), newest first (their dates); drafts and releases without a
// zip left out. -1 when the reply is not a list (an error message, a rate limit)
int rbx_store_parse(const char *json, size_t n, rbx_store_item *out, int max);

#endif
