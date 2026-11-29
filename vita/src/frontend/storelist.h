// The theme store's list: the GitHub releases of Reyanon/ReBOX tagged "theme-<id>", each with the theme's zip and its
// picture (<...>_preview.png). Plain C (json.c), so the PC can test it. This file is part of ReBOX. GPL-2.0-or-later.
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
} rbx_store_item;

// the themes of the API's reply (a JSON array of releases), in its order (newest first); drafts and releases without a
// zip left out. -1 when the reply is not a list (an error message, a rate limit)
int rbx_store_parse(const char *json, size_t n, rbx_store_item *out, int max);

#endif
