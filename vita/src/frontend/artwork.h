// MAME artwork (issue #33): <artwork folder>/<set>/default.lay and the pictures it names, e.g. the Bezel Project's
// MAME pack (Bezel.png, its hole where the game screen goes). Only what a bezel needs: the first view's screens (their
// union is the game picture) and its picture elements, in the view's units. This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_ARTWORK_H
#define RBX_ARTWORK_H

#include <stdint.h>

#define RBX_LAY_IMAGES 4
typedef struct {
	float x0, y0, x1, y1;
} rbx_box;
typedef struct {
	rbx_box view;     // everything in the view (the screen is fitted to it)
	rbx_box screen;   // the screens' union
	int nscreen, nimg;
	struct {
		rbx_box b;
		char file[64];
		int over;   // after the screen in the view: drawn over the game
	} img[RBX_LAY_IMAGES];
} rbx_lay;

// the lay file's text -> its first view. 1 when it has a screen and a picture
int rbx_lay_parse(const char *xml, rbx_lay *lay);
// a w x h RGBA picture made dw x dh (each pixel the average of the ones it covers, colour weighted by alpha);
// malloc'd, NULL when out of memory
uint8_t *rbx_art_scale(const uint8_t *src, int w, int h, int dw, int dh);

#endif
