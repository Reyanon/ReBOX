// The game list's preview (snap/<set>.mp4, .png, .jpg). GPL-2.0-or-later.
#ifndef RBX_FRONTEND_AVSNAP_H
#define RBX_FRONTEND_AVSNAP_H

#include <vita2d.h>

enum { RBX_SNAP_NONE, RBX_SNAP_IMAGE, RBX_SNAP_VIDEO };

void rbx_snap_request(const char *game, const char *parent);   // (NULL: none) what was shown goes at once
vita2d_texture *rbx_snap_frame(void);   // once a frame: the picture to draw, NULL while there is none
int rbx_snap_kind(void);                // what is on the screen: RBX_SNAP_*
int rbx_snap_none(void);                // the game asked for has no snap (it was looked for)
int rbx_snap_got(void);                 // which media it is: RBX_MEDIA_* (ltheme.h), -1 none
float rbx_snap_fade(void);              // how far it has faded in, 0 to 1
// what is looked for (layout themes, ltheme.h RBX_MEDIA_*): the picture's media in their order (the first found shown),
// and the inset's (a second picture, a box art on the first one's corner: looked for only when the first is a video or
// a snap). Taken by the next request
// the media looked for: the snap's (video, snap, and in its place when there is none: box art, marquee), in their order;
// the other pictures read besides it (box art, marquee: objects of their own)
void rbx_snap_media(const int *main, int nmain, const int *extra, int nextra);
vita2d_texture *rbx_snap_extra(int media);   // the box art / marquee read for the game asked for, NULL when none

#endif
