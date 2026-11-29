// The game list's music (layout themes: "music", a WAV file played in a loop). GPL-2.0-or-later.
#ifndef RBX_FRONTEND_BGM_H
#define RBX_FRONTEND_BGM_H

// once a list frame: the file to play (NULL or "": none), its volume in percent, and whether it is held silent now (a
// preview video is playing its own sound). The same file again goes on where it was; another one starts from its start
void rbx_bgm_set(const char *path, int volume, int hold);
void rbx_bgm_stop(void);   // (the list is left: a game starts) the music stops and its memory is freed

#endif
