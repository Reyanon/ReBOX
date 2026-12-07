/*  Find supported games in ROM folders (shared by the Vita and PSP frontends).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_GAMES_H
#define RBX_GAMES_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	int game;          // rbx_game_* index
	char zip[160];     // <set>.zip path
	char parent[160];  // parent zip path for clones (empty if not found)
	int present;       // ROM zip exists (if not, zip is empty: greyed out in the list)
	int supported;     // board runs on this platform
} rbx_game_found;

// Fill out with all games in board order (table order), look up "<set>.zip" in dirs (first folder found, names
// case-insensitive). Up to 16 folders. *npresent = games with ROMs
#define RBX_GAMES_MAX 16384   // (1179 sets on 11-03: the list cut the last boards at 1024; 4117 on 11-09 cut at 4096; 12-05: 8029 sets + the boards not ported yet cut at 8192)
int rbx_games_scan(const char *const *dirs, int ndirs, rbx_game_found *out, int max, int *npresent);
// the folders' zip names kept in files in dir (made by every folder read); use: rbx_games_scan takes the names from them
// when there (a folder of 40,848 zips takes ~135 s to read on the Vita), else reads the folder
void rbx_games_set_cache(const char *dir, int use);
// a folder's names came from the cache in the scans since rbx_games_set_cache
int rbx_games_cache_used(void);
// the folders read now and their kept names brought up to date (any thread; the list's own scan not running): 1 = a
// folder's zips changed (rbx_games_scan with the cache gives the new list)
int rbx_games_check_dirs(const char *const *dirs, int ndirs);
// that check waits while on (counted: each on has its off): the card is someone else's for a while (a theme's files
// put out, its music read, a game running; reading a folder of 40,848 names slowed them to minutes)
void rbx_games_check_pause(int on);
// a merged set's clones (issue #31): the last scan took them from their parents' zips unchecked (1); then
// rbx_games_merged_verify (the check behind the list) opens each parent's zip once, keeps the clones not in it for the
// next scans and returns 1 when there were any (the list made again), 0 none, -1 nothing done
int rbx_games_merged_pending(void);
int rbx_games_merged_verify(const char *const *dirs, int ndirs);
// progress of the list's scans (not the check behind the list): cb(stage, done, total) now and then; stage 0 a ROM
// folder read (done: zips seen; total: the folder's last count, 0 unknown), 1 the games checked, 2 merged parents'
// zips opened. NULL: none
// the callback returns nonzero to cancel the scan: rbx_games_scan then returns -2 (out partly written, no cache saved)
void rbx_games_set_progress(int (*cb)(int stage, int done, int total));
// one set by its name (the dev loop's switchtest / rbx_game): its zip and parent's looked up directly, no folder read
// (a whole MAME set in roms/ took ~16 s to list). 0 = found and present
int rbx_games_find(const char *const *dirs, int ndirs, const char *set, rbx_game_found *out);
// (the tabs: rbx_core.h rbx_game_group)

#ifdef __cplusplus
}
#endif

#endif
