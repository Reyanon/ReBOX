/*  Find supported games in ROM folders (rbx_games.h). Each folder's file list is read once and sorted
    (trying fopen per game takes seconds on a memory card).
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "rbx_games.h"
#include "rbx_core.h"
#include "rbx.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/stat.h>
#ifdef __vita__
#include <psp2/io/dirent.h>
#include <psp2/kernel/threadmgr.h>
#endif

#define NAME_LEN 24
#define NAME_7Z (NAME_LEN - 1)   // (a name's last byte, after its end: '7' for a set in a .7z archive, else 0)
#define MAX_NAMES 262144   // (a whole MAME set in one folder: 40,848 zips read only the first 8192 at 8192, 280 games found)

typedef struct {
	char (*names)[NAME_LEN];
	int count;
} dir_list;

static int cmp_name(const void *a, const void *b) { return strcmp((const char *)a, (const char *)b); }

/*  The folders' zip names kept in a file (rbx_games_set_cache): the Vita reads a folder of 40,848 zips in ~135 s
    (sceIoDread and newlib's readdir alike), so the list starts from the names read last time and the frontend reads
    the folders again behind it (rbx_games_check_dirs) */
static RBX_KEEP char s_cache_dir[160];
static RBX_KEEP int s_cache_on, s_cache_hit;
void rbx_games_set_cache(const char *dir, int use)
{
	snprintf(s_cache_dir, sizeof(s_cache_dir), "%s", dir ? dir : "");
	s_cache_on = use && s_cache_dir[0];
	s_cache_hit = 0;
}
int rbx_games_cache_used(void) { return s_cache_hit; }

static void cache_path(const char *dir, char *out, size_t n)
{
	uint32_t h = 2166136261u;
	for (const char *c = dir; *c; c++)
		h = (h ^ (uint8_t)*c) * 16777619u;
	snprintf(out, n, "%sroms_%08x.bin", s_cache_dir, (unsigned)h);
}

static int cache_load(const char *dir, dir_list *out)
{
	char cp[200];
	cache_path(dir, cp, sizeof(cp));
	FILE *f = fopen(cp, "rb");
	if (!f)
		return -1;
	char magic[4];
	int32_t n = 0;
	int ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, "RBXR", 4) && fread(&n, 4, 1, f) == 1 && n >= 0 && n <= MAX_NAMES;
	if (ok && n) {
		out->names = (char (*)[NAME_LEN])malloc((size_t)n * NAME_LEN);
		ok = out->names && fread(out->names, NAME_LEN, (size_t)n, f) == (size_t)n;
		if (ok)
			out->count = n;
		else {
			free(out->names);
			out->names = NULL;
		}
	}
	fclose(f);
	return ok ? 0 : -1;
}

static void cache_save(const char *dir, const dir_list *l)
{
	if (!s_cache_dir[0])
		return;
	char cp[200], tmp[210];
	cache_path(dir, cp, sizeof(cp));
	static RBX_KEEP unsigned seq;   // (two threads may write it: the list's Refresh and the check behind the list)
	snprintf(tmp, sizeof(tmp), "%s.%u.tmp", cp, __atomic_add_fetch(&seq, 1, __ATOMIC_RELAXED));
	FILE *f = fopen(tmp, "wb");
	if (!f)
		return;
	const int32_t n = l->count;
	int ok = fwrite("RBXR", 1, 4, f) == 4 && fwrite(&n, 4, 1, f) == 1 &&
	         (!n || fwrite(l->names, NAME_LEN, (size_t)n, f) == (size_t)n);
	ok = fclose(f) == 0 && ok;
	remove(cp);
	if (!ok || rename(tmp, cp) != 0)
		remove(tmp);
}

/*  A merged set's clones (issue #31, 12-03: a first start of about 20 minutes, a parent's zip opened for its clones one
    after the other): the list takes a clone whose parent's zip is there at once; the check behind the list
    (rbx_games_merged_verify) opens each parent's zip once and keeps the clones not in it in merged_<folder>.bin, which
    the next lists use. The file is made again when a ROM folder's zips change. Without a cache folder (the PC harness)
    the zips are looked in during the scan as before */
static RBX_KEEP volatile int s_merged_pending;   // (the last scan took merged clones unchecked: the check behind the list does it)
static void merged_path(const char *dir, char *out, size_t n)
{
	uint32_t h = 2166136261u;
	for (const char *c = dir; *c; c++)
		h = (h ^ (uint8_t)*c) * 16777619u;
	snprintf(out, n, "%smerged_%08x.bin", s_cache_dir, (unsigned)h);
}
// the clones a merged folder does not hold, as kept (sorted): -1 none kept
static int merged_load(const char *dir, dir_list *out)
{
	out->names = NULL;
	out->count = 0;
	char mp[200];
	merged_path(dir, mp, sizeof(mp));
	FILE *f = fopen(mp, "rb");
	if (!f)
		return -1;
	char magic[4];
	int32_t n = 0;
	int ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, "RBXM", 4) && fread(&n, 4, 1, f) == 1 && n >= 0 && n <= MAX_NAMES;
	if (ok && n) {
		out->names = (char (*)[NAME_LEN])malloc((size_t)n * NAME_LEN);
		ok = out->names && fread(out->names, NAME_LEN, (size_t)n, f) == (size_t)n;
		if (ok)
			out->count = n;
		else {
			free(out->names);
			out->names = NULL;
		}
	}
	fclose(f);
	return ok ? 0 : -1;
}
static void merged_save(const char *dir, const dir_list *l)
{
	char mp[200], tmp[210];
	merged_path(dir, mp, sizeof(mp));
	snprintf(tmp, sizeof(tmp), "%s.tmp", mp);
	FILE *f = fopen(tmp, "wb");
	if (!f)
		return;
	const int32_t n = l->count;
	int ok = fwrite("RBXM", 1, 4, f) == 4 && fwrite(&n, 4, 1, f) == 1 &&
	         (!n || fwrite(l->names, NAME_LEN, (size_t)n, f) == (size_t)n);
	ok = fclose(f) == 0 && ok;
	remove(mp);
	if (!ok || rename(tmp, mp) != 0)
		remove(tmp);
}
int rbx_games_merged_pending(void) { return s_merged_pending; }

static RBX_KEEP int (*s_prog)(int stage, int done, int total);
static RBX_KEEP int s_cancel;   // (the callback asked to stop)
void rbx_games_set_progress(int (*cb)(int stage, int done, int total)) { s_prog = cb; }
static void prog(int stage, int done, int total)
{
	if (s_prog && !s_cancel && s_prog(stage, done, total))
		s_cancel = 1;
}
// the folder's zip count when it was last read (the cache's header), 0 unknown
static int cache_count(const char *dir)
{
	char cp[200];
	cache_path(dir, cp, sizeof(cp));
	FILE *f = fopen(cp, "rb");
	if (!f)
		return 0;
	char magic[4];
	int32_t n = 0;
	const int ok = fread(magic, 1, 4, f) == 4 && !memcmp(magic, "RBXR", 4) && fread(&n, 4, 1, f) == 1 && n >= 0;
	fclose(f);
	return ok ? n : 0;
}

static RBX_KEEP volatile int s_check_pause;   // (rbx_games_check_pause: others reading the card)
void rbx_games_check_pause(int on) { __atomic_add_fetch(&s_check_pause, on ? 1 : -1, __ATOMIC_ACQ_REL); }

// the folder's zip names, read now, sorted. gentle: a short rest every 64 names (the check behind the list: reading a
// folder of 40,848 names took the card from the rest, a theme's 6 MB music took 28 s to read meanwhile)
static void list_dir(const char *path, dir_list *out, int gentle)
{
	(void)gentle;
	out->names = NULL;
	out->count = 0;
	struct stat st;   // (stat first: some missing devices pass opendir and hang in readdir)
	if (stat(path, &st) != 0 || !S_ISDIR(st.st_mode))
		return;
	int cap = 0;
	const int expect = !gentle && s_prog ? cache_count(path) : 0;
	unsigned entries = 0;
#ifdef __vita__
	static RBX_KEEP SceIoDirent de;   // (the Vita's own calls: no faster than newlib's readdir, but no stat of each name)
	const SceUID d = sceIoDopen(path);
	if (d < 0)
		return;
	unsigned seen = 0;
	while (sceIoDread(d, &de) > 0) {
		const char *n = de.d_name;
		if (gentle && !(++seen & 63))
			sceKernelDelayThread(2000);
		while (gentle && __atomic_load_n(&s_check_pause, __ATOMIC_ACQUIRE) > 0)   // (a theme's files, its music, a game)
			sceKernelDelayThread(20000);
#else
	DIR *d = opendir(path);
	if (!d)
		return;
	struct dirent *e;
	while ((e = readdir(d)) != NULL) {
		const char *n = e->d_name;
#endif
		if (!gentle && s_prog && !(++entries & 127)) {
			prog(0, out->count, expect);
			if (s_cancel)
				break;
		}
		const size_t len = strlen(n);
		if (len < 4)
			continue;
		const char *ext = n + len - 4;
		const int is7z = ext[1] == '.' && ext[2] == '7' && (ext[3] | 0x20) == 'z';   // (set.7z as set.zip)
		const size_t base = len - (is7z ? 3 : 4);
		if (!is7z && !(ext[0] == '.' && (ext[1] | 0x20) == 'z' && (ext[2] | 0x20) == 'i' && (ext[3] | 0x20) == 'p'))
			continue;
		if (!base || base >= (size_t)(is7z ? NAME_7Z : NAME_LEN))
			continue;
		if (out->count == cap) {
			if (cap >= MAX_NAMES)
				break;
			cap = cap ? cap * 2 : 64;
			void *p = realloc(out->names, (size_t)cap * NAME_LEN);
			if (!p)
				break;
			out->names = (char (*)[NAME_LEN])p;
		}
		char *dst = out->names[out->count++];
		memset(dst, 0, NAME_LEN);
		for (size_t i = 0; i < base; i++)
			dst[i] = (n[i] >= 'A' && n[i] <= 'Z') ? (char)(n[i] | 0x20) : n[i];
		if (is7z)
			dst[NAME_7Z] = '7';
	}
#ifdef __vita__
	sceIoDclose(d);
#else
	closedir(d);
#endif
	if (out->count)
		qsort(out->names, out->count, NAME_LEN, cmp_name);
}

// the names from the cache when it is on and has them, else the folder read now (and kept)
static void read_dir(const char *path, dir_list *out)
{
	out->names = NULL;
	out->count = 0;
	if (s_cache_on && cache_load(path, out) == 0) {
		s_cache_hit = 1;
		return;
	}
	list_dir(path, out, 0);
	if (!s_cancel)   // (a cancelled read is not the folder)
		cache_save(path, out);
}

int rbx_games_check_dirs(const char *const *dirs, int ndirs)
{
	int changed = 0;
	for (int i = 0; i < ndirs; i++) {
		dir_list now, kept = { NULL, 0 };
		list_dir(dirs[i], &now, 1);
		if (cache_load(dirs[i], &kept) != 0 || kept.count != now.count ||
		    (now.count && memcmp(kept.names, now.names, (size_t)now.count * NAME_LEN))) {
			cache_save(dirs[i], &now);
			char mp[200];   // (a merged folder's clones looked for again)
			merged_path(dirs[i], mp, sizeof(mp));
			remove(mp);
			changed = 1;
		}
		free(now.names);
		free(kept.names);
	}
	return changed;
}

// the set's name in the list: NULL when missing
static const char *found(const dir_list *l, const char *set)
{
	char key[NAME_LEN];
	snprintf(key, sizeof(key), "%s", set);
	return l->count ? (const char *)bsearch(key, l->names, l->count, NAME_LEN, cmp_name) : NULL;
}
static int has(const dir_list *l, const char *set) { return found(l, set) != NULL; }

// a name found in the list is there only as a .7z (set.zip and set.7z both there: the zip; the two sort together)
static int only_7z(const dir_list *l, const char *f)
{
	const char (*e)[NAME_LEN] = (const char (*)[NAME_LEN])f;
	while (e > l->names && !strcmp(e[-1], f))
		e--;
	for (; e < l->names + l->count && !strcmp(*e, f); e++)
		if ((*e)[NAME_7Z] != '7')
			return 0;
	return 1;
}

// a set's archive in a folder: set.zip, or set.7z when only that is there (stat: rbx_games_find)
static int archive_path(const char *dir, const char *set, char *out, int n)
{
	struct stat st;
	snprintf(out, n, "%s%s.zip", dir, set);
	if (stat(out, &st) == 0)
		return 1;
	snprintf(out, n, "%s%s.7z", dir, set);
	if (stat(out, &st) == 0)
		return 1;
	out[0] = 0;
	return 0;
}

static int find_zip(const char *const *dirs, const dir_list *lists, int ndirs, int first, const char *set, char *out, int n)
{
	for (int k = 0; k < ndirs; k++) {
		const int i = (first + k) % ndirs;
		const char *f = found(&lists[i], set);
		if (f) {
			snprintf(out, n, "%s%s.%s", dirs[i], set, only_7z(&lists[i], f) ? "7z" : "zip");
			return i;
		}
	}
	out[0] = 0;
	return -1;
}

// the tab of a game in the list, its order: the modules' groups (core.c rbx_game_group_order)
static int tab_group(int g) { return rbx_game_group_order(g); }

// the sort's keys of each game, found once before the sort (each lookup walks the boards' tables: the comparisons
// took 84% of the scan, 1.2 s of the Vita's start)
static RBX_KEEP int *s_key_group;
static RBX_KEEP const char **s_key_title;
static int cmp_found(const void *a, const void *b)
{
	const rbx_game_found *x = (const rbx_game_found *)a, *y = (const rbx_game_found *)b;
	int bx = s_key_group ? s_key_group[x->game] : tab_group(x->game), by = s_key_group ? s_key_group[y->game] : tab_group(y->game);
	if (bx != by)
		return bx < by ? -1 : 1;
	// within a tab: by game title, then table order
	int t = strcasecmp(s_key_title ? s_key_title[x->game] : rbx_game_title(x->game),
	                   s_key_title ? s_key_title[y->game] : rbx_game_title(y->game));
	return t ? t : x->game - y->game;
}

// one set by its name, its zip (and its parent's) looked up by name in the folders, no folder read: 0 = found
int rbx_games_find(const char *const *dirs, int ndirs, const char *set, rbx_game_found *out)
{
	int g = 0;
	while (g < rbx_game_count() && strcmp(rbx_game_set(g), set))
		g++;
	if (g >= rbx_game_count())
		return -1;
	memset(out, 0, sizeof(*out));
	out->game = g;
	out->supported = !(rbx_game_flags(g) & RBX_GF_UNSUPPORTED);
	const char *p = rbx_game_parent(g);
	for (int i = 0; i < ndirs; i++) {
		if (!archive_path(dirs[i], set, out->zip, sizeof(out->zip)))
			continue;
		out->present = 1;
		for (int k = 0; p && k < ndirs; k++)
			if (archive_path(dirs[(i + k) % ndirs], p, out->parent, sizeof(out->parent)))
				break;
		return 0;
	}
	for (int i = 0; p && i < ndirs; i++) {   // (a merged set, issue #31: the clone's ROMs in its parent's zip)
		if (archive_path(dirs[i], p, out->parent, sizeof(out->parent)) && rbx_game_in_merged_zip(g, out->parent)) {
			snprintf(out->zip, sizeof(out->zip), "%s", out->parent);
			out->present = 1;
			return 0;
		}
	}
	out->parent[0] = 0;
	out->zip[0] = 0;
	return -1;
}

int rbx_games_scan(const char *const *dirs, int ndirs, rbx_game_found *out, int max, int *npresent)
{
	dir_list one, *lists = ndirs > 1 ? (dir_list *)calloc((size_t)ndirs, sizeof(dir_list)) : &one;   // (any number of folders)
	if (!lists) {
		lists = &one;
		ndirs = 1;
	}
	s_cancel = 0;
	for (int i = 0; i < ndirs && !s_cancel; i++)
		read_dir(dirs[i], &lists[i]);
	int n = 0, present = 0, clone_zips = 0;
	for (int g = 0; g < rbx_game_count() && n < max && !s_cancel; g++) {
		if (s_prog && !(g & 255))
			prog(1, g, rbx_game_count());
		// (a game of a board not emulated (yet) is listed too, unplayable: the list shows every game of the modules)
		rbx_game_found *f = &out[n++];
		const int d = find_zip(dirs, lists, ndirs, 0, rbx_game_set(g), f->zip, sizeof(f->zip));
		f->game = g;
		f->parent[0] = 0;
		f->present = d >= 0;
		f->supported = !(rbx_game_flags(g) & RBX_GF_UNSUPPORTED);
		if (d < 0)
			continue;
		present++;
		const char *p = rbx_game_parent(g);
		if (p) {
			find_zip(dirs, lists, ndirs, d, p, f->parent, sizeof(f->parent));
			clone_zips++;
		}
	}
	// a merged set (issue #31): the clones' ROMs are in their parents' zips. Only then are the parents' zips opened
	// (each a read of the card: not for the other sets, where the clones have zips). Merged when no clone has a zip of
	// its own, or (a merged set with a few clone zips among its files, issue #31 again 12-02) when most of a sample of
	// clones without a zip, each of another parent, are found in their parent's zip
	int merged = !clone_zips;
	if (!merged) {
		int tried = 0, hits = 0;
		const char *lastp = NULL;
		char pz[sizeof(out[0].parent)];
		for (int i = 0; i < n && tried < 16 && !s_cancel; i++) {
			const char *p = rbx_game_parent(out[i].game);
			if (out[i].present || !p || (lastp && !strcmp(lastp, p)) || find_zip(dirs, lists, ndirs, 0, p, pz, sizeof(pz)) < 0)
				continue;
			lastp = p;
			tried++;
			hits += rbx_game_in_merged_zip(out[i].game, pz) != 0;
		}
		merged = tried >= 3 && hits * 2 > tried;
		rbx_log("games: %d clone zips, merged sample %d / %d%s", clone_zips, hits, tried, merged ? ": merged set" : "");
	}
	// (with a cache folder: the clones the check behind the list found missing, else every clone of a parent there,
	// checked behind the list)
	const int trust = merged && s_cache_dir[0] && ndirs > 0;
	dir_list miss = { NULL, 0 };
	s_merged_pending = trust && merged_load(dirs[0], &miss) != 0;
	if (trust)
		rbx_log("games: merged set, clones %s", s_merged_pending ? "taken unchecked (checked behind the list)" : "as checked before");
	for (int i = 0; i < n && merged && !s_cancel; i++) {
		if (s_prog && !(i & 63))
			prog(2, i, n);
		rbx_game_found *f = &out[i];
		const char *p = rbx_game_parent(f->game);
		if (f->present || !p || find_zip(dirs, lists, ndirs, 0, p, f->parent, sizeof(f->parent)) < 0) {
			if (!f->present)
				f->parent[0] = 0;
			continue;
		}
		if (trust ? !has(&miss, rbx_game_set(f->game)) : rbx_game_in_merged_zip(f->game, f->parent)) {
			snprintf(f->zip, sizeof(f->zip), "%s", f->parent);
			f->present = 1;
			present++;
		} else
			f->parent[0] = 0;
	}
	free(miss.names);
	if (n < rbx_game_count())   // (the table outgrew max: the last modules' games left out)
		rbx_log("games: %d of %d listed (RBX_GAMES_MAX)", n, rbx_game_count());
	for (int i = 0; i < ndirs; i++)
		free(lists[i].names);
	if (lists != &one)
		free(lists);
	if (s_cancel) {
		s_cancel = 0;
		return -2;
	}
	{
		const int gc = rbx_game_count();
		s_key_group = (int *)malloc(sizeof(int) * (size_t)(gc > 0 ? gc : 1));
		s_key_title = (const char **)malloc(sizeof(char *) * (size_t)(gc > 0 ? gc : 1));
		if (s_key_group && s_key_title)
			for (int i = 0; i < n; i++) {
				s_key_group[out[i].game] = tab_group(out[i].game);
				s_key_title[out[i].game] = rbx_game_title(out[i].game);
			}
		else {
			free(s_key_group);
			free(s_key_title);
			s_key_group = NULL;
			s_key_title = NULL;
		}
		qsort(out, (size_t)n, sizeof(out[0]), cmp_found);
		free(s_key_group);
		free(s_key_title);
		s_key_group = NULL;
		s_key_title = NULL;
	}
	if (npresent)
		*npresent = present;
	return n;
}

// (rbx_games.h) the clones of the parents' zips, each zip opened once (the clones ordered by their parent), gently
static int cmp_by_parent(const void *a, const void *b)
{
	const int x = *(const int *)a, y = *(const int *)b;
	const int c = strcmp(rbx_game_parent(x), rbx_game_parent(y));
	return c ? c : x - y;
}
int rbx_games_merged_verify(const char *const *dirs, int ndirs)
{
	if (!s_merged_pending || ndirs < 1 || !s_cache_dir[0])
		return -1;
	dir_list *lists = (dir_list *)calloc((size_t)ndirs, sizeof(dir_list));
	const int gc = rbx_game_count();
	int *cl = (int *)malloc(sizeof(int) * (size_t)(gc > 0 ? gc : 1));
	dir_list miss = { NULL, 0 };
	int ncl = 0, cap = 0, ok = lists && cl;
	for (int i = 0; ok && i < ndirs; i++)
		if (cache_load(dirs[i], &lists[i]) != 0)
			ok = 0;
	char z[sizeof(((rbx_game_found *)0)->zip)];
	for (int g = 0; ok && g < gc; g++) {   // (the clones without a zip of their own, their parent's there)
		const char *p = rbx_game_parent(g);
		if (p && find_zip(dirs, lists, ndirs, 0, rbx_game_set(g), z, sizeof(z)) < 0 &&
		    find_zip(dirs, lists, ndirs, 0, p, z, sizeof(z)) >= 0)
			cl[ncl++] = g;
	}
	if (ok)
		qsort(cl, (size_t)ncl, sizeof(int), cmp_by_parent);
	const char *lastp = NULL;
	for (int k = 0; ok && k < ncl; k++) {
		const int g = cl[k];
		const char *p = rbx_game_parent(g);
#ifdef __vita__
		if (!lastp || strcmp(lastp, p)) {   // (a rest at each zip; none while the card is someone else's)
			sceKernelDelayThread(2000);
			while (__atomic_load_n(&s_check_pause, __ATOMIC_ACQUIRE) > 0)
				sceKernelDelayThread(20000);
		}
#endif
		lastp = p;
		find_zip(dirs, lists, ndirs, 0, p, z, sizeof(z));
		if (rbx_game_in_merged_zip(g, z))
			continue;
		if (miss.count == cap) {
			cap = cap ? cap * 2 : 64;
			void *q = realloc(miss.names, (size_t)cap * NAME_LEN);
			if (!q) {
				ok = 0;
				break;
			}
			miss.names = (char (*)[NAME_LEN])q;
		}
		memset(miss.names[miss.count], 0, NAME_LEN);
		snprintf(miss.names[miss.count++], NAME_LEN, "%s", rbx_game_set(g));
	}
	if (ok) {
		if (miss.count)
			qsort(miss.names, (size_t)miss.count, NAME_LEN, cmp_name);
		merged_save(dirs[0], &miss);
		s_merged_pending = 0;
		rbx_log("games: merged set checked behind the list: %d clones, %d not in their parents' zips", ncl, miss.count);
	}
	const int r = ok ? miss.count > 0 : -1;
	for (int i = 0; lists && i < ndirs; i++)
		free(lists[i].names);
	free(lists);
	free(cl);
	free(miss.names);
	return r;
}
