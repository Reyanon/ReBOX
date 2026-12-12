// The games' ratings: see ratings.h. This file is part of ReBOX. GPL-2.0-or-later.
#include "frontend/ratings.h"
#include "frontend/settings.h"
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RATINGS_MAX_BYTES (1 << 20)

typedef struct {
	const char *set;
	unsigned char half;
} rating;

static char *s_text;          // the file (the sets point into it)
static rating *s_r;
static int s_n;
static SceDateTime s_mtime;
static char s_from[64];

static int cmp_rating(const void *a, const void *b)
{
	return strcmp(((const rating *)a)->set, ((const rating *)b)->set);
}

static char *read_all(const char *path, SceDateTime *mt);

// the user's own ratings (sorted by set; half 0: no rating, over the file's)
#define MY_PATH RBX_DATA_DIR "my_ratings.txt"
typedef struct {
	char set[32];
	unsigned char half;
} my_rating;
static my_rating *s_my;
static int s_my_n, s_my_cap, s_my_loaded;

static int cmp_my(const void *a, const void *b)
{
	return strcmp(((const my_rating *)a)->set, ((const my_rating *)b)->set);
}
static my_rating *my_find(const char *set)
{
	if (!s_my_n)
		return NULL;
	my_rating key;
	strncpy(key.set, set, sizeof(key.set) - 1);
	key.set[sizeof(key.set) - 1] = 0;
	return (my_rating *)bsearch(&key, s_my, (size_t)s_my_n, sizeof(my_rating), cmp_my);
}
static int my_add(const char *set, int half)
{
	if (strlen(set) >= sizeof(s_my[0].set) || half < 0 || half > 10)
		return 0;
	if (s_my_n == s_my_cap) {
		const int cap = s_my_cap ? s_my_cap * 2 : 64;
		my_rating *m = (my_rating *)realloc(s_my, sizeof(my_rating) * (size_t)cap);
		if (!m)
			return 0;
		s_my = m;
		s_my_cap = cap;
	}
	strcpy(s_my[s_my_n].set, set);
	s_my[s_my_n].half = (unsigned char)half;
	s_my_n++;
	return 1;
}
static void my_load(void)
{
	s_my_loaded = 1;
	SceDateTime mt;
	char *t = read_all(MY_PATH, &mt);
	if (!t)
		return;
	for (char *ln = t; ln && *ln;) {
		char *nx = strchr(ln, '\n');
		if (nx)
			*nx++ = 0;
		char *sp = strchr(ln, ' ');
		if (ln[0] != '#' && sp && sp > ln) {
			*sp = 0;
			const int h = atoi(sp + 1);
			my_rating *m = my_find(ln);
			if (m)
				m->half = (unsigned char)(h < 0 ? 0 : h > 10 ? 10 : h);
			else if (my_add(ln, h < 0 ? 0 : h > 10 ? 10 : h))
				qsort(s_my, (size_t)s_my_n, sizeof(my_rating), cmp_my);
		}
		ln = nx;
	}
	free(t);
}
static void my_save(void)
{
	const char *tmp = RBX_DATA_DIR "my_ratings.tmp";
	const SceUID fd = sceIoOpen(tmp, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
	if (fd < 0)
		return;
	static const char head[] = "# ReBOX my ratings 1: set half-stars (1 to 10, 0 = no rating), set in the Info\n";
	int ok = sceIoWrite(fd, head, sizeof(head) - 1) == (int)(sizeof(head) - 1);
	for (int i = 0; i < s_my_n && ok; i++) {
		char line[48];
		const int len = snprintf(line, sizeof(line), "%s %d\n", s_my[i].set, s_my[i].half);
		ok = sceIoWrite(fd, line, (SceSize)len) == len;
	}
	sceIoClose(fd);
	if (!ok) {
		sceIoRemove(tmp);
		return;
	}
	sceIoRemove(MY_PATH);
	sceIoRename(tmp, MY_PATH);
}

void rbx_rating_set(const char *set, int half)
{
	if (!set || !set[0])
		return;
	if (!s_my_loaded)
		my_load();
	half = half < 0 ? 0 : half > 10 ? 10 : half;
	my_rating *m = my_find(set);
	if (m)
		m->half = (unsigned char)half;
	else if (my_add(set, half))
		qsort(s_my, (size_t)s_my_n, sizeof(my_rating), cmp_my);
	else
		return;
	my_save();
}

static char *read_all(const char *path, SceDateTime *mt)
{
	SceIoStat st;
	if (sceIoGetstat(path, &st) < 0 || st.st_size <= 0 || st.st_size > RATINGS_MAX_BYTES)
		return NULL;
	const SceUID fd = sceIoOpen(path, SCE_O_RDONLY, 0);
	if (fd < 0)
		return NULL;
	const int size = (int)st.st_size;
	char *t = (char *)malloc((size_t)size + 1);
	if (!t) {
		sceIoClose(fd);
		return NULL;
	}
	const int got = sceIoRead(fd, t, (SceSize)size);
	sceIoClose(fd);
	if (got != size) {
		free(t);
		return NULL;
	}
	t[got] = 0;
	*mt = st.st_mtime;
	return t;
}

void rbx_ratings_load(void)
{
	if (!s_my_loaded)
		my_load();
	static const char *const paths[2] = { RBX_DATA_DIR "ratings.txt", "app0:ratings.txt" };
	for (int k = 0; k < 2; k++) {
		SceIoStat st;
		if (sceIoGetstat(paths[k], &st) < 0)
			continue;
		if (s_text && !strcmp(s_from, paths[k]) && !memcmp(&st.st_mtime, &s_mtime, sizeof(s_mtime)))
			return;   // (unchanged)
		SceDateTime mt;
		char *t = read_all(paths[k], &mt);
		if (!t)
			continue;
		int lines = 1;
		for (const char *q = t; *q; q++)
			lines += *q == '\n';
		rating *r = (rating *)malloc(sizeof(rating) * (size_t)lines);
		if (!r) {
			free(t);
			return;
		}
		int n = 0;
		for (char *ln = t; ln && *ln;) {
			char *nx = strchr(ln, '\n');
			if (nx)
				*nx++ = 0;
			char *sp = strchr(ln, ' ');
			if (ln[0] != '#' && sp && sp > ln && sp - ln <= 32) {
				*sp = 0;
				const int h = atoi(sp + 1);
				if (h >= 1 && h <= 10) {
					r[n].set = ln;
					r[n].half = (unsigned char)h;
					n++;
				}
			}
			ln = nx;
		}
		qsort(r, (size_t)n, sizeof(rating), cmp_rating);
		free(s_r);
		free(s_text);
		s_r = r;
		s_text = t;
		s_n = n;
		s_mtime = mt;
		strncpy(s_from, paths[k], sizeof(s_from) - 1);
		return;
	}
}

int rbx_rating(const char *set)
{
	if (!set)
		return 0;
	const my_rating *m = my_find(set);
	if (m)
		return m->half;
	if (!s_n)
		return 0;
	const rating key = { set, 0 };
	const rating *r = (const rating *)bsearch(&key, s_r, (size_t)s_n, sizeof(rating), cmp_rating);
	return r ? r->half : 0;
}

const char *rbx_rating_text(int half)
{
	static const char *const t[11] = { "", "0.5", "1.0", "1.5", "2.0", "2.5", "3.0", "3.5", "4.0", "4.5", "5.0" };
	return half >= 0 && half <= 10 ? t[half] : "";
}
