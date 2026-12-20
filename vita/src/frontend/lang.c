// The menus' language (user 11-22). See lang.h. GPL-2.0-or-later.
//   ux0:data/rebox/lang/<code>.json         { "code": "fra", "name": "Français", "english": "French",
//                                              "strings": { "<English text>": "<its translation>", ... } }
//   ux0:data/rebox/lang/v<version>-<code>.json   a release's changes: its strings replace or add to the earlier ones
// The VPK carries them (app0:lang/). At start, missing files and older copies written by the app are copied to the
// data folder; files edited there are kept (see install_missing).
#include "frontend/lang.h"
#include "frontend/ltheme.h"
#include "platform/timer.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#include <psp2/io/dirent.h>
#include <psp2/io/fcntl.h>
#include <psp2/io/stat.h>

#include "frontend/settings.h"
#include "frontend/ui.h"
#include "platform/log.h"
#include "rbx_version.h" // generated at build time (tools/git_version.cmake)

#define LANG_DIR RBX_DATA_DIR "lang/"
#define APP_LANG_DIR "app0:lang/"
#define MAX_LANGS 32
#define MAP_N 2048   // (open addressing: about 350 strings)

static rbx_lang s_langs[MAX_LANGS];
static int s_nlangs;
static struct { const char *k, *v; } s_map[MAP_N];
static int s_on;   // a translation is in use (English: none)
static int s_warm_i;           // rbx_lang_warm: the string and the place in it where it stopped
static const char *s_warm_p;

static char *read_all(const char *path)
{
	FILE *f = fopen(path, "rb");
	if (!f)
		return NULL;
	fseek(f, 0, SEEK_END);
	const long n = ftell(f);
	fseek(f, 0, SEEK_SET);
	char *b = n > 0 ? (char *)malloc((size_t)n + 1) : NULL;
	if (b) {
		if (fread(b, 1, (size_t)n, f) == (size_t)n)
			b[n] = 0;
		else {
			free(b);
			b = NULL;
		}
	}
	fclose(f);
	return b;
}

// the JSON string starting after the " at p, unescaped in place (\n \t \" \\ \/ \uXXXX); returns what follows it
static char *json_str(char *p)
{
	char *w = p;
	while (*p && *p != '"') {
		if (*p == '\\' && p[1]) {
			p++;
			const char k = *p;
			if (k == 'n') { *w++ = '\n'; p++; continue; }
			if (k == 't') { *w++ = '\t'; p++; continue; }
			if (k == 'r') { p++; continue; }
			if (k == 'u' && p[1] && p[2] && p[3] && p[4]) {
				char hex[5] = { p[1], p[2], p[3], p[4], 0 };
				unsigned u = (unsigned)strtoul(hex, NULL, 16);
				p += 5;
				if (u >= 0xD800 && u < 0xDC00 && p[0] == '\\' && p[1] == 'u' && p[2] && p[3] && p[4] && p[5]) {
					char h2[5] = { p[2], p[3], p[4], p[5], 0 };
					const unsigned lo = (unsigned)strtoul(h2, NULL, 16);
					if (lo >= 0xDC00 && lo < 0xE000) {
						u = 0x10000 + ((u - 0xD800) << 10) + (lo - 0xDC00);
						p += 6;
					}
				}
				if (u < 0x80)
					*w++ = (char)u;
				else if (u < 0x800) {
					*w++ = (char)(0xC0 | (u >> 6));
					*w++ = (char)(0x80 | (u & 0x3F));
				} else if (u < 0x10000) {
					*w++ = (char)(0xE0 | (u >> 12));
					*w++ = (char)(0x80 | ((u >> 6) & 0x3F));
					*w++ = (char)(0x80 | (u & 0x3F));
				} else {
					*w++ = (char)(0xF0 | (u >> 18));
					*w++ = (char)(0x80 | ((u >> 12) & 0x3F));
					*w++ = (char)(0x80 | ((u >> 6) & 0x3F));
					*w++ = (char)(0x80 | (u & 0x3F));
				}
				continue;
			}
		}
		*w++ = *p++;
	}
	const int more = *p != 0;
	*w = 0;
	return more ? p + 1 : p;
}

static unsigned hash(const char *s)
{
	unsigned h = 2166136261u;
	while (*s)
		h = (h ^ (unsigned char)*s++) * 16777619u;
	return h;
}
static void map_put(const char *k, const char *v)
{
	unsigned h = hash(k) & (MAP_N - 1);
	for (int n = 0; n < MAP_N; n++, h = (h + 1) & (MAP_N - 1)) {
		if (!s_map[h].k || !strcmp(s_map[h].k, k)) {
			s_map[h].k = k;
			s_map[h].v = v;
			return;
		}
	}
}

// a file's header fields and (map) its strings into the table; the buffer is kept (the table points into it)
static int parse(char *b, rbx_lang *head, int map)
{
	char *p = b;
	int in_strings = 0, depth = 0;
	while (*p) {
		if (*p == '{') { depth++; p++; continue; }
		if (*p == '}') { depth--; if (in_strings && depth == 1) in_strings = 0; p++; continue; }
		if (*p != '"') { p++; continue; }
		char *k = p + 1;
		p = json_str(k);
		while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
			p++;
		if (*p != ':')
			continue;
		p++;
		while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n')
			p++;
		if (depth == 1 && !strcmp(k, "strings") && *p == '{') {
			in_strings = 1;
			continue;
		}
		if (*p != '"')
			continue;
		char *v = p + 1;
		p = json_str(v);
		if (in_strings && depth == 2) {
			if (map)
				map_put(k, v);
		} else if (depth == 1 && head) {
			if (!strcmp(k, "code")) snprintf(head->code, sizeof(head->code), "%s", v);
			else if (!strcmp(k, "name")) snprintf(head->name, sizeof(head->name), "%s", v);
			else if (!strcmp(k, "english")) snprintf(head->english, sizeof(head->english), "%s", v);
		}
	}
	return 1;
}

static int is_json(const char *n)
{
	const size_t l = strlen(n);
	return l >= 6 && !strcmp(n + l - 5, ".json");
}
static int is_version(const char *n) { return n[0] == 'v' && n[1] >= '0' && n[1] <= '9'; }

// Copies the VPK's language files to the data folder: files that are missing, and files the app wrote earlier that
// have since changed in the app (new texts from an update). LANG_DIR ".app" records the name and hash of each file
// the app wrote. A file whose hash differs from the record was edited by hand and is kept. A file with no record
// (written before 1.1.2) is treated as the app's own, left behind by an update with old texts.
// reading the 267 files on both sides took 6-9 s after each update. Now the app's hashes come from
// app0:lang/index.txt (made at build time, tools/lang/lang_manifest.py), and each record line also keeps the data
// file's own hash with its size and time: a data file whose size and time still match is not read again.
// Record line: "<name> <app hash> [<data hash> <size> <mtime high> <mtime low>]" (older versions read the first two).
#define APP_RECORD LANG_DIR ".app"
#define APP_INDEX APP_LANG_DIR "index.txt"
#define MAX_RECORD 512
static uint32_t text_hash(const char *b)
{
	uint32_t h = 2166136261u;
	for (; *b; b++)
		h = (h ^ (uint8_t)*b) * 16777619u;
	return h;
}
static int write_text(const char *path, const char *b)
{
	const SceUID f = sceIoOpen(path, SCE_O_WRONLY | SCE_O_CREAT | SCE_O_TRUNC, 0777);
	if (f < 0)
		return 0;
	const int len = (int)strlen(b);
	const int ok = sceIoWrite(f, b, (SceSize)len) == len;
	sceIoClose(f);
	if (!ok)
		sceIoRemove(path);
	return ok;
}
typedef struct {
	char name[48];
	uint32_t hash;       // the app's file last written (or found) here
	uint32_t data;       // the data file's own hash when it had this size and time (stat_ok)
	uint32_t size;
	uint64_t mtime;
	int stat_ok;
} lang_rec;
typedef struct { char name[48]; uint32_t hash; int have; } lang_src;    // an app0:lang file (have: hash from index.txt)
typedef struct { char name[48]; uint32_t size; uint64_t mtime; } lang_stat;   // a data folder file
static uint64_t time_key(const SceDateTime *t)
{
	return ((((((uint64_t)t->year * 13 + t->month) * 32 + t->day) * 24 + t->hour) * 60 + t->minute) * 60 + t->second) *
	           1000000u + t->microsecond;
}
// the lines "<name> ..." of a text file, one at a time (the line ended in place); NULL at the end
static char *next_line(char **p)
{
	char *line = *p;
	if (!line || !*line)
		return NULL;
	char *e = strchr(line, '\n');
	if (e)
		*e = 0;
	*p = e ? e + 1 : NULL;
	return line;
}
static void install_missing(void)
{
	char *r = read_all(APP_RECORD);
	if (r && !strncmp(r, "version " RBX_VERSION "\n", strlen("version " RBX_VERSION "\n"))) {
		free(r);   // this version's files are already installed
		return;
	}
	const uint64_t t0 = rbx_time_us();
	struct lists {
		lang_rec rec[MAX_RECORD];
		lang_src src[MAX_RECORD];
		lang_stat st[MAX_RECORD];
	} *L = (struct lists *)calloc(1, sizeof(struct lists));
	if (!L) {
		free(r);
		return;
	}
	lang_rec *rec = L->rec;
	int nrec = 0, nsrc = 0, nst = 0, n = 0, upd = 0, kept = 0, reads = 0;
	// the app's files: index.txt, else the folder (each file then read for its hash)
	char *ix = read_all(APP_INDEX);
	for (char *p = ix, *line; (line = next_line(&p)) && nsrc < MAX_RECORD;) {
		unsigned h;
		char name[48];
		if (sscanf(line, "%47s %x", name, &h) == 2 && is_json(name)) {
			snprintf(L->src[nsrc].name, sizeof(L->src[0].name), "%s", name);
			L->src[nsrc].hash = h;
			L->src[nsrc++].have = 1;
		}
	}
	free(ix);
	const int by_index = nsrc > 0;
	if (!nsrc) {
		const SceUID d = sceIoDopen(APP_LANG_DIR);
		if (d < 0) {
			free(r);
			free(L);
			return;
		}
		SceIoDirent de;
		while (nsrc < MAX_RECORD) {
			memset(&de, 0, sizeof(de));
			if (sceIoDread(d, &de) <= 0)
				break;
			if (is_json(de.d_name) && strlen(de.d_name) < sizeof(L->src[0].name))
				snprintf(L->src[nsrc++].name, sizeof(L->src[0].name), "%s", de.d_name);
		}
		sceIoDclose(d);
	}
	sceIoMkdir(RBX_DATA_DIR, 0777);
	sceIoMkdir(LANG_DIR, 0777);
	{   // the data folder's files with their sizes and times (one pass over the folder)
		const SceUID d = sceIoDopen(LANG_DIR);
		SceIoDirent de;
		while (d >= 0 && nst < MAX_RECORD) {
			memset(&de, 0, sizeof(de));
			if (sceIoDread(d, &de) <= 0)
				break;
			if (!is_json(de.d_name) || strlen(de.d_name) >= sizeof(L->st[0].name))
				continue;
			snprintf(L->st[nst].name, sizeof(L->st[0].name), "%s", de.d_name);
			L->st[nst].size = (uint32_t)de.d_stat.st_size;
			L->st[nst++].mtime = time_key(&de.d_stat.st_mtime);
		}
		if (d >= 0)
			sceIoDclose(d);
	}
	for (char *p = r, *line; (line = next_line(&p)) && nrec < MAX_RECORD;) {
		unsigned h, dh, sz, mh, ml;
		char name[48];
		if (!strncmp(line, "version ", 8))
			continue;
		const int f = sscanf(line, "%47s %x %x %x %x %x", name, &h, &dh, &sz, &mh, &ml);
		if (f >= 2) {
			lang_rec *e = &rec[nrec++];
			snprintf(e->name, sizeof(e->name), "%s", name);
			e->hash = h;
			if (f == 6) {
				e->data = dh;
				e->size = sz;
				e->mtime = (uint64_t)mh << 32 | ml;
				e->stat_ok = 1;
			}
		}
	}
	free(r);
	for (int si = 0; si < nsrc; si++) {
		const char *nm = L->src[si].name;
		char src[160], dst[160];
		snprintf(src, sizeof(src), APP_LANG_DIR "%s", nm);
		snprintf(dst, sizeof(dst), LANG_DIR "%s", nm);
		char *b = NULL;
		uint32_t hb = L->src[si].hash;
		if (!L->src[si].have) {
			b = read_all(src);
			reads++;
			if (!b)
				continue;
			hb = text_hash(b);
		}
		int ri = -1, di = -1;
		for (int i = 0; i < nrec; i++)
			if (!strcmp(rec[i].name, nm))
				ri = i;
		for (int i = 0; i < nst; i++)
			if (!strcmp(L->st[i].name, nm))
				di = i;
		int write = di < 0, same = 0;
		uint32_t ho = 0;
		if (!write) {
			const lang_stat *s = &L->st[di];
			if (ri >= 0 && rec[ri].stat_ok && rec[ri].size == s->size && rec[ri].mtime == s->mtime)
				ho = rec[ri].data;   // unchanged since it was last looked at
			else {
				char *old = read_all(dst);
				reads++;
				if (old) {
					ho = text_hash(old);
					free(old);
				} else
					write = 1;
			}
		}
		if (!write) {
			same = ho == hb;
			if (!same && (ri < 0 || rec[ri].hash == ho))   // older file from the app: replace it
				write = 2;
			else if (!same)
				kept++;   // edited by hand: keep it
		}
		int ok = 0;
		if (write) {
			if (!b) {
				b = read_all(src);
				reads++;
			}
			if (b) {
				hb = text_hash(b);
				ok = write_text(dst, b);
			}
		}
		n += ok && write == 1;
		upd += ok && write == 2;
		if ((ok || same) && ri < 0 && nrec < MAX_RECORD) {   // the data folder now has the app's file: record it
			ri = nrec++;
			snprintf(rec[ri].name, sizeof(rec[ri].name), "%s", nm);
		}
		if (ri >= 0) {
			lang_rec *e = &rec[ri];
			if (ok) {   // written: its new size and time
				SceIoStat st;
				memset(&st, 0, sizeof(st));
				e->hash = e->data = hb;
				e->stat_ok = sceIoGetstat(dst, &st) >= 0;
				e->size = (uint32_t)st.st_size;
				e->mtime = time_key(&st.st_mtime);
			} else if (!write) {   // left as it is (the app's or edited): its hash at this size and time
				if (same)
					e->hash = hb;
				e->data = ho;
				e->size = L->st[di].size;
				e->mtime = L->st[di].mtime;
				e->stat_ok = 1;
			}
		}
		free(b);
	}
	{   // write the record with this version so the next start can skip the check
		char *out = (char *)malloc((size_t)nrec * 112 + 64);
		if (out) {
			int len = snprintf(out, 64, "version %s\n", RBX_VERSION);
			for (int i = 0; i < nrec; i++) {
				const lang_rec *e = &rec[i];
				if (e->stat_ok)
					len += snprintf(out + len, 112, "%s %08x %08x %x %08x %08x\n", e->name, (unsigned)e->hash,
					                (unsigned)e->data, (unsigned)e->size, (unsigned)(e->mtime >> 32),
					                (unsigned)e->mtime);
				else
					len += snprintf(out + len, 112, "%s %08x\n", e->name, (unsigned)e->hash);
			}
			write_text(APP_RECORD, out);
			free(out);
		}
	}
	free(L);
	RBX_LOG("lang: app files checked in %u ms (%d listed%s, %d files read)", (unsigned)((rbx_time_us() - t0) / 1000),
	        nsrc, by_index ? " by index.txt" : "", reads);
	if (n || upd || kept)
		RBX_LOG("lang: %d files installed from the app, %d updated, %d edited ones kept", n, upd, kept);
}

// "1.2.10" after "1.2.9": the numbers compared as numbers
static int cmp_version(const char *a, const char *b)
{
	while (*a && *b) {
		if (*a >= '0' && *a <= '9' && *b >= '0' && *b <= '9') {
			const long x = strtol(a, (char **)&a, 10), y = strtol(b, (char **)&b, 10);
			if (x != y)
				return x < y ? -1 : 1;
		} else {
			if (*a != *b)
				return (unsigned char)*a < (unsigned char)*b ? -1 : 1;
			a++, b++;
		}
	}
	return *a ? 1 : *b ? -1 : 0;
}
static int cmp_name(const void *a, const void *b) { return cmp_version((const char *)a, (const char *)b); }
static int cmp_lang(const void *a, const void *b)
{
	return strcasecmp(((const rbx_lang *)a)->english, ((const rbx_lang *)b)->english);
}

void rbx_lang_init(void)
{
	install_missing();
	// the languages: the files without a version, by their English name
	s_nlangs = 0;
	const SceUID d = sceIoDopen(LANG_DIR);
	SceIoDirent de;
	for (int more = d >= 0; more && s_nlangs < MAX_LANGS;) {
		memset(&de, 0, sizeof(de));
		more = sceIoDread(d, &de) > 0;
		if (!more || !is_json(de.d_name) || is_version(de.d_name))
			continue;
		char path[160];
		snprintf(path, sizeof(path), LANG_DIR "%s", de.d_name);
		char *b = read_all(path);
		if (!b)
			continue;
		rbx_lang *l = &s_langs[s_nlangs];
		memset(l, 0, sizeof(*l));
		parse(b, l, 0);
		free(b);
		if (l->code[0] && l->name[0]) {
			if (!l->english[0])
				snprintf(l->english, sizeof(l->english), "%s", l->name);
			s_nlangs++;
		}
	}
	if (d >= 0)
		sceIoDclose(d);
	qsort(s_langs, (size_t)s_nlangs, sizeof(s_langs[0]), cmp_lang);
	RBX_LOG("lang: %d languages", s_nlangs);
	rbx_lang_use(g_settings.language);
}

void rbx_lang_use(const char *code)
{
	static char *bufs[64];
	static int nbufs;
	for (int i = 0; i < nbufs; i++)
		free(bufs[i]);
	nbufs = 0;
	memset(s_map, 0, sizeof(s_map));
	s_on = 0;
	s_warm_i = 0;
	s_warm_p = NULL;
	ui_font_han_cn(code && (!strcmp(code, "chs") || !strcmp(code, "cht")));
	if (!code || !code[0] || !strcmp(code, "eng"))
		return;
	// the base file, then the releases' files of this language in version order (a later one replaces or adds)
	static char names[64][64];
	int nn = 0;
	snprintf(names[nn++], sizeof(names[0]), "%s.json", code);
	char suffix[24];
	snprintf(suffix, sizeof(suffix), "-%s.json", code);
	const size_t sl = strlen(suffix);
	const SceUID d = sceIoDopen(LANG_DIR);
	SceIoDirent de;
	for (int more = d >= 0; more && nn < 64;) {
		memset(&de, 0, sizeof(de));
		more = sceIoDread(d, &de) > 0;
		const size_t l = strlen(de.d_name);
		if (!more || !is_version(de.d_name) || l <= sl || l >= sizeof(names[0]) || strcmp(de.d_name + l - sl, suffix))
			continue;
		memcpy(names[nn++], de.d_name, l + 1);
	}
	if (d >= 0)
		sceIoDclose(d);
	qsort(names + 1, (size_t)(nn - 1), sizeof(names[0]), cmp_name);
	int strings = 0;
	for (int i = 0; i < nn && nbufs < 64; i++) {
		char path[160];
		snprintf(path, sizeof(path), LANG_DIR "%s", names[i]);
		char *b = read_all(path);
		if (!b)
			continue;
		bufs[nbufs++] = b;
		parse(b, NULL, 1);
		strings++;
	}
	s_on = strings > 0;
	RBX_LOG("lang: %s, %d files", code, strings);
}

int rbx_lang_count(void) { return s_nlangs; }
int rbx_lang_english(void) { return !s_on; }
const rbx_lang *rbx_lang_at(int i) { return i >= 0 && i < s_nlangs ? &s_langs[i] : NULL; }
int rbx_lang_index(const char *code)
{
	for (int i = 0; i < s_nlangs; i++)
		if (!strcmp(s_langs[i].code, code))
			return i;
	return -1;
}

int rbx_lang_warm(unsigned budget_us)
{
	if (!s_on)
		return 1;
	const uint64_t t0 = rbx_time_us();
	for (; s_warm_i < MAP_N; s_warm_i++, s_warm_p = NULL) {
		if (!s_map[s_warm_i].v)
			continue;
		if (!s_warm_p)
			s_warm_p = s_map[s_warm_i].v;
		while (*s_warm_p) {
			const uint32_t ch = ui_utf8_next(&s_warm_p);
			if (ch < 128)
				continue;
			ui_glyph_warm(ch, 1.0f);   // (the rows)
			ui_glyph_warm(ch, 0.8f);   // (the help line)
			if (rbx_time_us() - t0 >= budget_us)
				return 0;
		}
	}
	if (s_warm_i == MAP_N) {
		s_warm_i++;   // (once)
		RBX_LOG("lang: letters ready");
	}
	return 1;
}

const char *ui_tr(const char *s)
{
	if (!s || !s[0])
		return s;
	if (s[0] == RBX_NO_TR[0])   // (a name the player gave: as it is)
		return s + 1;
	const char *lt = rbx_lt_label(s);   // (the UI theme's own label first, as it is: not translated)
	if (lt)
		return lt;
	if (!s_on)
		return s;
	unsigned h = hash(s) & (MAP_N - 1);
	for (int n = 0; n < MAP_N; n++, h = (h + 1) & (MAP_N - 1)) {
		if (!s_map[h].k)
			return s;
		if (!strcmp(s_map[h].k, s))
			return s_map[h].v && s_map[h].v[0] ? s_map[h].v : s;
	}
	return s;
}
