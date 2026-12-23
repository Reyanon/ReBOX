/*  Minimal zip reader (stored and deflate entries, central directory) for ROM sets, and .7z archives through the
    LZMA SDK (lzma/, Igor Pavlov, public domain): a 7z is listed from its header, then extracted once into a stored
    zip in the cache folder (or into memory) and read from there.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#include "zip.h"

#include <ctype.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <zlib.h>

#include "lzma/7z.h"
#include "lzma/7zCrc.h"
#include "lzma/Lzma2Dec.h"
#include "lzma/LzmaDec.h"

#define ZIP_KEEP __attribute__((section(".rbx_keep")))   // (kept across games: core.c fresh_core)

typedef struct z7 z7;

struct rbx_zip {
	FILE *fp;
	int count;
	rbx_zip_entry *e;
	z7 *s7;   // (a 7z archive, else NULL)
};

static uint32_t le32(const uint8_t *p) { return p[0] | p[1] << 8 | p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

static rbx_zip *open_7z(FILE *fp, const char *path);

rbx_zip *rbx_zip_open(const char *path)
{
	FILE *fp = fopen(path, "rb");
	if (!fp)
		return NULL;
	setvbuf(fp, NULL, _IONBF, 0);   // (newlib's 1 KB buffer split the entries' big reads; PPST: 3x faster loads)
	uint8_t sig[6];
	if (fread(sig, 1, 6, fp) == 6 && !memcmp(sig, k7zSignature, 6))
		return open_7z(fp, path);
	fseek(fp, 0, SEEK_END);
	long len = ftell(fp);
	// end of central directory: last 22 bytes + comment up to 64KB
	long tail = len < 0x10000 + 22 ? len : 0x10000 + 22;
	uint8_t *buf = (uint8_t *)malloc(tail);
	rbx_zip *z = NULL;
	if (!buf || fseek(fp, len - tail, SEEK_SET) || fread(buf, 1, tail, fp) != (size_t)tail)
		goto fail;
	long eocd = -1;
	for (long i = tail - 22; i >= 0; i--)
		if (le32(buf + i) == 0x06054b50) { eocd = i; break; }
	if (eocd < 0)
		goto fail;
	int count = le16(buf + eocd + 10);
	uint32_t cdsize = le32(buf + eocd + 12), cdofs = le32(buf + eocd + 16);
	free(buf);
	buf = (uint8_t *)malloc(cdsize ? cdsize : 1);
	if (!buf || fseek(fp, cdofs, SEEK_SET) || fread(buf, 1, cdsize, fp) != cdsize)
		goto fail;
	z = (rbx_zip *)calloc(1, sizeof(*z));
	if (!z || !(z->e = (rbx_zip_entry *)calloc(count ? count : 1, sizeof(rbx_zip_entry)))) {
		free(z);
		goto fail;
	}
	z->fp = fp;
	uint32_t p = 0;
	for (int i = 0; i < count && p + 46 <= cdsize; i++) {
		const uint8_t *h = buf + p;
		if (le32(h) != 0x02014b50)
			break;
		rbx_zip_entry *e = &z->e[z->count];
		e->method = le16(h + 10);
		e->crc = le32(h + 16);
		e->csize = le32(h + 20);
		e->size = le32(h + 24);
		int nlen = le16(h + 28), xlen = le16(h + 30), clen = le16(h + 32);
		e->offset = le32(h + 42);
		int n = nlen < (int)sizeof(e->name) - 1 ? nlen : (int)sizeof(e->name) - 1;
		memcpy(e->name, h + 46, n);
		e->name[n] = 0;
		p += 46 + nlen + xlen + clen;
		if (n && e->name[n - 1] != '/')
			z->count++;
	}
	free(buf);
	return z;
fail:
	free(buf);
	fclose(fp);
	return NULL;
}

static void close_7z(rbx_zip *z);

void rbx_zip_close(rbx_zip *z)
{
	if (!z)
		return;
	if (z->s7) {
		close_7z(z);
		return;
	}
	fclose(z->fp);
	free(z->e);
	free(z);
}

int rbx_zip_count(const rbx_zip *z) { return z ? z->count : 0; }
const rbx_zip_entry *rbx_zip_get(const rbx_zip *z, int i) { return z && i >= 0 && i < z->count ? &z->e[i] : NULL; }

static const char *base_name(const char *s)
{
	const char *b = s;
	for (; *s; s++)
		if (*s == '/' || *s == '\\')
			b = s + 1;
	return b;
}

static int name_eq(const char *a, const char *b)
{
	for (; *a && *b; a++, b++)
		if (tolower((unsigned char)*a) != tolower((unsigned char)*b))
			return 0;
	return *a == *b;
}

int rbx_zip_find(const rbx_zip *z, const char *name, uint32_t crc, uint32_t size)
{
	if (!z)
		return -1;
	if (crc)
		for (int i = 0; i < z->count; i++)
			if (z->e[i].crc == crc && z->e[i].size == size)
				return i;
	for (int i = 0; i < z->count; i++)
		if (name && name_eq(base_name(z->e[i].name), name))
			return i;
	return -1;
}

// a 7z's entry: from its cache zip (*dz, same index) or its bytes in memory (*mem). -1 = it cannot be extracted
static int z7_source(rbx_zip *z, rbx_zip **dz, const uint8_t **mem, int i);

int rbx_zip_read(rbx_zip *z, int i, uint8_t *out)
{
	if (!z || i < 0 || i >= z->count)
		return -1;
	if (z->s7) {
		rbx_zip *dz;
		const uint8_t *mem;
		if (z7_source(z, &dz, &mem, i))
			return -1;
		if (dz)
			return rbx_zip_read(dz, i, out);
		memcpy(out, mem, z->e[i].size);
		return 0;
	}
	const rbx_zip_entry *e = &z->e[i];
	uint8_t lh[30];
	if (fseek(z->fp, e->offset, SEEK_SET) || fread(lh, 1, 30, z->fp) != 30 || le32(lh) != 0x04034b50)
		return -1;
	if (fseek(z->fp, e->offset + 30 + le16(lh + 26) + le16(lh + 28), SEEK_SET))
		return -1;
	if (e->method == 0)
		return fread(out, 1, e->size, z->fp) == e->size ? 0 : -1;
	if (e->method != 8)
		return -1;
	uint8_t *in = (uint8_t *)malloc(e->csize ? e->csize : 1);
	if (!in)
		return -1;
	int rc = -1;
	if (fread(in, 1, e->csize, z->fp) == e->csize) {
		z_stream s;
		memset(&s, 0, sizeof(s));
		if (inflateInit2(&s, -MAX_WBITS) == Z_OK) {
			s.next_in = in;
			s.avail_in = e->csize;
			s.next_out = out;
			s.avail_out = e->size;
			int r = inflate(&s, Z_FINISH);
			if ((r == Z_STREAM_END || r == Z_OK) && s.total_out == e->size)
				rc = 0;
			inflateEnd(&s);
		}
	}
	free(in);
	return rc;
}

int rbx_zip_read_cb(rbx_zip *z, int i, int (*cb)(void *user, const uint8_t *data, uint32_t len), void *user)
{
	if (!z || i < 0 || i >= z->count)
		return -1;
	if (z->s7) {
		rbx_zip *dz;
		const uint8_t *mem;
		if (z7_source(z, &dz, &mem, i))
			return -1;
		if (dz)
			return rbx_zip_read_cb(dz, i, cb, user);
		for (uint32_t pos = 0, size = z->e[i].size; pos < size;) {   // (memory: in 256 KB pieces like a file)
			const uint32_t n = size - pos < 0x40000 ? size - pos : 0x40000;
			if (cb(user, mem + pos, n))
				return -1;
			pos += n;
		}
		return 0;
	}
	const rbx_zip_entry *e = &z->e[i];
	uint8_t lh[30];
	if (fseek(z->fp, e->offset, SEEK_SET) || fread(lh, 1, 30, z->fp) != 30 || le32(lh) != 0x04034b50)
		return -1;
	if (fseek(z->fp, e->offset + 30 + le16(lh + 26) + le16(lh + 28), SEEK_SET))
		return -1;
	if (e->method != 0 && e->method != 8)
		return -1;
	enum { CHUNK = 0x40000 };
	uint8_t *in = (uint8_t *)malloc(CHUNK), *out = (uint8_t *)malloc(CHUNK);
	z_stream s;
	memset(&s, 0, sizeof(s));
	int rc = -1;
	if (!in || !out || (e->method == 8 && inflateInit2(&s, -MAX_WBITS) != Z_OK))
		goto done;
	uint32_t left_in = e->method == 8 ? e->csize : e->size, total = 0;
	int r = Z_OK;
	while (total < e->size) {
		if (e->method == 0) {   // (stored)
			const uint32_t n = left_in < CHUNK ? left_in : CHUNK;
			if (!n || fread(out, 1, n, z->fp) != n || cb(user, out, n))
				break;
			left_in -= n;
			total += n;
			continue;
		}
		if (!s.avail_in) {
			const uint32_t n = left_in < CHUNK ? left_in : CHUNK;
			if (n && fread(in, 1, n, z->fp) != n)
				break;
			left_in -= n;
			s.next_in = in;
			s.avail_in = n;
		}
		s.next_out = out;
		s.avail_out = CHUNK;
		r = inflate(&s, Z_NO_FLUSH);
		if (r != Z_OK && r != Z_STREAM_END)
			break;
		const uint32_t n = CHUNK - s.avail_out;
		if (total + n > e->size || (n && cb(user, out, n)))
			break;
		total += n;
		if (r == Z_STREAM_END || (!n && !s.avail_in && !left_in))
			break;
	}
	if (total == e->size)
		rc = 0;
	if (e->method == 8)
		inflateEnd(&s);
done:
	free(in);
	free(out);
	return rc;
}

struct rbx_zip_stream {
	rbx_zip *z;
	const rbx_zip_entry *e;
	long pos;            // the next compressed byte in the file
	uint32_t left_in, total, crc;
	int end;
	const uint8_t *mem;   // (a 7z extracted into memory: the entry's bytes)
	z_stream s;
	uint8_t in[0x10000];
};

rbx_zip_stream *rbx_zip_stream_open(rbx_zip *z, int i)
{
	if (!z || i < 0 || i >= z->count)
		return NULL;
	if (z->s7) {
		rbx_zip *dz;
		const uint8_t *mem;
		if (z7_source(z, &dz, &mem, i))
			return NULL;
		if (dz)
			return rbx_zip_stream_open(dz, i);
		rbx_zip_stream *s = (rbx_zip_stream *)calloc(1, sizeof(rbx_zip_stream));
		if (!s)
			return NULL;
		s->z = z;
		s->e = &z->e[i];   // (method 0: no inflate state)
		s->mem = mem;
		return s;
	}
	const rbx_zip_entry *e = &z->e[i];
	uint8_t lh[30];
	if (e->method != 0 && e->method != 8)
		return NULL;
	if (fseek(z->fp, e->offset, SEEK_SET) || fread(lh, 1, 30, z->fp) != 30 || le32(lh) != 0x04034b50)
		return NULL;
	rbx_zip_stream *s = (rbx_zip_stream *)calloc(1, sizeof(rbx_zip_stream));
	if (!s)
		return NULL;
	s->z = z;
	s->e = e;
	s->pos = (long)e->offset + 30 + le16(lh + 26) + le16(lh + 28);
	s->left_in = e->method == 8 ? e->csize : e->size;
	if (e->method == 8 && inflateInit2(&s->s, -MAX_WBITS) != Z_OK) {
		free(s);
		return NULL;
	}
	return s;
}

int rbx_zip_stream_read(rbx_zip_stream *s, uint8_t *dst, uint32_t len)
{
	if (!s)
		return -1;
	if (len > s->e->size - s->total)
		len = s->e->size - s->total;
	uint32_t got = 0;
	if (s->mem) {
		memcpy(dst, s->mem + s->total, len);
		got = len;
	} else if (s->e->method == 0) {   // (stored)
		if (len && (fseek(s->z->fp, s->pos, SEEK_SET) || fread(dst, 1, len, s->z->fp) != len))
			return -1;
		s->pos += (long)len;
		got = len;
	} else {
		s->s.next_out = dst;
		s->s.avail_out = len;
		while (s->s.avail_out && !s->end) {
			if (!s->s.avail_in) {
				const uint32_t n = s->left_in < sizeof(s->in) ? s->left_in : (uint32_t)sizeof(s->in);
				if (n && (fseek(s->z->fp, s->pos, SEEK_SET) || fread(s->in, 1, n, s->z->fp) != n))
					return -1;
				s->pos += (long)n;
				s->left_in -= n;
				s->s.next_in = s->in;
				s->s.avail_in = n;
			}
			const uint32_t before = s->s.avail_out;
			const int r = inflate(&s->s, Z_NO_FLUSH);
			if (r == Z_STREAM_END)
				s->end = 1;
			else if (r != Z_OK && !(r == Z_BUF_ERROR && before != s->s.avail_out))
				return -1;
			if (before == s->s.avail_out && !s->s.avail_in && !s->left_in)
				break;
		}
		got = len - s->s.avail_out;
	}
	s->crc = (uint32_t)crc32(s->crc, dst, got);
	s->total += got;
	return (int)got;
}

uint32_t rbx_zip_stream_crc(const rbx_zip_stream *s) { return s ? s->crc : 0; }

void rbx_zip_stream_close(rbx_zip_stream *s)
{
	if (!s)
		return;
	if (s->e->method == 8)
		inflateEnd(&s->s);
	free(s);
}

/* ---- 7z archives ----
   Open: the header only (names, sizes, CRCs), nothing decompressed. rbx_zip_prepare (or the first read) extracts the
   whole archive once into <cache>rbx7z_<name>.zip, a stored zip whose comment holds the archive's size, time and path
   (reused while they match), and serves the entries from it; without a cache folder, or when the card is full, into
   one buffer in memory. Copy / LZMA / LZMA2 folders are decoded in pieces with a dictionary of at most the folder's
   size; other coder chains (BCJ, BCJ2, Delta, PPMd ...) a folder at a time through the SDK. */

enum { Z7_CHUNK = 0x40000, Z7_LOOK = 0x10000, Z7_OPEN_MAX = 32 };

struct z7 {
	ISeekInStream in;   // (first: the stream callbacks get its address)
	CLookToRead2 look;
	FILE *fp;
	CSzArEx db;
	int db_open, listed;   // (listed: 1 in s_open, 2 counted in s_open_over)
	int state;             // 0 not extracted yet, 1 ready, -1 failed
	const char *err;
	uint32_t *file;        // entry -> 7z file index
	rbx_zip *dz;           // the cache zip (same entries, same order)
	uint8_t *mem;          // or the whole archive in memory
	uint64_t *mofs;        // the entries' offsets in mem
	char base[128];        // the archive's file name without ".7z"
	char stamp[600];       // "rbx7z <size> <mtime> <path>": the cache zip's comment
};

#ifdef __vita__
// (the SDK's CpuArch.c probes the CPU through Linux / Apple calls and is not built here: the Cortex-A9 has no CRC32
// instructions)
BoolInt CPU_IsSupported_CRC32(void);
BoolInt CPU_IsSupported_CRC32(void) { return 0; }
#endif

static ZIP_KEEP long s_live;                 // (the 7z code's allocations still held: tests)
static ZIP_KEEP size_t s_live_bytes, s_peak_bytes;
static ZIP_KEEP int s_lock, s_crc_ready, s_open_over;
static ZIP_KEEP z7 *s_open[Z7_OPEN_MAX];      // (the 7z archives open now: their caches are kept)
static ZIP_KEEP char s_cache[256];
static ZIP_KEEP void (*s_prog)(int permille, void *user);
static ZIP_KEEP void *s_prog_user;

static void z7_lock(void)
{
	while (__atomic_exchange_n(&s_lock, 1, __ATOMIC_ACQUIRE))
		;
}
static void z7_unlock(void) { __atomic_store_n(&s_lock, 0, __ATOMIC_RELEASE); }

// (a 16-byte size in front: the bytes held are counted for the peak)
static void *z7_alloc(size_t n)
{
	if (!n || n > (size_t)-1 - 16)
		return NULL;
	uint8_t *p = (uint8_t *)malloc(n + 16);
	if (!p)
		return NULL;
	memcpy(p, &n, sizeof(n));
	z7_lock();
	s_live++;
	s_live_bytes += n;
	if (s_live_bytes > s_peak_bytes)
		s_peak_bytes = s_live_bytes;
	z7_unlock();
	return p + 16;
}

static void z7_free(void *q)
{
	if (!q)
		return;
	uint8_t *p = (uint8_t *)q - 16;
	size_t n;
	memcpy(&n, p, sizeof(n));
	z7_lock();
	s_live--;
	s_live_bytes -= n;
	z7_unlock();
	free(p);
}

static void *sz_alloc(ISzAllocPtr a, size_t n) { (void)a; return z7_alloc(n); }
static void sz_free(ISzAllocPtr a, void *p) { (void)a; z7_free(p); }
static const ISzAlloc s_alloc = { sz_alloc, sz_free };

long rbx_zip_live(void)
{
	z7_lock();
	const long n = s_live;
	z7_unlock();
	return n;
}

size_t rbx_zip_peak_bytes(int reset)
{
	z7_lock();
	const size_t n = s_peak_bytes;
	if (reset)
		s_peak_bytes = s_live_bytes;
	z7_unlock();
	return n;
}

void rbx_zip_set_cache_dir(const char *dir)
{
	z7_lock();
	snprintf(s_cache, sizeof(s_cache), "%s", dir ? dir : "");
	z7_unlock();
}

void rbx_zip_set_progress(void (*cb)(int permille, void *user), void *user)
{
	s_prog = cb;
	s_prog_user = user;
}

int rbx_zip_is_7z(const rbx_zip *z) { return z && z->s7; }
const char *rbx_zip_error(const rbx_zip *z) { return z && z->s7 && z->s7->err ? z->s7->err : ""; }
const char *rbx_zip_7z_name(const rbx_zip *z) { return z && z->s7 ? z->s7->base : ""; }

static const char *sres_text(SRes r)
{
	switch (r) {
	case SZ_ERROR_MEM: return "out of memory";
	case SZ_ERROR_CRC: return "CRC error";
	case SZ_ERROR_UNSUPPORTED: return "unsupported method";
	case SZ_ERROR_READ: case SZ_ERROR_INPUT_EOF: return "read error";
	case SZ_ERROR_WRITE: return "cannot write the cache";
	default: return "data error";
	}
}

static void progress(uint64_t done, uint64_t total, int *last)
{
	const int p = total ? (int)(done * 1000 / total) : 1000;
	if (s_prog && p != *last)
		s_prog(p, s_prog_user);
	*last = p;
}

static SRes in_read(ISeekInStreamPtr p, void *buf, size_t *size)
{
	z7 *s = (z7 *)(uintptr_t)p;
	if (!*size)
		return SZ_OK;
	*size = fread(buf, 1, *size, s->fp);
	return ferror(s->fp) ? SZ_ERROR_READ : SZ_OK;
}

static SRes in_seek(ISeekInStreamPtr p, Int64 *pos, ESzSeek origin)
{
	z7 *s = (z7 *)(uintptr_t)p;
	const int w = origin == SZ_SEEK_SET ? SEEK_SET : origin == SZ_SEEK_CUR ? SEEK_CUR : SEEK_END;
	if (fseek(s->fp, (long)*pos, w))
		return SZ_ERROR_READ;
	const long t = ftell(s->fp);
	if (t < 0)
		return SZ_ERROR_READ;
	*pos = t;
	return SZ_OK;
}

// UTF-16 to UTF-8, cut at a whole character before cap; '\' as '/'
static void utf8_name(char *out, size_t cap, const uint16_t *w)
{
	size_t o = 0;
	for (; *w; w++) {
		uint32_t c = *w;
		if (c >= 0xd800 && c < 0xdc00 && w[1] >= 0xdc00 && w[1] < 0xe000) {
			c = 0x10000 + ((c - 0xd800) << 10) + (w[1] - 0xdc00);
			w++;
		}
		uint8_t b[4];
		size_t n;
		if (c < 0x80) {
			b[0] = (uint8_t)(c == '\\' ? '/' : c);
			n = 1;
		} else if (c < 0x800) {
			b[0] = (uint8_t)(0xc0 | c >> 6);
			b[1] = (uint8_t)(0x80 | (c & 0x3f));
			n = 2;
		} else if (c < 0x10000) {
			b[0] = (uint8_t)(0xe0 | c >> 12);
			b[1] = (uint8_t)(0x80 | (c >> 6 & 0x3f));
			b[2] = (uint8_t)(0x80 | (c & 0x3f));
			n = 3;
		} else {
			b[0] = (uint8_t)(0xf0 | c >> 18);
			b[1] = (uint8_t)(0x80 | (c >> 12 & 0x3f));
			b[2] = (uint8_t)(0x80 | (c >> 6 & 0x3f));
			b[3] = (uint8_t)(0x80 | (c & 0x3f));
			n = 4;
		}
		if (o + n >= cap)
			break;
		memcpy(out + o, b, n);
		o += n;
	}
	out[o] = 0;
}

static void close_7z(rbx_zip *z)
{
	z7 *s = z->s7;
	z7_lock();
	if (s->listed == 1) {
		for (int k = 0; k < Z7_OPEN_MAX; k++)
			if (s_open[k] == s)
				s_open[k] = NULL;
	} else if (s->listed == 2)
		s_open_over--;
	z7_unlock();
	if (s->db_open)
		SzArEx_Free(&s->db, &s_alloc);
	z7_free(s->look.buf);
	rbx_zip_close(s->dz);
	z7_free(s->mem);
	z7_free(s->mofs);
	z7_free(s->file);
	if (z->fp)
		fclose(z->fp);
	z7_free(z->e);
	z7_free(s);
	z7_free(z);
}

static rbx_zip *open_7z(FILE *fp, const char *path)
{
	rbx_zip *z = (rbx_zip *)z7_alloc(sizeof(rbx_zip));
	z7 *s = (z7 *)z7_alloc(sizeof(z7));
	if (!z || !s) {
		z7_free(z);
		z7_free(s);
		fclose(fp);
		return NULL;
	}
	memset(z, 0, sizeof(*z));
	memset(s, 0, sizeof(*s));
	z->fp = s->fp = fp;
	z->s7 = s;
	s->in.Read = in_read;
	s->in.Seek = in_seek;
	LookToRead2_CreateVTable(&s->look, False);
	s->look.realStream = &s->in;
	s->look.buf = (Byte *)z7_alloc(Z7_LOOK);
	s->look.bufSize = Z7_LOOK;
	LookToRead2_INIT(&s->look);
	z7_lock();
	if (!s_crc_ready) {
		CrcGenerateTable();
		s_crc_ready = 1;
	}
	z7_unlock();
	SzArEx_Init(&s->db);
	s->db_open = 1;
	uint16_t *name = NULL;
	if (!s->look.buf || fseek(fp, 0, SEEK_SET) || SzArEx_Open(&s->db, &s->look.vt, &s_alloc, &s_alloc) != SZ_OK)
		goto fail;
	const CSzArEx *db = &s->db;
	uint32_t n = 0;
	size_t maxname = 1;
	for (uint32_t i = 0; i < db->NumFiles; i++)
		if (!SzArEx_IsDir(db, i)) {
			n++;
			const size_t l = db->FileNameOffsets ? SzArEx_GetFileNameUtf16(db, i, NULL) : 1;
			if (l > maxname)
				maxname = l;
		}
	if (n > 0xffff || !(z->e = (rbx_zip_entry *)z7_alloc((n ? n : 1) * sizeof(rbx_zip_entry))) ||
	    !(s->file = (uint32_t *)z7_alloc((n ? n : 1) * sizeof(uint32_t))) ||
	    !(name = (uint16_t *)z7_alloc(maxname * sizeof(uint16_t))))
		goto fail;
	memset(z->e, 0, (n ? n : 1) * sizeof(rbx_zip_entry));
	for (uint32_t i = 0; i < db->NumFiles; i++) {
		if (SzArEx_IsDir(db, i))
			continue;
		const uint64_t size = SzArEx_GetFileSize(db, i);
		if (size > 0xffffffffu)
			goto fail;
		rbx_zip_entry *e = &z->e[z->count];
		e->size = e->csize = (uint32_t)size;
		e->crc = SzBitWithVals_Check(&db->CRCs, i) ? db->CRCs.Vals[i] : 0;
		name[0] = 0;
		if (db->FileNameOffsets)
			SzArEx_GetFileNameUtf16(db, i, name);
		utf8_name(e->name, sizeof(e->name), name);
		s->file[z->count++] = i;
	}
	z7_free(name);
	name = NULL;
	struct stat st;
	if (stat(path, &st))
		memset(&st, 0, sizeof(st));
	snprintf(s->stamp, sizeof(s->stamp), "rbx7z %llu %lld %s", (unsigned long long)st.st_size, (long long)st.st_mtime, path);
	const char *name_in_path = base_name(path);
#ifdef __vita__
	// Vita paths at the root of a mount may omit the slash after the mount name.
	const char *mount_end = strchr(name_in_path, ':');
	if (mount_end)
		name_in_path = mount_end + 1;
#endif
	snprintf(s->base, sizeof(s->base), "%s", name_in_path);
	const size_t bl = strlen(s->base);
	if (bl > 3 && s->base[bl - 3] == '.' && tolower((unsigned char)s->base[bl - 2]) == '7' &&
	    tolower((unsigned char)s->base[bl - 1]) == 'z')
		s->base[bl - 3] = 0;
	z7_lock();
	for (int k = 0; k < Z7_OPEN_MAX && !s->listed; k++)
		if (!s_open[k]) {
			s_open[k] = s;
			s->listed = 1;
		}
	if (!s->listed) {
		s_open_over++;
		s->listed = 2;
	}
	z7_unlock();
	return z;
fail:
	z7_free(name);
	close_7z(z);
	return NULL;
}

// a folder's bytes in order: Copy / LZMA / LZMA2 decoded in pieces, other chains the whole folder in buf
typedef struct {
	z7 *s;
	uint32_t folder;   // ((uint32_t)-1: none)
	int mode;          // 1 Copy, 2 LZMA, 3 LZMA2, 4 buf
	CLzmaDec lz;
	CLzma2Dec lz2;
	uint8_t *in, *dic, *buf;
	size_t in_pos, in_len;
	uint64_t pack_pos, pack_left, out_pos, unpack;
} fdec;

static void fdec_end(fdec *d)
{
	LzmaDec_FreeProbs(&d->lz, &s_alloc);
	Lzma2Dec_FreeProbs(&d->lz2, &s_alloc);
	z7_free(d->in);
	z7_free(d->dic);
	z7_free(d->buf);
	d->in = d->dic = d->buf = NULL;
	d->mode = 0;
	d->folder = (uint32_t)-1;
}

static SRes fdec_begin(fdec *d, uint32_t f)
{
	z7 *s = d->s;
	const CSzAr *ar = &s->db.db;
	fdec_end(d);
	d->folder = f;
	d->out_pos = 0;
	d->unpack = SzAr_GetFolderUnpackSize(ar, f);
	const Byte *data = ar->CodersData + ar->FoCodersOffsets[f];
	CSzData sd;
	CSzFolder fo;
	sd.Data = data;
	sd.Size = ar->FoCodersOffsets[f + 1] - ar->FoCodersOffsets[f];
	SRes r = SzGetNextFolderItem(&fo, &sd);
	if (r)
		return r;
	const uint32_t m = fo.Coders[0].MethodID;
	if (fo.NumCoders == 1 && fo.NumPackStreams == 1 && (m == 0 || m == 0x30101 || m == 0x21)) {
		const uint32_t pi = ar->FoStartPackStreamIndex[f];
		d->pack_pos = s->db.dataPos + ar->PackPositions[pi];
		d->pack_left = ar->PackPositions[pi + 1] - ar->PackPositions[pi];
		d->in_pos = d->in_len = 0;
		if (!(d->in = (uint8_t *)z7_alloc(Z7_CHUNK)))
			return SZ_ERROR_MEM;
		const Byte *props = data + fo.Coders[0].PropsOffset;
		const unsigned psize = fo.Coders[0].PropsSize;
		if (m == 0) {
			d->mode = 1;
			return SZ_OK;
		}
		UInt32 dict;
		if (m == 0x30101) {
			d->mode = 2;
			if ((r = LzmaDec_AllocateProbs(&d->lz, props, psize, &s_alloc)) != SZ_OK)
				return r;
			dict = d->lz.prop.dicSize;
		} else {
			d->mode = 3;
			if (psize != 1)
				return SZ_ERROR_UNSUPPORTED;
			if ((r = Lzma2Dec_AllocateProbs(&d->lz2, props[0], &s_alloc)) != SZ_OK)
				return r;
			dict = d->lz2.decoder.prop.dicSize;
		}
		// (the dictionary: never more than the folder, -mx9's 64 MB for a few MB of ROMs is not taken)
		uint64_t ds = dict < d->unpack ? dict : d->unpack;
		if (!ds)
			ds = 1;
		if (ds != (size_t)ds || !(d->dic = (uint8_t *)z7_alloc((size_t)ds)))
			return SZ_ERROR_MEM;
		if (d->mode == 2) {
			d->lz.dic = d->dic;
			d->lz.dicBufSize = (SizeT)ds;
			LzmaDec_Init(&d->lz);
		} else {
			d->lz2.decoder.dic = d->dic;
			d->lz2.decoder.dicBufSize = (SizeT)ds;
			Lzma2Dec_Init(&d->lz2);
		}
		return SZ_OK;
	}
	d->mode = 4;
	if (d->unpack != (size_t)d->unpack || !(d->buf = (uint8_t *)z7_alloc(d->unpack ? (size_t)d->unpack : 1)))
		return SZ_ERROR_MEM;
	return SzAr_DecodeFolder(ar, f, &s->look.vt, s->db.dataPos, d->buf, (size_t)d->unpack, &s_alloc);
}

static SRes fdec_read(fdec *d, uint8_t *dst, size_t n)
{
	if (n > d->unpack - d->out_pos)
		return SZ_ERROR_DATA;
	if (d->mode == 4) {
		memcpy(dst, d->buf + d->out_pos, n);
		d->out_pos += n;
		return SZ_OK;
	}
	while (n) {
		if (d->in_pos == d->in_len) {
			if (!d->pack_left)
				return SZ_ERROR_INPUT_EOF;
			const size_t k = d->pack_left < Z7_CHUNK ? (size_t)d->pack_left : (size_t)Z7_CHUNK;
			if (fseek(d->s->fp, (long)d->pack_pos, SEEK_SET) || fread(d->in, 1, k, d->s->fp) != k)
				return SZ_ERROR_READ;
			d->pack_pos += k;
			d->pack_left -= k;
			d->in_pos = 0;
			d->in_len = k;
		}
		SizeT dl = n, sl = d->in_len - d->in_pos;
		ELzmaStatus st = LZMA_STATUS_NOT_SPECIFIED;
		SRes r = SZ_OK;
		if (d->mode == 1) {
			dl = sl = sl < n ? sl : n;
			memcpy(dst, d->in + d->in_pos, dl);
		} else if (d->mode == 2)
			r = LzmaDec_DecodeToBuf(&d->lz, dst, &dl, d->in + d->in_pos, &sl, LZMA_FINISH_ANY, &st);
		else
			r = Lzma2Dec_DecodeToBuf(&d->lz2, dst, &dl, d->in + d->in_pos, &sl, LZMA_FINISH_ANY, &st);
		if (r)
			return r;
		d->in_pos += sl;
		dst += dl;
		n -= dl;
		d->out_pos += dl;
		if (!dl && !sl && (d->in_pos < d->in_len || st == LZMA_STATUS_FINISHED_WITH_MARK))
			return SZ_ERROR_DATA;   // (stuck, or the stream ended early)
	}
	return SZ_OK;
}

static void put16(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
}
static void put32(uint8_t *p, uint32_t v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

// the archive extracted into a stored zip (tpath), the stamp as its comment
static SRes write_cache(rbx_zip *z, const char *tpath)
{
	z7 *s = z->s7;
	const CSzArEx *db = &s->db;
	FILE *o = fopen(tpath, "wb");
	if (!o)
		return SZ_ERROR_WRITE;
	const size_t cnt = z->count ? (size_t)z->count : 1;
	uint32_t *ofs = (uint32_t *)z7_alloc(cnt * 4), *crcs = (uint32_t *)z7_alloc(cnt * 4);
	uint8_t *buf = (uint8_t *)z7_alloc(Z7_CHUNK);
	fdec d;
	memset(&d, 0, sizeof(d));
	d.s = s;
	d.folder = (uint32_t)-1;
	SRes r = !ofs || !crcs || !buf ? SZ_ERROR_MEM : SZ_OK;
	uint64_t pos = 0, done = 0, total = 0;
	int last = -1;
	for (int k = 0; k < z->count; k++)
		total += z->e[k].size;
	uint8_t h[46];
	for (int k = 0; k < z->count && !r; k++) {
		const rbx_zip_entry *e = &z->e[k];
		const uint32_t fi = s->file[k], f = db->FileToFolder[fi];
		const size_t nl = strlen(e->name);
		ofs[k] = (uint32_t)pos;
		memset(h, 0, 30);
		put32(h, 0x04034b50);
		put16(h + 4, 10);
		put16(h + 12, 0x21);   // (1980-01-01)
		put32(h + 14, e->crc);
		put32(h + 18, e->size);
		put32(h + 22, e->size);
		put16(h + 26, (uint32_t)nl);
		if (fwrite(h, 1, 30, o) != 30 || fwrite(e->name, 1, nl, o) != nl) {
			r = SZ_ERROR_WRITE;
			break;
		}
		uint32_t c = 0;
		if (e->size) {
			if (f == (uint32_t)-1) {
				r = SZ_ERROR_ARCHIVE;
				break;
			}
			if (f != d.folder && (r = fdec_begin(&d, f)) != SZ_OK)
				break;
			const uint64_t at = db->UnpackPositions[fi] - db->UnpackPositions[db->FolderToFile[f]];
			if (at < d.out_pos)
				r = SZ_ERROR_ARCHIVE;
			while (!r && d.out_pos < at) {   // (bytes of no entry: skipped)
				const uint64_t gap = at - d.out_pos;
				r = fdec_read(&d, buf, gap < Z7_CHUNK ? (size_t)gap : (size_t)Z7_CHUNK);
			}
			for (uint32_t left = e->size; left && !r;) {
				const uint32_t n = left < Z7_CHUNK ? left : (uint32_t)Z7_CHUNK;
				if ((r = fdec_read(&d, buf, n)) != SZ_OK)
					break;
				c = (uint32_t)crc32(c, buf, n);
				if (fwrite(buf, 1, n, o) != n)
					r = SZ_ERROR_WRITE;
				left -= n;
				done += n;
				progress(done, total, &last);
			}
			if (r)
				break;
		}
		if (SzBitWithVals_Check(&db->CRCs, fi) && c != db->CRCs.Vals[fi]) {
			r = SZ_ERROR_CRC;
			break;
		}
		crcs[k] = c;
		if (c != e->crc) {   // (no CRC in the 7z: the one computed into the local header)
			put32(h, c);
			if (fseek(o, (long)pos + 14, SEEK_SET) || fwrite(h, 1, 4, o) != 4 || fseek(o, 0, SEEK_END))
				r = SZ_ERROR_WRITE;
		}
		pos += 30 + nl + e->size;
		if (pos > 0xf0000000u)   // (a 32-bit zip)
			r = SZ_ERROR_UNSUPPORTED;
	}
	fdec_end(&d);
	uint64_t cd = 0;
	for (int k = 0; k < z->count && !r; k++) {
		const rbx_zip_entry *e = &z->e[k];
		const size_t nl = strlen(e->name);
		memset(h, 0, 46);
		put32(h, 0x02014b50);
		put16(h + 4, 20);
		put16(h + 6, 10);
		put16(h + 14, 0x21);
		put32(h + 16, crcs[k]);
		put32(h + 20, e->size);
		put32(h + 24, e->size);
		put16(h + 28, (uint32_t)nl);
		put32(h + 42, ofs[k]);
		if (fwrite(h, 1, 46, o) != 46 || fwrite(e->name, 1, nl, o) != nl)
			r = SZ_ERROR_WRITE;
		cd += 46 + nl;
	}
	if (!r) {
		const size_t cl = strlen(s->stamp);
		memset(h, 0, 22);
		put32(h, 0x06054b50);
		put16(h + 8, (uint32_t)z->count);
		put16(h + 10, (uint32_t)z->count);
		put32(h + 12, (uint32_t)cd);
		put32(h + 16, (uint32_t)pos);
		put16(h + 20, (uint32_t)cl);
		if (fwrite(h, 1, 22, o) != 22 || fwrite(s->stamp, 1, cl, o) != cl || fflush(o))
			r = SZ_ERROR_WRITE;
	}
	z7_free(ofs);
	z7_free(crcs);
	z7_free(buf);
	if (fclose(o) && !r)
		r = SZ_ERROR_WRITE;
	return r;
}

// the archive extracted into one buffer (no cache folder, or the card is full)
static SRes load_mem(rbx_zip *z)
{
	z7 *s = z->s7;
	const CSzArEx *db = &s->db;
	const CSzAr *ar = &db->db;
	uint64_t *base = (uint64_t *)z7_alloc(((size_t)ar->NumFolders + 1) * sizeof(uint64_t)), total = 0;
	if (!base)
		return SZ_ERROR_MEM;
	for (uint32_t f = 0; f < ar->NumFolders; f++) {
		base[f] = total;
		total += SzAr_GetFolderUnpackSize(ar, f);
	}
	SRes r = SZ_OK;
	int last = -1;
	if (total > 0x7fffffff || !(s->mofs = (uint64_t *)z7_alloc((z->count ? (size_t)z->count : 1) * sizeof(uint64_t))) ||
	    !(s->mem = (uint8_t *)z7_alloc(total ? (size_t)total : 1)))
		r = SZ_ERROR_MEM;
	for (uint32_t f = 0; f < ar->NumFolders && !r; f++) {
		const uint64_t size = SzAr_GetFolderUnpackSize(ar, f);
		if (size)
			r = SzAr_DecodeFolder(ar, f, &s->look.vt, db->dataPos, s->mem + base[f], (size_t)size, &s_alloc);
		progress(base[f] + size, total, &last);
	}
	for (int k = 0; k < z->count && !r; k++) {
		const uint32_t fi = s->file[k], f = db->FileToFolder[fi];
		const uint32_t size = z->e[k].size;
		s->mofs[k] = f == (uint32_t)-1 ? 0 : base[f] + (db->UnpackPositions[fi] - db->UnpackPositions[db->FolderToFile[f]]);
		if (s->mofs[k] + size > total)
			r = SZ_ERROR_ARCHIVE;
		else if (SzBitWithVals_Check(&db->CRCs, fi) && (uint32_t)crc32(0, s->mem + s->mofs[k], size) != db->CRCs.Vals[fi])
			r = SZ_ERROR_CRC;
	}
	z7_free(base);
	if (r) {
		z7_free(s->mem);
		z7_free(s->mofs);
		s->mem = NULL;
		s->mofs = NULL;
	}
	return r;
}

static int cache_valid(const char *path, const char *stamp)
{
	FILE *fp = fopen(path, "rb");
	if (!fp)
		return 0;
	const size_t cl = strlen(stamp);
	uint8_t t[22 + sizeof(((z7 *)0)->stamp)];
	int ok = 0;
	if (!fseek(fp, -(long)(22 + cl), SEEK_END) && fread(t, 1, 22 + cl, fp) == 22 + cl)
		ok = le32(t) == 0x06054b50 && le16(t + 20) == cl && !memcmp(t + 22, stamp, cl);
	fclose(fp);
	return ok;
}

// the cache zip as the source when its entries are the archive's
static int use_cache(rbx_zip *z, const char *cpath)
{
	rbx_zip *dz = rbx_zip_open(cpath);
	int ok = dz && !dz->s7 && dz->count == z->count;
	for (int i = 0; ok && i < z->count; i++)
		ok = dz->e[i].method == 0 && dz->e[i].size == z->e[i].size && (!z->e[i].crc || dz->e[i].crc == z->e[i].crc);
	if (!ok) {
		rbx_zip_close(dz);
		return 0;
	}
	for (int i = 0; i < z->count; i++)
		if (!z->e[i].crc)
			z->e[i].crc = dz->e[i].crc;
	z->s7->dz = dz;
	return 1;
}

// the caches (and half-written ones) of the archives not open now are deleted
static void clean_caches(const char *dir)
{
	for (int round = 0; round < 8; round++) {
		char names[16][160];
		int n = 0;
		DIR *dp = opendir(dir);
		if (!dp)
			return;
		struct dirent *de;
		while (n < 16 && (de = readdir(dp)) != NULL) {
			const char *nm = de->d_name;
			const size_t l = strlen(nm);
			if (l < 11 || l >= sizeof(names[0]) || strncmp(nm, "rbx7z_", 6) ||
			    (strcmp(nm + l - 4, ".zip") && strcmp(nm + l - 4, ".tmp")))
				continue;
			z7_lock();
			int keep = s_open_over > 0;
			for (int k = 0; k < Z7_OPEN_MAX && !keep; k++)
				keep = s_open[k] && strlen(s_open[k]->base) == l - 10 && !strncmp(s_open[k]->base, nm + 6, l - 10);
			z7_unlock();
			if (!keep)
				memcpy(names[n++], nm, l + 1);
		}
		closedir(dp);
		for (int k = 0; k < n; k++) {
			char p[512];
			if (snprintf(p, sizeof(p), "%s%s", dir, names[k]) < (int)sizeof(p))
				remove(p);
		}
		if (n < 16)
			return;
	}
}

int rbx_zip_prepare(rbx_zip *z)
{
	if (!z)
		return -1;
	z7 *s = z->s7;
	if (!s)
		return 0;
	if (s->state)
		return s->state > 0 ? 0 : -1;
	char dir[256], cpath[512], tpath[512];
	z7_lock();
	snprintf(dir, sizeof(dir), "%s", s_cache);
	z7_unlock();
	SRes r = SZ_ERROR_WRITE;
	if (dir[0]) {
		snprintf(cpath, sizeof(cpath), "%srbx7z_%s.zip", dir, s->base);
		snprintf(tpath, sizeof(tpath), "%srbx7z_%s.tmp", dir, s->base);
		if (cache_valid(cpath, s->stamp) && use_cache(z, cpath))
			r = SZ_OK;
		else {
			clean_caches(dir);
			if ((r = write_cache(z, tpath)) == SZ_OK) {
				remove(cpath);
				if (rename(tpath, cpath) || !use_cache(z, cpath))
					r = SZ_ERROR_WRITE;
			}
			if (r) {
				remove(tpath);
				remove(cpath);
			}
		}
	}
	if (r == SZ_ERROR_WRITE)   // (no cache folder, or it cannot be written: in memory)
		r = load_mem(z);
	if (r)
		s->err = sres_text(r);
	// (the header, its buffer and the archive are no longer needed)
	SzArEx_Free(&s->db, &s_alloc);
	s->db_open = 0;
	z7_free(s->look.buf);
	s->look.buf = NULL;
	fclose(z->fp);
	z->fp = s->fp = NULL;
	s->state = r ? -1 : 1;
	return r ? -1 : 0;
}

static int z7_source(rbx_zip *z, rbx_zip **dz, const uint8_t **mem, int i)
{
	if (rbx_zip_prepare(z))
		return -1;
	*dz = z->s7->dz;
	*mem = *dz ? NULL : z->s7->mem + z->s7->mofs[i];
	return 0;
}
