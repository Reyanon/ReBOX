/*  Minimal zip reader (stored and deflate entries, central directory) for ROM sets, and .7z archives.
    This file is part of ReBOX. GPL-2.0-or-later.
*/
#ifndef RBX_ZIP_H
#define RBX_ZIP_H

#include <stddef.h>
#include <stdint.h>

typedef struct {
	char name[128];
	uint32_t crc, size, csize, offset;
	uint16_t method;
} rbx_zip_entry;

typedef struct rbx_zip rbx_zip;

rbx_zip *rbx_zip_open(const char *path);
void rbx_zip_close(rbx_zip *z);
int rbx_zip_count(const rbx_zip *z);
const rbx_zip_entry *rbx_zip_get(const rbx_zip *z, int i);
// find by CRC first (size must match), then by name (case-insensitive, path ignored). -1 if missing
int rbx_zip_find(const rbx_zip *z, const char *name, uint32_t crc, uint32_t size);
// read a whole entry into out (entry size bytes). 0 = ok
int rbx_zip_read(rbx_zip *z, int i, uint8_t *out);
// read an entry in pieces through cb (non-zero from cb stops it). 0 = ok, the whole entry passed
int rbx_zip_read_cb(rbx_zip *z, int i, int (*cb)(void *user, const uint8_t *data, uint32_t len), void *user);
// read an entry in order by the caller's pieces (several streams of one zip may be read in turn): NULL = not readable.
// read: the bytes given (len, fewer only at the end), -1 on an error; crc: of the bytes read so far
typedef struct rbx_zip_stream rbx_zip_stream;
rbx_zip_stream *rbx_zip_stream_open(rbx_zip *z, int i);
int rbx_zip_stream_read(rbx_zip_stream *s, uint8_t *dst, uint32_t len);
uint32_t rbx_zip_stream_crc(const rbx_zip_stream *s);
void rbx_zip_stream_close(rbx_zip_stream *s);
// .7z archives open the same way (listed from their header, nothing decompressed). rbx_zip_prepare extracts one once
// (into <cache dir>rbx7z_<name>.zip, reused while the archive is unchanged, or into memory without a cache folder);
// the reads call it themselves. 0 = ok (always for a zip); rbx_zip_error: why not
int rbx_zip_prepare(rbx_zip *z);
int rbx_zip_is_7z(const rbx_zip *z);
const char *rbx_zip_error(const rbx_zip *z);
const char *rbx_zip_7z_name(const rbx_zip *z);   // (the archive's file name without ".7z")
void rbx_zip_set_cache_dir(const char *dir);   // ('/' at the end, NULL = in memory)
void rbx_zip_set_progress(void (*cb)(int permille, void *user), void *user);   // (the extraction, may be NULL)
long rbx_zip_live(void);                // (the 7z code's allocations still held: tests)
size_t rbx_zip_peak_bytes(int reset);   // (the most bytes it held at once)
// helpers for the frontends (update packages)
static inline const char *rbx_zip_entry_path(const rbx_zip *z, int i) { const rbx_zip_entry *e = rbx_zip_get(z, i); return e ? e->name : ""; }
static inline uint32_t rbx_zip_entry_size(const rbx_zip *z, int i) { const rbx_zip_entry *e = rbx_zip_get(z, i); return e ? e->size : 0; }

#endif
