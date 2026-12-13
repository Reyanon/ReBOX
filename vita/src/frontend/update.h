// Update check and install from the GitHub releases of Reyanon/rebox (ported from ReSys12 / ReST-V)
#ifndef RBX_FRONTEND_UPDATE_H
#define RBX_FRONTEND_UPDATE_H

#include <stddef.h>

// start the check on its own thread (network, GitHub API); nothing when the measuring tools started the app
void rbx_update_check_start(void);
// 1 once a release newer than this build (and not skipped) is known
int rbx_update_ready(void);
const char *rbx_update_version(void); // its tag, e.g. "v0.1.2"
const char *rbx_update_notes(void);   // the notes of every newer release, newest first (plain text, one line per '\n')
void rbx_update_skip(void);           // do not offer this version again
// download, unpack and hand over to the kernel helper (does not return then). progress(stage, percent) is called
// while it runs (percent -1: unknown, -2: the stage text alone). Returns a message on failure
const char *rbx_update_install(void (*progress)(const char *stage, int percent));
// Content Download (user 11-25): a file of the content release (GitHub Reyanon/ReBOX, tag "resources") downloaded to path
// (written beside it first, then put in place). NULL = done, else a message
#define RBX_CONTENT_URL "https://github.com/Reyanon/ReBOX/releases/download/resources/"
const char *rbx_content_download(const char *url, const char *path, void (*progress)(const char *stage, int percent));
// the same for any file: magic, the bytes it must start with (NULL: any); progress may be NULL (then a 30 s limit
// for a stalled read instead of the long one). Any thread; one request runs at a time
const char *rbx_http_download(const char *url, const char *path, const char *magic,
                              void (*progress)(const char *stage, int percent));
// GET url (https, redirects followed) into memory: *out malloc'd and NUL-ended (free it), *len its size; 1 when done
int rbx_http_fetch(const char *url, char **out, size_t *len, long timeout_s);
// 1 when the app started without the enlarged memory mode (set in main before the check starts): an install made from
// an older VPK. Only a VPK install changes it, so the list asks for one and the in-app update stays off
extern int rbx_mem_reinstall;
// called just before the install exits the app (the PS button back to the system)
extern void (*rbx_update_before_exit)(void);

#endif
