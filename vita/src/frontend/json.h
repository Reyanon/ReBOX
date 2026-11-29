// The little JSON the GitHub release lists need (the update check, the theme store): plain C, no system calls, so the
// PC can test it. This file is part of ReBOX. GPL-2.0-or-later.
#ifndef RBX_FRONTEND_JSON_H
#define RBX_FRONTEND_JSON_H

#include <stddef.h>

// the string value of the first "key" inside [p, e) (unescaped into out, UTF-8); 0 if absent or not a string
int rbx_json_str(const char *p, const char *e, const char *key, char *out, size_t outsz);
// the end of the JSON object or array starting at p (strings skipped): just past its closing bracket, else e
const char *rbx_json_end(const char *p, const char *e);
// the member "key" of the object starting at p ('{'): its own, not one inside its values. Returns the key's opening
// quote (rbx_json_str from there reads its value), NULL if absent
const char *rbx_json_key(const char *p, const char *e, const char *key);
// the value of a member found by rbx_json_key: its first character after the ':' (NULL if none)
const char *rbx_json_value(const char *key, const char *e);

#endif
