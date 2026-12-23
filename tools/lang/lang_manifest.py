#!/usr/bin/env python3
# The VPK's language file list: app0:lang/index.txt, one line "<name> <hash>" per lang/*.json.
# <hash> is the app's text_hash (vita/src/frontend/lang.c): 32-bit FNV-1a over the bytes up to the first NUL.
# The app then compares its data folder against this list without reading the 267 files in app0:lang/.
# Usage: lang_manifest.py <out file> <json files...>. This file is part of ReBOX. GPL-2.0-or-later.
import os
import sys


def text_hash(b):
    h = 2166136261
    for c in b:
        if c == 0:
            break
        h = ((h ^ c) * 16777619) & 0xFFFFFFFF
    return h


def main():
    out, files = sys.argv[1], sys.argv[2:]
    lines = []
    for f in sorted(files, key=os.path.basename):
        with open(f, 'rb') as fh:
            b = fh.read()
        if not b:   # read_all() skips empty files
            continue
        lines.append('%s %08x\n' % (os.path.basename(f), text_hash(b)))
    with open(out, 'w', newline='') as fh:
        fh.write(''.join(lines))


if __name__ == '__main__':
    main()
