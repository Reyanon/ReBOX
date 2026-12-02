# rebox-romcopy

Copies the ROM sets ReBOX runs from your MAME ROM collection to the ReBOX roms folder on
the Vita's memory card — instead of copying a whole 137 GB MAME set.

- At every start it fetches the ROM list (`rebox_romlist.json`) of the latest ReBOX release
  when it is newer than the cached one. It also tells you when a newer rebox-romcopy is out.
  Offline, the list cached by the last online start is used; on a first start without a
  network, *Open list file...* (or `--romlist`) takes a `rebox_romlist.json` from a release.
- Sources: any MAME ROM folders — non-merged, split or merged sets (BIOS zips such as
  `neogeo.zip` and device zips are used too). Subfolders are searched; broken zips are skipped
  with a warning.
- It scans the target like clrmamepro: every set is complete, incomplete (missing files listed)
  or missing; zips that are no ReBOX set are reported as unknown (and only deleted with
  `--remove-unknown`).
- Fixing: a source zip with exactly the set's files is copied as it is; otherwise
  `<set>.zip` is built from the files found anywhere in the sources (matched by CRC and size),
  copying the compressed data without recompressing, under the names ReBOX expects. Every
  zip is written under a temporary name and renamed when complete.
- The ReBOX zips are non-merged: each holds all the files its game needs (parent and BIOS
  files included).

## Download

| System | File |
|---|---|
| Windows x64 | [rebox-romcopy-v1.0.0-windows-x64.zip](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.0.0/rebox-romcopy-v1.0.0-windows-x64.zip) |
| macOS (Apple silicon) | [rebox-romcopy-v1.0.0-macos-arm64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.0.0/rebox-romcopy-v1.0.0-macos-arm64.tar.gz) |
| macOS (Intel) | [rebox-romcopy-v1.0.0-macos-x64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.0.0/rebox-romcopy-v1.0.0-macos-x64.tar.gz) |
| Linux x64 | [rebox-romcopy-v1.0.0-linux-x64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.0.0/rebox-romcopy-v1.0.0-linux-x64.tar.gz) |

- **Windows**: unzip it anywhere and run `rebox-romcopy.exe`. No installer or runtime is needed. The first time,
  Windows may warn about an unknown publisher: click *More info*, then *Run anyway*.
- **macOS**: extract it, then in Terminal: `xattr -d com.apple.quarantine rebox-romcopy` (the program is not signed;
  without this macOS refuses to open it) and `./rebox-romcopy`. After that a double-click opens it too.
- **Linux**: extract it and run `./rebox-romcopy`. The window needs X11 or Wayland with OpenGL; the folder dialogs use
  the XDG desktop portal.

## Use

**Window**: start it with no arguments (e.g. a double-click). It checks the latest ReBOX
release's ROM list, then: add your MAME ROM folders, pick the target folder (both are
remembered), choose the options and press **Scan**. The table lists every set (title, manufacturer,
ReBOX board, parent, status: complete / will copy / will build / cannot complete / unknown zip)
with a status filter and a search box (name, title, manufacturer or board);
select a set to see its missing files. **Fix** copies and builds what can be completed;
to write only some sets, tick their boxes (the header box ticks every set shown) and press
**Copy checked**, or double-click a set to write just that one. Rows can be picked several at
a time (Ctrl+click, Shift+click, Ctrl+A): **Space** ticks / clears the picked sets, **Enter**
writes them.
**Stop** cancels cleanly (the zip being written is removed), **Save report** writes the full
lists to a text file.

**Command line**: any argument runs it without the window (folders not given come from the
last run). On Windows the program is a window app: in a console it prints to that console,
but `cmd`/PowerShell do not wait for it — use `start /wait rebox-romcopy ...` or pipe its output
(e.g. `| more`) to wait.

```
rebox-romcopy -s D:\mame\roms -t F:\data\rebox\roms --dry-run      # plan only
rebox-romcopy -s D:\mame\roms -s D:\mame\bios -t F:\data\rebox\roms  # copy what is missing
rebox-romcopy -s ~/mame/roms -t /Volumes/VITA/data/rebox/roms --no-clones --report report.txt
rebox-romcopy -s ~/mame/roms -t /media/me/VITA/data/rebox/roms --sets pbobble,bublbobl,rastan
```

| Option | |
|---|---|
| `-s, --source DIR` | MAME ROM folder (repeat for more) |
| `-t, --target DIR` | the ReBOX roms folder |
| `-n, --dry-run` | scan and show the plan, write nothing |
| `--sets a,b,c` | only these sets |
| `--no-clones` | parent sets only |
| `--report FILE` | the full lists (every set, the missing file names) in a text file |
| `--remove-unknown` | delete the target's zips that are no ReBOX set |
| `--partial` | also write sets that stay incomplete, when they gain some of their own files (not only BIOS files) |
| `--verify` | unpack every written zip and check the CRCs |
| `--romlist FILE` | use this `rebox_romlist.json` (or work offline with `--offline`) |
| `-j, --jobs N` | zips read at once while scanning (default 4) |

## Reaching the Vita's card

The target is an ordinary folder, so the card has to be mounted on the computer:

- **VitaShell USB**: in VitaShell press SELECT (USB connection), plug the Vita in; the card
  (`ux0:`) appears as a drive. The target is `<drive>/data/rebox/roms`
  (e.g. `F:\data\rebox\roms`, `/Volumes/<name>/data/rebox/roms`).
- **A card reader** with an SD2Vita / microSD card: the same `data/rebox/roms` folder on it.

Copying over FTP (VitaShell, port 1337) is not supported yet.

## Build

```
cargo build --release
```

Releases have `romcopy-v*` tags. `.github/workflows/romcopy.yml` builds Windows x64, macOS
x64/arm64 and Linux x64 (run by hand for now). On Linux the window needs X11 or Wayland with OpenGL; folder
dialogs use the XDG desktop portal.

License: GPL-3.0-or-later, part of [ReBOX](https://github.com/Reyanon/ReBOX).
