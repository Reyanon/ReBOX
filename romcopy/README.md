# rebox-romcopy

Copies the ROM sets ReBOX runs from your MAME ROM collection to the ReBOX roms folder on
the Vita's memory card, so you do not have to copy a whole 137 GB MAME set. It can also fetch
snaps, box art and marquees for the games you copy.

- At every start it fetches the ROM list (`rebox_romlist.json`) of the latest ReBOX release
  when it is newer than the cached one. It also tells you when a newer rebox-romcopy is out.
  Offline, the list cached by the last online start is used; on a first start without a
  network, *Open list file...* (or `--romlist`) takes a `rebox_romlist.json` from a release.
- Sources: any MAME ROM folders of `.zip` or `.7z` archives: non-merged, split or merged sets
  (BIOS archives such as `neogeo.zip` and device archives are used too). Subfolders are searched;
  broken archives are skipped with a warning.
- It scans the target like clrmamepro: every set (`<set>.zip` or `<set>.7z`) is complete,
  incomplete (missing files listed) or missing; files that are no ReBOX set are reported as
  unknown (never deleted). When a set has both, ReBOX uses the `.zip`; the `.7z` is reported.
- Output: sets are written as `.zip` (the default) or `.7z` (*Write sets as* in Settings,
  `--format 7z`). The 7z files are solid LZMA2 with a dictionary of at most 16 MB.
- Fixing: a source archive of the same kind with exactly the set's files is copied as it is;
  otherwise the set is built from the files found anywhere in the sources (matched by CRC and
  size), under the names ReBOX expects. Zip entries go into a zip without recompressing; files
  from 7z archives are unpacked and packed again. An incomplete set in the other format is
  rebuilt in the chosen one and its old file removed. Every file is written under a temporary
  name and renamed when complete.
- The ReBOX sets are non-merged: each holds all the files its game needs (parent and BIOS
  files included).

## Download

| System | File |
|---|---|
| Windows x64 | [rebox-romcopy-v1.2.3-windows-x64.zip](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.3/rebox-romcopy-v1.2.3-windows-x64.zip) |
| macOS (Apple silicon) | [rebox-romcopy-v1.2.3-macos-arm64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.3/rebox-romcopy-v1.2.3-macos-arm64.tar.gz) |
| macOS (Intel) | [rebox-romcopy-v1.2.3-macos-x64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.3/rebox-romcopy-v1.2.3-macos-x64.tar.gz) |
| Linux x64 | [rebox-romcopy-v1.2.3-linux-x64.tar.gz](https://github.com/Reyanon/ReBOX/releases/download/romcopy-v1.2.3/rebox-romcopy-v1.2.3-linux-x64.tar.gz) |

- **Windows**: unzip it anywhere and run `rebox-romcopy.exe`. No installer or runtime is needed. The first time,
  Windows may warn about an unknown publisher: click *More info*, then *Run anyway*.
- **macOS**: extract it, then in Terminal: `xattr -d com.apple.quarantine rebox-romcopy` (the program is not signed;
  without this macOS refuses to open it) and `./rebox-romcopy`. After that a double-click opens it too.
- **Linux**: extract it and run `./rebox-romcopy`. The window needs X11 or Wayland with OpenGL; the folder dialogs use
  the XDG desktop portal.

## Use

**Window**: start it with no arguments (e.g. a double-click). It checks the latest ReBOX
release's ROM list. The window reads top to bottom:

1. **Sources** and **Target**: add your MAME ROM folders and pick the target folder (both are
   remembered). The folder button next to each path opens it.
2. **Scan** checks the target and plans the copies (F5; it turns into **Stop** while working,
   Esc also stops). **Copy** writes the ticked sets, or every set that can be completed when
   none is ticked. **Artwork** turns the picture download on or off. The box on the right
   searches by name, title, manufacturer or board.
3. The systems on the left (the tabs of the Vita app: SNK, Psikyo, Taito and so on) and the
   sets on the right. A system's box ticks all its games; a click on its name shows only that
   system. The set table shows title, manufacturer, board, parent, files and status
   (complete / will copy / will build / cannot complete / unknown file), with status filters
   above it. Click a column header to sort, click again to reverse; the table starts sorted by
   system, then set name. Both tables remember their order.
4. The selected set: its missing files and its snap, box art and marquee. Click a picture to
   see it large (a click, Esc or the close button closes it).
5. The status bar: what the scan found or the progress, and how many sets are ticked.

**Genres and ratings**: each set shows its genre (the Vita app's genres, from catver.ini) and
its rating, bestgames.ini's band as half stars (0.5 "Worst" to 5 "Best Games"). The **Genre**
drop-down filters the set table by genre and the **Rating** column sorts it by rating. Click the stars in a set's details to give your own rating (half stars: the left or
right half of a star); a right click goes back to bestgames.ini's. Each copy also writes the
ratings, yours over bestgames.ini's, to `data/rebox/ratings.txt` next to the roms folder: the
Vita app shows them (stars in the details, the *Rating* grouping, the themes' `rating` / `stars`). Ratings changed on the Vita (its Info) come back into ROM Copy at the next copy.

**Art column**: S (snap), B (box art) and M (marquee) of each set: bright when the picture is in
the art folder, dim when it can be fetched from libretro-thumbnails, blank when there is none.
The column sorts like the others.

**Collections**: the **Collection** menu saves the ticked sets under a name (a small `.rbxcol`
file), with the sources, the target, the artwork folders and kinds and the copy options, and
opens them again (then scans); the recent ones are listed there, and the collection open when the
tool closed opens again at start (it can be turned off in the same menu). **New collection**
clears the ticks and closes the collection, as on the first run. A collection copies nothing by itself.

Double-click a set to copy it with its artwork; if the set is complete already, only the
missing pictures are fetched. Rows can be picked several at a time (Ctrl+click, Shift+click,
Ctrl+A): **Space** ticks / clears them, **Enter** copies them.

Right-click menus:

- a set: Copy this set (ROM + art), Get artwork only, Check / Uncheck, Check all in its
  system, Open target folder, Copy set name
- a system: Check all, Uncheck all, Show only this system, Copy this system
- a picture: View large, Open the image file, Open its folder

**Settings** (top right) holds the rest: No clones, Partial, Verify, *Write sets as* (ZIP / 7z), the
artwork kinds and their folders, the ROM list (*Reload latest*, *Open list file...*),
*Save report...* and *Check for updates*. The ticks, options and folders are remembered.

When a newer rebox-romcopy is out, a line at the top offers **Update...**: after you confirm,
it downloads the file for your system from the release, replaces the program and starts it
again. If the release has no file for your system, the release page opens instead. It never
updates without your click.

**Command line**: any argument runs it without the window (folders not given come from the
last run). On Windows the program is a window app: in a console it prints to that console,
but `cmd`/PowerShell do not wait for it. Use `start /wait rebox-romcopy ...` or pipe its output
(e.g. `| more`) to wait.

```
rebox-romcopy -s D:\mame\roms -t F:\data\rebox\roms --dry-run      # plan only
rebox-romcopy -s D:\mame\roms -s D:\mame\bios -t F:\data\rebox\roms  # copy what is missing
rebox-romcopy -s ~/mame/roms -t /Volumes/VITA/data/rebox/roms --no-clones --report report.txt
rebox-romcopy -s ~/mame/roms -t /media/me/VITA/data/rebox/roms --sets pbobble,bublbobl,rastan
rebox-romcopy -s D:\mame\roms -t F:\data\rebox\roms --tabs snk,psikyo --art snap,boxart
```

| Option | |
|---|---|
| `-s, --source DIR` | MAME ROM folder (repeat for more) |
| `-t, --target DIR` | the ReBOX roms folder |
| `-n, --dry-run` | scan and show the plan, write nothing |
| `--sets a,b,c` | only these sets |
| `--tabs snk,psikyo` | only the sets of these systems (the Vita app's tabs, any case) |
| `--art snap,boxart,marquee` | also get this artwork for the sets complete in the target |
| `--snap-dir DIR`, `--boxart-dir DIR`, `--marquee-dir DIR` | save that artwork in this folder instead of the default one |
| `--no-clones` | parent sets only |
| `--report FILE` | the full lists (every set, the missing file names) in a text file |
| `--partial` | also write sets that stay incomplete, when they gain some of their own files (not only BIOS files) |
| `--verify` | unpack every written file and check the CRCs |
| `--format zip\|7z` | write sets as zip or 7z (default: the window's setting, zip at first) |
| `--romlist FILE` | use this `rebox_romlist.json` (or work offline with `--offline`) |
| `-j, --jobs N` | archives read at once while scanning (default 4) |

## Artwork

The pictures come from the [libretro-thumbnails](https://github.com/libretro-thumbnails/MAME)
MAME collection on GitHub: snaps from `Named_Snaps`, box art from `Named_Boxarts`, and logos from
`Named_Logos` as marquees (libretro has no MAME marquees). In the window, turn **Artwork** on and
choose the kinds in Settings; **Copy** then also gets the pictures of the sets it writes and of the
ticked sets already in the target. *Get artwork only* in a set's right-click menu gets them alone.

- A set uses the picture named after its title, else its parent's title, else one with the same
  title before the first bracket (a World or US one first). About 80 to 90% of the sets have a snap.
  The report lists the sets with no picture.
- Pictures larger than 512 px are scaled down to fit and saved as PNG in `data/rebox/snap`,
  `data/rebox/boxart` and `data/rebox/marquee` next to the roms folder. If the target folder is
  not called `roms`, these folders are made inside it. Each kind can go to another folder: set it
  in Settings, or use `--snap-dir`, `--boxart-dir`, `--marquee-dir` (the command line uses the
  folders set in the window when these are not given). The previews look there too.
- Files already in the target are skipped. Downloads go one at a time and are kept in a cache
  folder on the computer, so no picture is downloaded twice. The list of files is asked from GitHub
  at most once a day.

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
