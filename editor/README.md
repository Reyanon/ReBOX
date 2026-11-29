# ReBOX theme editor

A web editor for ReBOX UI themes (see `THEMES.md`). Open `index.html` in a browser
(or https://reyanon.github.io/ReBOX/editor/): one self-contained file, no build step.

The stage is the Vita screen 1:1 (960x544); click any part of the game list's screen to change it.
**Export ZIP** makes the theme package `<id>.zip` (`<id>/<id>.json`, `manifest.json`, pictures, music): copy it to
`ux0:data/rebox/themes/` (or unpack it there as a folder), restart ReBOX and choose it in Settings > Theme.
**Export JSON** makes one `<id>.json` with the pictures embedded.

**Game list > Title scrolling** sets `list.marquee`: the cursor row's title scrolls when it is cut off (speed, hold), shown moving on the stage.

**Footer** (and **Button pills**) choose the footer's buttons and their order (play, favorite, search, filter, info,
about, options) and their place: `align` left at `x`, centre or right before the gear, and the `gap`; both panels change
the same keys. The stage draws the key names that are words (SELECT, START, L, R, Up ...) in a thin rounded outline,
as the app does, and measures them the same way.

A **text**'s `wrap lines` (`wrap`, on by default) lets it take more than one line; off, it is always one line cut with
"...". Only `"wrap": false` is written.

**File > Templates** starts from a shipped theme: Default, Snap First, Modern Text and Sunset are built into the page;
**Pandora** (pictures, font Barlow Condensed under the SIL OFL, music and a cursor sound) is fetched from
`templates/pandora/` next to the page and opened as its ZIP would be, so it works from the web page, not from a
local `index.html` opened as a file.
