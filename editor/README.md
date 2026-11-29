# ReBOX theme editor

A web editor for ReBOX UI themes (see `THEMES.md`). Open `index.html` in a browser
(or https://reyanon.github.io/ReBOX/editor/): one self-contained file, no build step.

The stage is the Vita screen 1:1 (960x544); click any part of the game list's screen to change it.
**Export ZIP** makes the theme package `<id>.zip` (`<id>/<id>.json`, `manifest.json`, pictures, music): copy it to
`ux0:data/rebox/themes/` (or unpack it there as a folder), restart ReBOX and choose it in Settings > Theme.
**Export JSON** makes one `<id>.json` with the pictures embedded.
