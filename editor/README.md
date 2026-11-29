# ReBOX theme editor

A web editor for ReBOX layout themes (`theme.json`, see `THEMES.md`). Open `index.html` in a browser
(or https://reyanon.github.io/ReBOX/editor/): one self-contained file, no build step.

The stage is the Vita screen 1:1 (960x544). Pictures are embedded in the theme as base64 PNG, so the exported
theme is one file: copy it to `ux0:data/rebox/themes/<id>.json` (or `<id>/theme.json`), restart ReBOX and
choose it in Settings > Theme.
