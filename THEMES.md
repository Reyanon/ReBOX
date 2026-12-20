# ReBOX UI themes

A UI theme describes the whole game list screen. It can change:

- the background: the neon corridor (its speed, density, colour and more) or a gradient
- the header, the maker tabs, the boards column, the game list and the footer
- the look of the cursor bar and of the buttons ("pills")
- any text on the screen (labels)
- the snap (video or picture), the box art and the marquee: three separate objects, each placed where you like
- pictures and music of the theme's own
- which layer is drawn over which (z)

The built-in look is a theme too: `default/default.json` writes out every key with its value. A theme of your own
only needs the keys it changes.

You can make a theme in a text editor, or in the **theme editor** in your web browser:
**https://reyanon.github.io/ReBOX/editor/**

## Choosing a theme

Open the options in the game list (START), then **Settings > Theme**. ReBOX comes with one theme, **ReBOX**: the
usual list, the boards at the left, the games at the right; the game you rest on grows and shows its snap. Its file,
`default/default.json`, writes out every key: copy it to start a theme of your own, or make one in the theme editor.

## Where themes live

A theme is a folder in `ux0:data/rebox/themes/`. The folder holds the theme's main file, a small `manifest.json`
and its pictures and music:

```
ux0:data/rebox/themes/
  mint/
    manifest.json        { "name": "Mint", "author": "Me", "version": 1, "main": "mint.json" }
    mint.json            the theme
    cabinet.png          a picture it uses
    mint.wav             its music
  neon.zip               a theme folder in a zip: read as it is
```

- `manifest.json` gives the name shown in **Settings > Theme**. ReBOX reads only the manifests to list the themes;
  the main file is read when you choose the theme. `main` names the main file; without it, ReBOX looks for
  `<folder>.json`, then `theme.json`.
- A theme can stay zipped: put `mint.zip` (with the `mint` folder inside, or its files at the top) in the themes folder.
  ReBOX unpacks its pictures and music once into `themes/.zip/mint/`.
- ReBOX copies its own theme to `ux0:data/rebox/themes/default/` the first time it starts, as an example. It never
  overwrites a file you have edited.
- Restart ReBOX after adding a theme.

## The theme editor

**https://reyanon.github.io/ReBOX/editor/**

- Its stage is the Vita's screen at 1:1 (960 x 544), drawn as on the Vita.
- Move and resize every part with the mouse, or type the numbers in. Set the layers' order (z).
- Load PNG pictures and a WAV file.
- **Export** saves the theme folder as a zip (`mint.zip`): copy it to `ux0:data/rebox/themes/` as it is.
  **Import** opens a zip, a folder or a single JSON file.

## Writing a theme

The main file is JSON:

- Lines starting with `//` are comments.
- Every key is optional: what you leave out stays as in `default/default.json`.
- Positions and sizes are in pixels of the Vita's screen: 960 wide, 544 high. `x` counts from the left, `y` from
  the top.

A small example:

```json
// The list at the left, the snap at the right, no maker tabs
{
  "name": "My theme",
  "tabs": { "show": false },
  "boards": { "show": false },
  "list": { "width": 440, "focus": { "mode": "bar" } },
  "snap": { "x": 470, "y": 70, "width": 470, "height": 352 },
  "texts": [
    { "bind": "title", "x": 470, "y": 440, "width": 470 }
  ]
}
```

### Colours

A colour is one of the palette's, or written as `"#RRGGBB"` or `"#RRGGBBAA"` (`AA`: `00` clear to `FF` solid):

| Name | What it is |
|---|---|
| `text` | White text. |
| `item` | The list's text. |
| `dim` | Quieter text. |
| `accent` | The highlight colour. |
| `edge` | Lines and outlines. |
| `panel` | A dark panel, slightly see-through. |
| `hilite` | The cursor bar's colour. |
| `none` | Nothing (no border, for example). |

`palette` sets the colours:

- left out: Graphite.
- a name: `Red`, `Blue`, `Green`, `Purple`, `Orange`, `Graphite`, `Pink`.
- seven colours of its own (any left out are Graphite's):

```json
"palette": {
  "top": "#101418", "bottom": "#1C232B", "panel": "#161C22",
  "accent": "#5EE6D0", "dim": "#8A97A3", "item": "#D8DEE4", "edge": "#3A4854"
}
```

`top` and `bottom` make the background gradient. A theme with seven colours of its own always keeps them; in the others the user can choose another palette by name (Settings > Theme > Menu colors).

### `background`

| Key | Default | What it does |
|---|---|---|
| `type` | `"neon"` | `"neon"`: the moving neon corridor. `"gradient"`: the palette's top and bottom colours. |
| `gradient` | the palette's | With `"type": "gradient"`: `{ "colors": ["#203040", "#101418"], "angle": 0, "reverse": false, "style": "linear" }`. 2 to 6 colours, evenly spaced; `angle` in degrees (0: top to bottom, 90: left to right); `reverse` turns it round; `"radial"` goes from the middle to the corners. |
| `neon` | the user's | The corridor's knobs: `speed` (0-10), `density`, `hue` (degrees; below 0 the palette's), `glow`, `brightness`, `pulses`, `dust`. Any left out are the user's settings. |

### `header`

| Key | Default | What it does |
|---|---|---|
| `show` | `true` | The header band at the top. |
| `height` | `56` | Its height (32 to 120). |
| `band`, `line` | `"#080614C8"`, `"edge"` | The band's colour over the neon corridor, and the line under it. |
| `battery` | `true` | The battery. |
| `battery_color` | `"dim"` | The battery's and its percentage's colour (it turns red below 20% whatever it is). |
| `title` | | `x`, `scale`, `color` of the title ("All games (41/2312)"). |

### `tabs` (the maker tabs)

| Key | Default | What it does |
|---|---|---|
| `show` | `true` | The row of maker tabs under the header (when there is more than one maker). L and R change the maker even when it is hidden. |
| `x`, `y`, `width` | `16`, under the header, to the right edge | Where the row is. With `y` given, the list no longer starts under it. |
| `height` | `40` | The row's height. |
| `text_scale`, `gap` | `0.95`, `6` | The tabs' text size, the space between them. |
| `color`, `active_color` | `"dim"`, `"text"` | The tabs' text, the current tab's text. |
| `indicator` | `"underline"` | How the current tab is marked: `"underline"`, `"pill"` or `"none"`. |
| `indicator_color` | `"accent"` | The underline's or the pill's colour. |

### `boards` (the boards column)

| Key | Default | What it does |
|---|---|---|
| `show` | `true` | The column of boards (or years, genres, makers) at the left. Without it, the group bar is used. |
| `x`, `width` | `0`, `232` | Where the column is. |
| `y`, `height` | the list's band | The band its rows scroll in. |
| `text_scale`, `color`, `active_color` | `1.0`, `"item"`, `"text"` | Its text. |

### `list` (the games)

| Key | Default | What it does |
|---|---|---|
| `x`, `width` | right of the boards, to the right edge | The list's left edge and width (at least 200). |
| `y`, `height` | under the tabs to the footer | The band the rows scroll in. |
| `row_height`, `text_scale`, `color` | `44`, `1.0`, `"item"` | The rows (36 to 72 px high). |
| `focus` | | The row you rest on: `mode` `"grow"` (it grows) or `"bar"` (it stays one line); `details` (`true`: its second line with the maker, year and board); `snap`: the snap inside the grown row, when the theme has no `snap` object — `"left"`, `"right"` or `"none"`, or `{ "side", "fit", "border", "opacity", "fallback", "blank", "delay_ms" }` with the same meanings as the `snap` object's (its box is the row's). |
| `star` | `true` | The star of a favourite, in front of its title (at `text_indent` + 7); the title then moves 22 px right. |
| `uppercase` | `false` | The titles in capitals (the grown cursor row keeps them as they are). |
| `separator` | `"none"` | A colour: a 1 px line under each row (not the cursor's row), from `bar_inset` to `bar_inset` of the list's sides. |
| `text_indent` | `48` | The title's x from the list's left (8 to 200). |
| `bar_inset` | `12` | How far the cursor bar (one line) and the separator stay from the list's left and right (0 to 100). A grown row's bar stays 12 px in. |
| `marquee` | `true` | The cursor row's title, when longer than its room (from `text_indent`, +22 after a favourite's star, to the bar's inset or the play mark), scrolls: it waits `hold` ms, moves left at `speed` px a second until its end shows, waits `hold` ms, jumps back to its start and repeats. Only the cursor row scrolls. `true` / `false`, or `{ "enable": true, "speed": 60, "hold": 1000 }` (`speed` 10 to 300, `hold` 0 to 5000; keys left out keep these defaults). |
| `scrollbar` | `true` | The scroll bar. |
| `index` | `true` | The quick index left of the scroll bar (`#`, `0`-`9`, `A`-`Z`), shown while a finger scrolls the list: a finger on it turns it, and the character in the middle puts the cursor on its first game. `true` / `false`, or an object with the keys below. Left out: shown. |
| `index.show` | `true` | Shown or not. |
| `index.size` | `32` | A button's size (px, 20-60). |
| `index.zoom` | `true` | With a finger on it, the buttons near the middle bigger, smaller to the ends. |
| `index.zoom_max`, `index.zoom_min` | `1.45`, `0.6` | The middle's size and the ends' (times `size`). |
| `index.opacity`, `index.scroll_opacity` | `0.8`, `0.4` | With a finger on it; while a finger scrolls the list. |
| `index.text_scale`, `index.scroll_text_scale` | `1.0`, `0.8` | The letters on the buttons; while the list scrolls (one size, no buttons). |
| `index.radius` | `0.34` | The corners (times the button's size, `0.5` round). |
| `index.fill`, `index.border`, `index.color`, `index.focus` | palette | The buttons, their borders, the letters, the middle one. Left out: the palette's panel, edge, the list's text colour, the accent. |
| `fade` | `20` | How many pixels the rows fade over at the band's top and bottom. |
| `spacing` | `0` | More space between the rows (0 to 40 px). |
| `opacity` | `1` | The rows' (and the boards column's) opacity, 0 to 1. |
| `z` | `10` | The rows' layer (see *Layers*). |

### `focus` (the cursor bar)

| Key | Default | What it does |
|---|---|---|
| `color` | `"hilite"` | Its fill. A colour without its own alpha (`"#RRGGBB"`, `"accent"`) keeps the built-in see-through look. |
| `opacity` | | Its opacity, 0 to 1 (in place of the colour's alpha). |
| `border` | `"none"` | A border colour. |
| `radius` | `6` | Its corners. |
| `glow` | `true` | The blinking glow round it. |
| `shadow` | `true` | The soft shadow under it. |
| `arrow` | `false` | A play mark (a rounded blue square with a white triangle) at the bar's right end. On a one-line bar the title is cut before it. |

### `pill` (buttons)

The footer's buttons, the group bar and a `"pill"` tab indicator.

| Key | Default | What it does |
|---|---|---|
| `color` | `"#00000048"` | The fill. |
| `border`, `border_width` | `"#FFFFFF38"`, `1` | The edge. |
| `radius` | `-1` | The corners; `-1` is round ends with the built-in glass look. |
| `text_color` | `"item"` | The buttons' text. |
| `opacity` | `1` | The pills' opacity, 0 to 1. |

### `footer`

| Key | Default | What it does |
|---|---|---|
| `show` | `true` | The button bar at the bottom. |
| `height` | `40` | Its height (32 to 100). |
| `band`, `line` | as the header | Its band and line. |
| `buttons` | all, in this order | Which buttons and in what order (at most 8): `"play"`, `"favorite"`, `"search"`, `"filter"`, `"info"`, `"about"`, `"options"`. `"options"` shows the button given to the `options` action (START by default) and the word "Options" (`"labels": { "Options": "Menu" }` renames it). Each button shows its action's button: Triangle, Circle, Cross and Square as their symbols, the others (SELECT, START, L, R, Up, Down, Left, Right, RS Up ...) as their name in a thin rounded outline, so "SELECT  Playable" does not read as one word. |
| `gear` | `true` | The settings button at the right. |
| `text_scale` | `1.0` | The buttons' text size. |
| `style` | `"pill"` | `"pill"`: each button in a pill. `"text"`: the words alone, no pills (the gear keeps its own). |
| `align` | `"left"` | `"left"` (from `x`), `"center"` (the middle of the screen) or `"right"` (ending before the gear, or 16 px from the edge without it). |
| `x` | `16` | The first button's x, with `"align": "left"`. |
| `y` | in the band | The buttons' (and the gear's) top, anywhere on the screen. |
| `gap` | `8` | The space between the buttons (0 to 80). |
| `uppercase` | `false` | The buttons' words in capitals. |

### `loading`

The loading screen shown while a game starts. Every part has its place and size:

| Key | What it does |
|---|---|
| `background` | `{ "type": "app" }` (ReBOX's picture), `"color"` (with `"color"`), `"gradient"` (the theme's `background.gradient`, else the palette's), or `"image"` (with `"image": "loading.png"`, a PNG of the theme). `brightness` 0.2 to 1 dims a picture. |
| `title` | The game's name: `show`, `x`, `y` (the line's top), `width`, `scale`, `color`, `align`. |
| `stage` | "Loading ROMs   42%": the same keys, and `loading_text`, `starting_text`, `percent` (show the percentage). |
| `spinner` | `show`, `size` (its radius), `color`; `x`, `y` (its centre) place it on its own, else it follows the stage's text. |
| `bar` | The progress bar: `show`, `x`, `y`, `width`, `height`, `color` and `color2` (its fill, top to bottom), `track_color`, `stripes`, `glow`. |

Colours left out are the palette's, as the built-in screen.

### `group`

How the game list is grouped when the theme is put in use (when ReBOX starts with it, or when it is chosen):

```json
"group": { "mode": "publisher", "lock": false }
```

`mode`: `machine`, `maker` (Board Maker: every board of a board maker together), `gamemaker` (Game Maker: the game makers as the
tabs, their games' boards at the left; makers with few games in one Others tab), `year`, `genre`, `rating` (best first, games without a rating last), `publisher`, `all`, or
`hardware` (read as `machine`). With `"lock": true` the list stays grouped that way and the
options' **Group games by** row is hidden; without it, the user may change it afterwards.

### `controls`

Which buttons do what in the game list. Each action takes one button:

```json
"controls": { "next_group": "rs_right", "prev_group": "rs_left", "page_down": "rs_down", "page_up": "rs_up", "info": "r" }
```

| Action | Built-in button |
|---|---|
| `favorite`, `search`, `filter`, `options` | `square`, `triangle`, `select`, `start` |
| `info`, `about` | none (the footer's buttons) |
| `prev_tab`, `next_tab` | `l`, `r` (the maker tabs) |
| `prev_group`, `next_group` | none (the boards or the group bar; Left / Right still do it in a theme without the boards column) |
| `page_up`, `page_down` | none |

Buttons: `square`, `triangle`, `l`, `r`, `start`, `select`, `up`, `down`, `left`, `right`, the right stick's `rs_up`,
`rs_down`, `rs_left`, `rs_right`, and `none`. A button given to an action no longer does its own built-in thing.
O and X cannot be given: they are always confirm and cancel (play, back), as in the games.

### `labels`

Any text of the screen, by its English, shown as you write it (not translated):

```json
"labels": { "Play": "Start", "Favorite": "Fav", "All games": "Every game", "Capcom": "CAPCOM" }
```

### The picture objects: `snap`, `boxart`, `marquee`

Three objects, each with its own place and layer. `snap` shows the game's video, or its snap picture.

| Key | Default | What it does |
|---|---|---|
| `x`, `y`, `width`, `height` | | Its box. Without a `snap` object, the snap is shown in the row you rest on (see `list.focus`). |
| `fit` | `"contain"` | `"contain"`: the whole picture in the box. `"cover"`: it fills the box, cut at the sides. |
| `border` | `true` for the snap | A thin black frame. Box art and marquees are drawn as they are, with their see-through parts. |
| `z` | 20, 21, 22 | Its layer. |
| `opacity` | `1` | 0 to 1. |
| `blank` | the built-in | (snap) The picture shown when the game has no snap: a PNG in the theme's folder, or `false` for none. Given without a snap object (`"snap": { "blank": "noimage.png" }`), the grown cursor row shows it in its snap's place. |
| `delay_ms` | `600` | (snap) How long the cursor rests on a game before its pictures are loaded (300 to 5000). |
| `fallback` | none | (snap) Shown in the snap's place when the game has no snap: `["boxart", "marquee"]`. |
| `frame` | none | (snap) A frame round the snap's box: `{ "width": 3, "padding": 6, "color": "edge", "fill": "none" }` (`width` 0 to 20, the edge; `padding` 0 to 40, the space between the box and the edge; `color` the edge's; `fill` inside it, under the picture). It is drawn only while a picture shows (the snap, a fallback or the `blank` picture): with no picture, there is no frame either. Keys left out take these defaults. |
| `attach` | none | (box art, marquee) `{ "anchor": "bottom-right", "size": 0.34, "offset": [8, 8] }`: on the snap's corner when a snap is shown (`anchor`: `bottom-right`, `bottom-left`, `top-right`, `top-left`; `size`: its width as a part of the snap's; `offset`: how far it sticks out). Otherwise it is in its own box, or hidden without one. |

ReBOX finds the pictures here, for each game (`<set>` is the ROM's name, like `sf2`):

- snap: `ux0:data/rebox/snap/<set>.png`, video: `ux0:data/rebox/video/<set>.mp4`
- box art: `ux0:data/rebox/boxart/<set>.png`, marquee: `ux0:data/rebox/marquee/<set>.png`
- or the folders in **Settings > Folders** (RetroArch's thumbnail names work there). JPEG works too.

### `background_snap`

The snap (the video, or the snap picture) as the whole screen's background:

| Key | Default | What it does |
|---|---|---|
| `enable` | `false` | On or off (`show` is the same). |
| `fit` | `"cover"` | `"cover"` fills the screen; `"contain"` shows all of it. |
| `opacity` | `1` | 0 to 1. |
| `z` | `-50` | Its layer: under the screen and the rows by default. |
| `hide_ui_after` | `0` | Seconds without input after which the screen fades away and the snap stays alone (0: never). A press or a touch brings it back; that first press does nothing else. |

### `sounds`

`{ "move": "builtin", "volume": 50 }`: the sound of moving the cursor (another game, board or maker); none when left out. `"builtin"` is
ReBOX's own short tick, a WAV file name plays the theme's own (16-bit PCM, up to a second), `false` plays nothing.
`volume` is 0 to 100 (Sound > Volume applies too). The `music` pauses while a preview video plays its own sound.

### `font`

`"font": "myfont.ttf"` or `{ "file": "myfont.ttf", "scale": 1.0, "y": 0 }`: a TTF or OTF file in the theme's folder for
every letter of the screen. It is sized so its capital letters are as high as the built-in font's, times `scale`; `y`
moves the letters down. Letters the font does not have (Korean, for example) come from the built-in fonts.

The font can also be given by its name alone, for example `"font": "Bahnschrift"`: ReBOX then looks for
`Bahnschrift`, `Bahnschrift.ttf` or `Bahnschrift.otf` in the theme's folder, then in `ux0:data/rebox/fonts/`. Put a font
there once and every theme can use it by its name. When it is not found, the built-in font is used.

### `images`, `music`

| Key | What it does |
|---|---|
| `images` | Up to 4 pictures of the theme's own: `{ "path": "cabinet.png", "x", "y", "width", "height", "z" }` (a PNG in the theme's folder, stretched to its box), with `"opacity"` (0 to 1). `z` defaults to `-10`: under everything. `"confirm": "cross"` or `"circle"` shows the picture only when **Settings** set that confirm button (for a picture of the buttons, one for each); left out, it is always shown. |
| `music` | A WAV file in the theme's folder, played in a loop while the list is shown: 16-bit PCM, mono or stereo, 8000 to 48000 Hz. It pauses while a video plays its own sound and stops when a game starts. |
| `music_volume` | `70`: 0 to 100 (Sound > Volume applies too). |

### `boxes`, `texts`, `group_bar`

| Key | What it does |
|---|---|
| `boxes` | Coloured boxes: `x`, `y`, `width`, `height`, `color` (default `"panel"`), `radius`, `border`, `border_width`, `opacity`. |
| `texts` | Details of the game at the cursor: `bind` (`title`, `year`, `publisher`, `meta` = year and maker, `board`, `genre`, `rating` = the game's rating: five yellow stars with half stars (`"style": "number"`: as a number, "4.5"; `color` changes the stars' colour), `description`, `rom`, `set`) or `text` (fixed words); `x`, `y`, `width`, `height`, `lines`, `wrap` (default `true`; `false`: always one line, cut with "..."), `scale`, `color`, `align` (`left`, `center`, `right`), `uppercase`, `opacity`, `follow` (`true`: right under the text before it, `y` is then the gap). |
| `group_bar` | Where the group bar goes in a theme without the boards column: `x`, `y`, `width`, `height`. Left out: at the top of the list's band. |

### Layers (z)

Everything is drawn in layers from low `z` to high:

| Layer | z |
|---|---|
| the background (neon or gradient) | always first |
| `images` | `-10` |
| the screen: header, tabs, boards, footer, `boxes`, `texts` | `ui_z`: `0` |
| the rows | `list.z`: `10` |
| `snap`, `boxart`, `marquee` | `20`, `21`, `22` |

Give a picture a `z` above `ui_z` to draw it over the header or the boxes, or above `list.z` to draw it over the rows.

## When a theme does not look right

- **The theme is not in the list.** Check its folder (or zip) is in `ux0:data/rebox/themes/` and has its main file,
  and restart ReBOX.
- **The list shows the Default look.** The main file is not valid JSON: a missing comma or quote, a `,` after the
  last item of a list, or a `"` left open.
- **A value is ignored.** Values out of range are brought back into range, and unknown keys are skipped.
- **No picture.** Check the picture is in one of the places in *The picture objects*.

Themes are ReBOX's own format. EmulationStation themes do not work in ReBOX, and ReBOX themes do not work in
EmulationStation.
