# ReBOX layout themes

A layout theme changes how the game list looks. It can change:

- the picture behind the list (an arcade cabinet, for example) and music while the list is shown
- where the list sits and how big its rows are
- whether the systems column is shown
- where a picture of the game is shown
- which details of the game are written beside the list
- the colours

A theme is one small text file. You can write your own without any programming.

## Choosing a theme

Open the options in the game list (START), then **Settings > Theme**. ReBOX comes with three themes:

| Theme | What it looks like |
|---|---|
| **Default** | The usual ReBOX list: the systems at the left, the games at the right. The game you rest on grows and shows its snap. |
| **Snap First** | The games in a list at the left, a big picture at the right. It shows the video or snap first. Without a snap it shows the box art or the marquee. With a snap, the box art (or the marquee, wider) sits on the snap's bottom-right corner, without a frame. |
| **Modern Text** | No pictures. Large text, its own dark colours, and the game's title, year, maker, board and genre at the right. |

**Settings > Group tabs** shows or hides the list's groups (systems, years, genres or makers, as chosen in the options' Group games by). In the Default theme the groups are the column at the left. In a theme without that column, the current group is shown in a bar over the list: Left and Right (or a tap on the bar's ends) go to the other groups. **Hide** puts every game in one list.

**Display > Menu colors** still works with every theme. The exception is a layout with colours of its own, such as Modern Text: there the layout's colours are used.

## Where themes live

Each theme is a folder with a file named `theme.json`:

```
ux0:data/rebox/themes/
  default/theme.json
  snap/theme.json
  modern/theme.json
  mytheme/theme.json     <- your own
```

- ReBOX copies its own themes there the first time it starts. They are there to look at and copy.
- To make your own theme, copy a folder, give it a new name and edit its `theme.json`.
- A theme can also be a single file: `ux0:data/rebox/themes/mytheme.json`. This is what the theme editor makes: its pictures are inside the file.
- Restart ReBOX and your theme appears in **Settings > Theme**.
- ReBOX never overwrites a file you have edited.

## Pictures

Snap First uses the pictures ReBOX already knows. For each game it looks in these places, in order:

- **Snaps** (`snap`): `ux0:data/rebox/snap/<set>.png`, or the snap folders in **Settings > Folders**.
- **Videos** (`video`): `ux0:data/rebox/video/<set>.mp4`.
- **Marquees** (`marquee`): `ux0:data/rebox/marquee/<set>.png`, or the marquee folders.
- **Box art** (`boxart`): `ux0:data/rebox/boxart/<set>.png`, or the box art folders in **Settings > Folders**.

`<set>` is the ROM's name, for example `sf2.png` for `sf2.zip`. JPEG files work too.

The folders in Settings also find RetroArch's thumbnail names, for example `Street Fighter II_ The World Warrior (World 910522).png`. So you can point **Settings > Folders > Box art folders** at RetroArch's `Named_Boxarts` folder.

## The theme editor

The theme editor runs in a web browser: **https://reyanon.github.io/ReBOX/editor/**

- Its stage is the Vita's screen at 1:1 (960 x 544), with the header, the button bar and a sample list drawn as on the Vita.
- Move and resize the list, the picture, boxes, texts and pictures of your own with the mouse, or type the numbers in.
- PNG pictures are stored in the theme file (base64), so the theme is one file.
- **Import** opens a `theme.json`; **Export** saves one. Put it in `ux0:data/rebox/themes/` as `<name>.json`, restart ReBOX and choose it in **Settings > Theme**.

## Writing a theme

A theme file is JSON:

- Lines starting with `//` are comments.
- Every key is optional: what you leave out stays as in the Default theme. An empty `{ }` is the Default theme.
- Positions and sizes are in pixels of the Vita's screen, which is 960 wide and 544 high. `x` counts from the left and `y` from the top.
- The header takes about the top 96 pixels (with the maker tabs) and the button bar the bottom 40. Things placed there are cut off.

A small example:

```json
// A list at the left and the snap at the right
{
  "name": "My theme",
  "author": "Me",
  "systems": false,
  "list": { "width": 440 },
  "preview": { "x": 470, "y": 110, "width": 470, "height": 352 },
  "texts": [
    { "bind": "title", "x": 470, "y": 468, "width": 470 }
  ]
}
```

### Top level

| Key | Value | What it does |
|---|---|---|
| `name` | text | The name shown in Settings > Theme. |
| `author` | text | Who made it. |
| `palette` | a name, or colours | The colours. A name is one of `Red`, `Blue`, `Green`, `Purple`, `Orange`, `Graphite`, `Pink`. Left out: the user's own Display > Menu colors. See *Colours* below for colours of your own. |
| `background` | `"neon"` or `"gradient"` | The moving neon corridor (the default), or a plain gradient of the palette's colours. |
| `systems` | `true` / `false` | The systems column at the left. `false`: no column; the groups are shown in a bar over the list (see `group_bar`). |
| `tabs` | `true` / `false` | The row of maker tabs under the header (when there is more than one maker). `false` hides it, for example when a picture is there; L and R still change the maker. |
| `group_bar` | object | Where the group bar goes in a theme without the systems column: `x`, `y`, `width`, `height`. Left out: at the top of the list's band, which moves down to make room. |
| `list` | object | The games' list (below). |
| `preview` | object | A picture panel (below). Without it, the picture is shown inside the row you rest on, as in the Default theme. |
| `boxes` | list of objects | Coloured boxes, drawn behind the texts and the picture. |
| `texts` | list of objects | Details of the game at the cursor. |
| `images` | list of objects | Pictures of the theme's own behind the list, for example an arcade cabinet with the list in its screen (below). |
| `music` | file name | A WAV file in the theme's folder, played in a loop while the list is shown. It pauses while a preview video plays its own sound, and stops when a game starts. |
| `music_volume` | `70` | The music's volume, 0 to 100 (Sound > Volume applies too). |

### `list`

| Key | Default | What it does |
|---|---|---|
| `x` | `0` | The list's left edge. It is used only when there is no systems column. |
| `y`, `height` | under the header to the footer | The band the rows scroll in, for example a cabinet's screen in an `images` picture. |
| `width` | to the right edge | The list's width (at least 200). |
| `row_height` | `44` | A row's height, from 36 to 72. |
| `text_scale` | `1.0` | The size of the games' names, from 0.7 to 1.6. |
| `focus` | `"grow"` | How the row you rest on looks: `"grow"` (it grows and shows the maker and year, and the snap when there is no preview panel), `"two-line"` (it grows to two lines only), or `"bar"` (it stays one line). |

### `preview`

| Key | Default | What it does |
|---|---|---|
| `x`, `y`, `width`, `height` | | The picture's box. |
| `media` | `["video", "snap"]` | What to show, in the order to look for it: `video`, `snap`, `boxart`, `marquee`. The first one found is shown. |
| `fit` | `"contain"` | `"contain"` shows the whole picture in the box. `"cover"` fills the box and cuts off what sticks out. |
| `border` | `true` | A thin black frame round a video or a snap. Box art and marquees never have one: they are drawn as they are, with their see-through parts. |
| `delay_ms` | `600` | How long the cursor must rest on a game before its picture is loaded, from 300 to 5000. A shorter time makes scrolling heavier, mainly with videos. |
| `inset` | none | A second, smaller picture on a corner of the first one (below). |

`inset` is shown only when the main picture is a video or a snap:

| Key | Default | What it does |
|---|---|---|
| `media` | | What to look for, in order: `boxart`, `marquee`, `snap`. |
| `size` | `0.36` | Its width, as a part of the main picture's width (0.1 to 0.8). |
| `wide_size` | `0.8` | The same for a picture more than twice as wide as high (a marquee), 0.1 to 1. |
| `anchor` | `"bottom-right"` | The corner: `bottom-right`, `bottom-left`, `top-right`, `top-left`. |
| `offset` | `[0, 0]` | How far it sticks out of the picture, in pixels: `[across, down]`. |

### `images`

| Key | Default | What it does |
|---|---|---|
| `path` | | A PNG file in the theme's folder, for example `"cabinet.png"`. |
| `data` | | The PNG itself in the file, as base64 (`"data:image/png;base64,..."`), in place of `path`. The theme editor writes this. |
| `x`, `y`, `width`, `height` | the whole screen | Where it goes. It is stretched to this box. |

Pictures are drawn first, under everything else, in their order (up to 4). Transparent parts show the background.

### Music

`music` takes a WAV file: 16-bit PCM, mono or stereo, 8000 to 48000 Hz. Other WAV kinds (8-bit, 24-bit, compressed) are skipped. A 30-second loop at 22050 Hz mono is about 1.3 MB.

### `boxes`

| Key | Default | What it does |
|---|---|---|
| `x`, `y`, `width`, `height` | | Where the box is. |
| `color` | `"panel"` | Its fill colour. |
| `radius` | `0` | Rounded corners, in pixels. |
| `border` | none | A border colour. |
| `border_width` | `2` | The border's width, when there is a border. |

### `texts`

| Key | Default | What it does |
|---|---|---|
| `bind` | `"title"` | What to write. See the next table. |
| `text` | | Fixed words to write, in place of `bind`. |
| `x`, `y`, `width` | | Where it goes. `y` is the top of the first line. |
| `follow` | `false` | `true` puts it right under the text before it, however many lines that one took. `y` is then the gap between them. |
| `height` | | The space it may fill. Long text stops with "..." at the bottom of this space. |
| `lines` | `1` (`30` for the description) | The most lines it may take. |
| `scale` | `1.0` | The text size, from 0.5 to 3. |
| `color` | `"text"` | Its colour. |
| `align` | `"left"` | `left`, `center` or `right`, within its width. |
| `uppercase` | `false` | Writes it in capital letters. |

`bind` can be:

| Value | What it writes |
|---|---|
| `title` | The game's name. |
| `year` | The year it came out. |
| `publisher` | Its maker. |
| `meta` | The year and the maker together: `1991 · Capcom`. |
| `board` | The arcade board. |
| `genre` | The genre, when the game list has one. |
| `description` | The description, when the game list has one. |
| `rom` | The ROM file's name. |
| `set` | The set name. |

Texts can follow one another. A title of one line or of three then has its details right under it:

```json
{ "bind": "title", "x": 556, "y": 116, "width": 376, "scale": 1.45, "lines": 3 },
{ "bind": "meta", "follow": true, "y": 10, "x": 556, "width": 376, "color": "accent" }
```

### Colours

A colour can be one of the palette's own colours:

| Name | What it is |
|---|---|
| `text` | White text. |
| `item` | The list's text. |
| `dim` | Quieter text. |
| `accent` | The highlight colour. |
| `edge` | Lines and outlines. |
| `panel` | A dark panel, slightly see-through. |

A colour can also be written as `"#RRGGBB"`, or as `"#RRGGBBAA"` with see-through: `AA` is `00` for clear and `FF` for solid.

A palette of your own takes seven colours. Any you leave out are Graphite's:

```json
"palette": {
  "top": "#101418", "bottom": "#1C232B", "panel": "#161C22",
  "accent": "#5EE6D0", "dim": "#8A97A3", "item": "#D8DEE4", "edge": "#3A4854"
}
```

- `top` and `bottom` make the background gradient.
- `accent` is the highlight colour.
- `item` is the list's text.
- `dim` is quieter text.
- `edge` is lines and outlines.

## When a theme does not look right

- **The theme is not in the list.** Its file must be named `theme.json`, in a folder of its own under `ux0:data/rebox/themes/`, and ReBOX must be restarted.
- **The list shows the Default layout.** The file is not valid JSON. Check for a missing comma or quote, a `,` after the last item of a list, or a `"` left open.
- **A value is ignored.** Values out of range are brought back into range, and unknown keys are skipped.
- **Text is cut off.** Make its `width` or `height` larger, or its `scale` smaller.
- **No picture.** Check that the picture is in one of the places listed in *Pictures*. A game without any picture shows only the boxes and texts.

Themes are ReBOX's own format. EmulationStation themes do not work in ReBOX, and ReBOX themes do not work in EmulationStation.
