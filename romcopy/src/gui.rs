// This file is part of ReBOX. GPL-3.0-or-later.
//
// The window (eframe/egui), top to bottom: the folders, one row of main
// actions, the systems (the Vita app's list tabs) next to a clrmamepro-like
// table of the sets, the details and artwork of the selected set, and a status
// bar. Less used options live in the Settings box; row actions live in
// right-click menus.

use crate::art::{self, ArtDirs, ArtStats, Kind};
use crate::collection;
use crate::config::{self, Config};
use crate::engine::{self, FixStats, Format, Options, Progress, Scan, Status};
use crate::romlist::{self, Loaded, Newer, RomList};
use crate::meta;
use crate::update;
use eframe::egui;
use egui_extras::{Column, TableBuilder};
use std::collections::{HashMap, HashSet, VecDeque};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::{Duration, Instant};

/// Progress shared with the worker thread.
#[derive(Default)]
struct Shared {
    cancel: AtomicBool,
    stage: Mutex<String>,
    item: Mutex<String>,
    total: AtomicU64,
    done: AtomicU64,
    bytes: AtomicBool,
    warnings: Mutex<Vec<String>>,
}

impl Progress for Shared {
    fn begin(&self, stage: &str, total: u64, bytes: bool) {
        *self.stage.lock().unwrap() = stage.to_string();
        self.item.lock().unwrap().clear();
        self.total.store(total, Ordering::Relaxed);
        self.done.store(0, Ordering::Relaxed);
        self.bytes.store(bytes, Ordering::Relaxed);
    }
    fn item(&self, name: &str) {
        *self.item.lock().unwrap() = name.to_string();
    }
    fn inc(&self, n: u64) {
        self.done.fetch_add(n, Ordering::Relaxed);
    }
    fn warn(&self, msg: String) {
        self.warnings.lock().unwrap().push(msg);
    }
    fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }
}

enum Job {
    List(Result<Loaded, String>),
    Scan(Result<Scan, String>, Options),
    Fix(Result<(Scan, FixStats, Option<ArtStats>), String>, Options),
    Art(Result<ArtStats, String>),
    Check(Result<Option<Newer>, String>),
    Update(Result<PathBuf, String>),
}

/// The decoded artwork textures kept at most.
const THUMBS: usize = 64;
/// The row and header heights of both tables.
const ROW_H: f32 = 20.0;
const HEAD_H: f32 = 22.0;
/// The width of the second button after a folder field, so the open-folder
/// buttons line up.
const SIDE_BTN: f32 = 84.0;
const OPEN_ICON: &str = "\u{1f5c1}";

/// What the table's rows depend on.
#[derive(Clone, PartialEq)]
struct ItemsKey {
    gen: u64,
    /// The Art column's version (its sort).
    art: u64,
    search: String,
    shown: Vec<Status>,
    sys: Option<String>,
    genres: Vec<String>,
    only_new: bool,
    sort: (String, bool),
}

/// The sets table's sortable columns: (config name, header).
const SET_COLS: [(&str, &str); 10] = [
    ("set", "Set"),
    ("title", "Title"),
    ("maker", "Manufacturer"),
    ("board", "Board"),
    ("genre", "Genre"),
    ("parent", "Parent"),
    ("files", "Files"),
    ("rating", "Rating"),
    ("art", "Art"),
    ("status", "Status"),
];

/// A header cell that sorts its column: the title with an arrow when sorted.
/// Returns true when clicked.
fn sort_header(ui: &mut egui::Ui, title: &str, sorted: Option<bool>, tip: &str) -> bool {
    let r = ui
        .interact(ui.max_rect(), ui.scope_id().with(title), egui::Sense::click())
        .on_hover_cursor(egui::CursorIcon::PointingHand)
        .on_hover_text(tip);
    let t = match sorted {
        Some(false) => format!("{title} \u{23f6}"),
        Some(true) => format!("{title} \u{23f7}"),
        None => title.to_string(),
    };
    ui.strong(t);
    r.clicked()
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Item {
    Set(usize),
    Unknown(usize),
}

/// A loaded preview picture and its file.
#[derive(Clone)]
struct Thumb {
    tex: egui::TextureHandle,
    path: PathBuf,
}

/// The large image viewer.
struct Viewer {
    tex: egui::TextureHandle,
    path: PathBuf,
    px: [usize; 2],
    bytes: u64,
}

/// What a right-click menu asked for (carried out after the tables are drawn).
enum Act {
    CopySets(Vec<String>),
    ArtOnly(Vec<String>),
    Tick(Vec<String>, bool),
    TickSystem(String, bool),
    ShowSystem(Option<String>),
    CopySystem(String),
    OpenTarget,
    CopyText(String),
}

/// Test hook: RBX_ROMCOPY_SHOT=<png> saves a screenshot of the window and
/// closes it. RBX_ROMCOPY_SHOT_STATE=scanned loads RBX_ROMCOPY_SHOT_LIST and
/// scans RBX_ROMCOPY_SHOT_SOURCE (';' between folders) into
/// RBX_ROMCOPY_SHOT_TARGET first. RBX_ROMCOPY_SHOT_VIEW=viewer|menu|sysmenu|
/// settings|update opens that part. RBX_ROMCOPY_SHOT_SYS narrows the table to
/// a system, RBX_ROMCOPY_SHOT_SELECT selects a set, RBX_ROMCOPY_SHOT_SORT
/// sorts the table ("status:desc"), RBX_ROMCOPY_SHOT_NOCLONES ticks No clones after the scan, RBX_ROMCOPY_SHOT_NEW shows the new sets only. The config is
/// not saved.
struct Shot {
    path: PathBuf,
    scanned: bool,
    view: String,
    ready_frame: Option<u64>,
    requested: bool,
    image: Arc<Mutex<Option<Arc<egui::ColorImage>>>>,
    /// A right click to send: (where, step).
    inject: Option<(egui::Pos2, u8)>,
    started: Instant,
    /// The watched row and for how many frames it stood still.
    last_rect: Option<egui::Rect>,
    still: u32,
    /// The frame the picture is taken.
    shoot_at: Option<u64>,
}

struct App {
    cfg: Config,
    target_text: String,
    /// The art folder fields (snap, box art, marquee).
    art_text: [String; 3],
    list: Option<Arc<RomList>>,
    list_note: String,
    list_offline: bool,
    newer: Option<Newer>,
    shared: Arc<Shared>,
    rx: Option<mpsc::Receiver<Job>>,
    worker: Option<std::thread::JoinHandle<()>>,
    busy: Option<&'static str>,
    scan: Option<Scan>,
    scan_opts: Option<Options>,
    /// The options a stale scan was last redone for (see rescan_if_stale).
    stale_tried: Option<String>,
    fixstats: Option<FixStats>,
    shown: HashSet<Status>,
    /// The genres the set table is filtered to (empty: all).
    genres: HashSet<String>,
    search: String,
    selected: Option<Item>,
    /// The rows picked in the table (click, Ctrl+click, Shift+click, Ctrl+A):
    /// Space ticks / clears them, Enter writes them.
    picked: HashSet<Item>,
    /// The selected and picked sets by name while a copy runs (its scan replaces the rows), selected again when
    /// it ends.
    keep_sel: Option<(Option<String>, Vec<String>)>,
    /// The folders and options of the open collection as saved (the title's "*" when they differ).
    col_saved_setup: Option<collection::Setup>,
    /// Scan once the ROM list is loaded and nothing runs (a collection opened).
    scan_on_list: bool,
    /// Sets ticked in the table or by system: "Copy" writes only these.
    checked: HashSet<String>,
    /// The collection file open (the ticked sets saved under a name), and its ticks as saved: the title shows
    /// a "*" while they differ.
    col_file: Option<PathBuf>,
    col_saved: HashSet<String>,
    /// The ticks changed since they were saved.
    checked_dirty: bool,
    /// A rating changed since it was saved.
    ratings_dirty: bool,
    /// The systems of the list: (name, indices into the list's games).
    groups: Vec<(String, Vec<usize>)>,
    /// A set's index in the list's games.
    game_ix: HashMap<String, usize>,
    /// The ROM bytes of each set of the list.
    game_bytes: Vec<u64>,
    /// The system the table is narrowed to.
    sys: Option<String>,
    /// The sets complete in the target (after a scan).
    have: HashSet<String>,
    art_stats: Option<ArtStats>,
    /// The cached artwork index for the previews (loaded once, no network).
    art_index: Option<Option<art::Index>>,
    /// Preview textures by (set, kind), None when there is no picture; the
    /// order is the LRU order.
    thumbs: HashMap<(String, Kind), Option<Thumb>>,
    thumb_order: VecDeque<(String, Kind)>,
    viewer: Option<Viewer>,
    message: String,
    /// Test hook (REBOX_ROMCOPY_AUTOTEST=<report file>): Fix once the list is
    /// in, save the report there, close.
    autotest: Option<PathBuf>,
    close_at: Option<Instant>,
    about: bool,
    settings: bool,
    /// The update confirmation is open.
    update_ask: bool,
    /// The answer of "Check for updates".
    update_note: String,
    /// The bubble icon for the title bar and the About box.
    logo: Option<egui::TextureHandle>,
    /// A table row to scroll to on the next frame.
    scroll_to: Option<usize>,
    /// Scroll the systems table to the current system on the next frame.
    sys_scroll: bool,
    /// Where the selected row and a systems row were drawn (for the test hook).
    sel_rect: Option<egui::Rect>,
    sys_rect: Option<egui::Rect>,
    shot: Option<Shot>,
    frame: u64,
    /// Bumped when the scan changes (the sorted rows are rebuilt).
    data_gen: u64,
    /// Bumped when pictures may have come or gone (a fetch, a new list): the Art column is made again.
    art_gen: u64,
    /// The Art column of each set (key: data_gen, art_gen, target and art folders): per kind (snap, box art,
    /// marquee) 2 in the art folder, 1 to fetch (libretro-thumbnails has it), 0 none.
    art_marks: Option<((u64, u64, String), HashMap<String, [u8; 3]>)>,
    /// Bumped each time the Art column is made again.
    art_ver: u64,
    /// The filtered, sorted rows and what they were made from.
    items_cache: Option<(ItemsKey, Arc<Vec<Item>>)>,
    /// The sets the latest ReBOX release added (drawn in NEW; see romlist::new_sets) and its worker.
    new_sets: Option<romlist::NewSets>,
    new_rx: Option<mpsc::Receiver<Option<romlist::NewSets>>>,
    /// Only the new sets in the table.
    only_new: bool,
    /// Do not write config.json (test hooks).
    no_save: bool,
}

// The theme editor's colours (editor/index.html :root).
const BG: egui::Color32 = egui::Color32::from_rgb(0x14, 0x15, 0x18);
const BG2: egui::Color32 = egui::Color32::from_rgb(0x1b, 0x1c, 0x21);
const BG3: egui::Color32 = egui::Color32::from_rgb(0x24, 0x26, 0x2d);
const BG4: egui::Color32 = egui::Color32::from_rgb(0x2e, 0x31, 0x39);
const LINE: egui::Color32 = egui::Color32::from_rgb(0x30, 0x32, 0x3a);
const LINE2: egui::Color32 = egui::Color32::from_rgb(0x46, 0x48, 0x52);
const FG: egui::Color32 = egui::Color32::from_rgb(0xe2, 0xe4, 0xe8);
const DIM: egui::Color32 = egui::Color32::from_rgb(0xa8, 0xac, 0xb4);
const ACC: egui::Color32 = egui::Color32::from_rgb(0xe0, 0xe6, 0xf0);
const EDGE: egui::Color32 = egui::Color32::from_rgb(0x90, 0x94, 0xa0);
const TITLE_BG: egui::Color32 = egui::Color32::from_rgb(0x0c, 0x0d, 0x10);
const GOLD: egui::Color32 = egui::Color32::from_rgb(0xff, 0xcc, 0x33);
const WARN: egui::Color32 = egui::Color32::from_rgb(0xe0, 0x9a, 0x20);
/// The sets the latest ReBOX release added.
const NEW: egui::Color32 = egui::Color32::from_rgb(0xc8, 0x8c, 0xff);

/// The theme editor's look: dark greys, light edges on hover, 6 px corners.
fn theme(ctx: &egui::Context) {
    let mut v = egui::Visuals::dark();
    v.panel_fill = BG;
    v.window_fill = egui::Color32::from_rgb(0x1f, 0x20, 0x26);
    v.window_stroke = egui::Stroke::new(1.0, LINE2);
    v.window_corner_radius = egui::CornerRadius::same(10);
    v.extreme_bg_color = BG;
    v.faint_bg_color = BG2;
    v.override_text_color = Some(FG);
    v.hyperlink_color = ACC;
    v.warn_fg_color = egui::Color32::from_rgb(0xe8, 0xc4, 0x6a);
    v.error_fg_color = egui::Color32::from_rgb(0xef, 0x7a, 0x72);
    v.selection.bg_fill = egui::Color32::from_rgb(0x3a, 0x3d, 0x47);
    v.selection.stroke = egui::Stroke::new(1.0, ACC);
    let r = egui::CornerRadius::same(6);
    let w = &mut v.widgets;
    w.noninteractive.bg_fill = BG;
    w.noninteractive.weak_bg_fill = BG;
    w.noninteractive.bg_stroke = egui::Stroke::new(1.0, LINE);
    w.noninteractive.fg_stroke = egui::Stroke::new(1.0, FG);
    for (s, bg, line) in [
        (&mut w.inactive, BG3, LINE2),
        (&mut w.hovered, BG4, ACC),
        (&mut w.active, BG4, ACC),
        (&mut w.open, BG4, EDGE),
    ] {
        s.bg_fill = bg;
        s.weak_bg_fill = bg;
        s.bg_stroke = egui::Stroke::new(1.0, line);
        s.fg_stroke = egui::Stroke::new(1.0, FG);
        s.corner_radius = r;
        s.expansion = 0.0;
    }
    w.inactive.fg_stroke = egui::Stroke::new(1.0, DIM);
    ctx.set_visuals_of(egui::Theme::Dark, v);
    ctx.set_theme(egui::ThemePreference::Dark);
    ctx.all_styles_mut(|s| {
        s.spacing.button_padding = egui::vec2(9.0, 4.0);
        s.spacing.item_spacing = egui::vec2(8.0, 6.0);
        s.spacing.interact_size.y = 22.0;
    });
}

/// "Re" + a gold "BOX" + the rest, the editor's brand.
fn brand(ui: &mut egui::Ui, rest: &str, size: f32) {
    let mut job = egui::text::LayoutJob::default();
    let f = egui::FontId::proportional(size);
    let fmt = |c| egui::TextFormat {
        font_id: f.clone(),
        color: c,
        ..Default::default()
    };
    job.append("Re", 0.0, fmt(FG));
    job.append("BOX", 0.0, fmt(GOLD));
    job.append(rest, 0.0, fmt(FG));
    ui.add(egui::Label::new(job).selectable(false));
}

/// A section title in the boxes.
/// The star color of the ratings.
const STAR: egui::Color32 = egui::Color32::from_rgb(0xf5, 0xc5, 0x18);

/// One star in `r`, filled from the left to `frac` (0 to 1) in `fill`, the rest in `empty`.
fn paint_star(p: &egui::Painter, r: egui::Rect, frac: f32, fill: egui::Color32, empty: egui::Color32) {
    let c = r.center();
    let ro = r.width().min(r.height()) * 0.5;
    let ri = ro * 0.45;
    let pts: Vec<egui::Pos2> = (0..10)
        .map(|k| {
            let a = -std::f32::consts::FRAC_PI_2 + k as f32 * std::f32::consts::PI / 5.0;
            let rad = if k % 2 == 0 { ro } else { ri };
            c + egui::vec2(a.cos(), a.sin()) * rad
        })
        .collect();
    // (a fan from the center: the star is concave, the fan's triangles are not)
    let mesh = |col: egui::Color32| {
        let mut m = egui::Mesh::default();
        m.colored_vertex(c, col);
        for q in &pts {
            m.colored_vertex(*q, col);
        }
        for k in 0..10u32 {
            m.add_triangle(0, 1 + k, 1 + (k + 1) % 10);
        }
        egui::Shape::mesh(m)
    };
    p.add(mesh(empty));
    if frac > 0.0 {
        let mut clip = r;
        clip.max.x = r.left() + r.width() * frac.min(1.0);
        p.with_clip_rect(clip.intersect(p.clip_rect())).add(mesh(fill));
    }
}

/// Five stars showing `half` (half stars, 0 to 10). Pointing at them previews a rating in half stars (the left
/// or right half of a star); a click returns it, a right click returns 0 (no rating of the user's).
fn stars(ui: &mut egui::Ui, half: u8, size: f32) -> Option<u8> {
    let gap = size * 0.15;
    let (rect, resp) =
        ui.allocate_exact_size(egui::vec2(size * 5.0 + gap * 4.0, size), egui::Sense::click());
    let point = resp.hover_pos().map(|p| {
        let x = (p.x - rect.left()).max(0.0);
        let i = (x / (size + gap)).floor().min(4.0);
        let fx = (x - i * (size + gap)) / size;
        i as u8 * 2 + if fx <= 0.5 { 1 } else { 2 }
    });
    let shown = point.unwrap_or(half);
    if ui.is_rect_visible(rect) {
        let p = ui.painter();
        let fill = if point.is_some() { egui::Color32::from_rgb(0xff, 0xdc, 0x5a) } else { STAR };
        let empty = egui::Color32::from_gray(70);
        for i in 0..5u8 {
            let r = egui::Rect::from_min_size(
                rect.min + egui::vec2(i as f32 * (size + gap), 0.0),
                egui::vec2(size, size),
            );
            let frac = (shown as f32 - i as f32 * 2.0).clamp(0.0, 2.0) / 2.0;
            paint_star(p, r, frac, fill, empty);
        }
    }
    if resp.secondary_clicked() {
        return Some(0);
    }
    if resp.clicked() { point } else { None }
}

/// The Art column's cell: S (snap), B (box art), M (marquee), bright when in the art folder, dim when it can be
/// fetched, blank when there is none.
fn art_marks_cell(ui: &mut egui::Ui, m: [u8; 3]) {
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(42.0, ui.available_height()), egui::Sense::hover());
    let p = ui.painter();
    let font = egui::FontId::monospace(12.0);
    for (i, ch) in ["S", "B", "M"].iter().enumerate() {
        let col = match m[i] {
            2 => FG,
            1 => egui::Color32::from_gray(95),
            _ => continue,
        };
        p.text(rect.left_center() + egui::vec2(i as f32 * 14.0 + 1.0, 0.0), egui::Align2::LEFT_CENTER, ch, font.clone(), col);
    }
    resp.on_hover_text({
        let w = |x: u8| match x {
            2 => "in the art folder",
            1 => "to fetch",
            _ => "none",
        };
        format!("snap: {}\nbox art: {}\nmarquee: {}", w(m[0]), w(m[1]), w(m[2]))
    });
}

fn section(ui: &mut egui::Ui, t: &str) {
    ui.add_space(10.0);
    ui.label(egui::RichText::new(t).strong().size(14.0));
    ui.add_space(2.0);
}

/// The largest rect of the image's aspect ratio centred in `r`.
fn fit(r: egui::Rect, size: egui::Vec2) -> egui::Rect {
    if size.x <= 0.0 || size.y <= 0.0 {
        return r;
    }
    let s = (r.width() / size.x).min(r.height() / size.y);
    egui::Rect::from_center_size(r.center(), size * s)
}

/// A small icon button with a tooltip.
fn icon_button(ui: &mut egui::Ui, enabled: bool, icon: &str, tip: &str) -> bool {
    ui.add_enabled(
        enabled,
        egui::Button::new(egui::RichText::new(icon).size(14.0)).min_size(egui::vec2(28.0, 22.0)),
    )
    .on_hover_text(tip)
    .on_disabled_hover_text(tip)
    .clicked()
}

/// The buttons after a folder field.
struct RowButtons<'a> {
    /// The fixed-width button at the end ("Browse...", "Remove").
    side: &'a str,
    side_tip: &'a str,
    /// The open-folder button works even with an empty field (a default folder).
    open_empty: bool,
    /// A clear button while the field has text.
    clear: bool,
}

/// A folder row of a grid: the path field filling the width, then an optional
/// clear button, an open-folder button and a second button of fixed width.
/// Returns (field response, open clicked, second clicked, clear clicked).
fn folder_row(
    ui: &mut egui::Ui,
    text: &mut String,
    editable: bool,
    hint: &str,
    b: RowButtons,
    enabled: bool,
) -> (egui::Response, bool, bool, bool) {
    let mut open = false;
    let mut second = false;
    let mut clear = false;
    let mut field = None;
    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
        second = ui
            .add_enabled(enabled, egui::Button::new(b.side).min_size(egui::vec2(SIDE_BTN, 22.0)))
            .on_hover_text(b.side_tip)
            .clicked();
        open = icon_button(
            ui,
            b.open_empty || !text.trim().is_empty(),
            OPEN_ICON,
            "Open this folder",
        );
        if b.clear && !text.trim().is_empty() {
            clear = icon_button(ui, enabled, "\u{1f5d9}", "Use the default folder");
        }
        let w = ui.available_width();
        field = Some(
            ui.add_enabled(
                enabled,
                egui::TextEdit::singleline(text)
                    .interactive(editable)
                    .hint_text(hint)
                    .desired_width(w),
            ),
        );
    });
    (field.unwrap(), open, second, clear)
}

/// A set the Fix would write.
fn pending(s: Status) -> bool {
    matches!(s, Status::WillCopy | Status::WillBuild | Status::WillBuildPartial)
}

fn status_color(s: Status) -> egui::Color32 {
    match s {
        Status::Complete | Status::Copied | Status::Built => {
            egui::Color32::from_rgb(0x3c, 0xb3, 0x71)
        }
        Status::WillCopy | Status::WillBuild => egui::Color32::from_rgb(0x4a, 0x90, 0xe2),
        Status::WillBuildPartial | Status::BuiltPartial | Status::CannotIncomplete => WARN,
        Status::CannotMissing | Status::Failed => egui::Color32::from_rgb(0xe0, 0x4a, 0x4a),
        Status::Unknown => egui::Color32::GRAY,
    }
}

fn env_path(name: &str) -> Option<PathBuf> {
    std::env::var_os(name)
        .filter(|v| !v.is_empty())
        .map(PathBuf::from)
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let shot = env_path("RBX_ROMCOPY_SHOT").map(|path| Shot {
            path,
            scanned: std::env::var("RBX_ROMCOPY_SHOT_STATE").is_ok_and(|v| v == "scanned"),
            view: std::env::var("RBX_ROMCOPY_SHOT_VIEW").unwrap_or_default(),
            ready_frame: None,
            requested: false,
            image: Arc::new(Mutex::new(None)),
            inject: None,
            started: Instant::now(),
            last_rect: None,
            still: 0,
            shoot_at: None,
        });
        let update_test = std::env::var_os(update::TEST_ENV).is_some();
        let cfg = if shot.is_some() {
            // A fixed state for the screenshots, not the user's settings.
            Config {
                sources: std::env::var_os("RBX_ROMCOPY_SHOT_SOURCE")
                    .map(|v| std::env::split_paths(&v).collect())
                    .unwrap_or_default(),
                target: env_path("RBX_ROMCOPY_SHOT_TARGET"),
                art_snap: true,
                art_boxart: true,
                art_marquee: true,
                // "col" or "col:desc", e.g. status:desc
                sort_col: std::env::var("RBX_ROMCOPY_SHOT_SORT")
                    .unwrap_or_default()
                    .split(':')
                    .next()
                    .unwrap_or("")
                    .to_string(),
                sort_desc: std::env::var("RBX_ROMCOPY_SHOT_SORT").is_ok_and(|v| v.ends_with(":desc")),
                ..Default::default()
            }
        } else {
            config::load()
        };
        let checked: HashSet<String> = cfg.checked.iter().cloned().collect();
        let target_text = cfg
            .target
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_default();
        let dir_text = |p: &Option<PathBuf>| {
            p.as_ref()
                .map(|p| p.display().to_string())
                .unwrap_or_default()
        };
        let art_text = [
            dir_text(&cfg.snap_dir),
            dir_text(&cfg.boxart_dir),
            dir_text(&cfg.marquee_dir),
        ];
        let mut app = App {
            cfg,
            target_text,
            art_text,
            list: None,
            list_note: "Checking for the latest release...".into(),
            list_offline: false,
            newer: None,
            shared: Arc::new(Shared::default()),
            rx: None,
            worker: None,
            busy: None,
            scan: None,
            scan_opts: None,
            stale_tried: None,
            fixstats: None,
            shown: Status::ALL.into_iter().collect(),
            genres: HashSet::new(),
            search: String::new(),
            selected: None,
            picked: HashSet::new(),
            keep_sel: None,
            scan_on_list: false,
            col_saved_setup: None,
            checked,
            col_file: None,
            col_saved: HashSet::new(),
            checked_dirty: false,
            ratings_dirty: false,
            groups: Vec::new(),
            game_ix: HashMap::new(),
            game_bytes: Vec::new(),
            sys: None,
            have: HashSet::new(),
            art_stats: None,
            art_index: None,
            thumbs: HashMap::new(),
            thumb_order: VecDeque::new(),
            viewer: None,
            message: String::new(),
            autotest: std::env::var_os("REBOX_ROMCOPY_AUTOTEST").map(PathBuf::from),
            close_at: None,
            about: false,
            settings: false,
            update_ask: false,
            update_note: String::new(),
            logo: None,
            scroll_to: None,
            sys_scroll: false,
            sel_rect: None,
            sys_rect: None,
            no_save: shot.is_some() || update_test,
            shot,
            frame: 0,
            data_gen: 0,
            art_gen: 0,
            art_marks: None,
            art_ver: 0,
            items_cache: None,
            new_sets: None,
            new_rx: None,
            only_new: false,
        };
        theme(&cc.egui_ctx);
        let ic = icon();
        app.logo = Some(cc.egui_ctx.load_texture(
            "logo",
            egui::ColorImage::from_rgba_unmultiplied([64, 64], &ic.rgba),
            egui::TextureOptions::LINEAR,
        ));
        let ctx = cc.egui_ctx.clone();
        if app.shot.is_some() {
            // No network for the screenshots: a local list or the cached one.
            let local = env_path("RBX_ROMCOPY_SHOT_LIST");
            app.start("Loading the ROM list", ctx, move |_, tx| {
                let _ = tx.send(Job::List(romlist::load(local.as_deref(), true)));
            });
        } else {
            app.start("Loading the ROM list", ctx, |_, tx| {
                let _ = tx.send(Job::List(romlist::load(None, false)));
            });
            // The collection open when the tool closed, again (none on the first run or after "New collection":
            // the window as on the first run).
            if app.autotest.is_none() && !app.cfg.no_open_last_list {
                if let Some(p) = app.cfg.open_collection.clone().filter(|p| p.is_file()) {
                    app.col_open(p);
                }
            }
        }
        app
    }

    /// Opens a collection: its sets become the ticked ones.
    fn col_open(&mut self, p: PathBuf) {
        match collection::read(&p) {
            Ok(c) => {
                if let Some(su) = c.setup {
                    self.apply_setup(su);
                }
                self.checked = c.sets.into_iter().collect();
                self.col_saved = self.checked.clone();
                self.col_saved_setup = Some(self.current_setup());
                self.scan_on_list = true;
                self.checked_dirty = true;
                self.message = format!("Collection {}: {} sets ticked.", collection::name(&p), self.checked.len());
                self.col_recent(p.clone());
                self.cfg.open_collection = Some(p.clone());
                self.col_file = Some(p);
            }
            Err(e) => {
                self.message = e;
                self.cfg.recent_lists.retain(|q| q != &p);
                self.checked_dirty = true;
            }
        }
    }

    /// Saves the ticked sets as a collection: to its file, or (`ask`, or none open) to a file picked.
    fn col_save(&mut self, ask: bool) {
        let p = match (&self.col_file, ask) {
            (Some(p), false) => p.clone(),
            _ => {
                let mut d = rfd::FileDialog::new()
                    .set_title("Save the ticked sets as a collection")
                    .add_filter("ReBOX collection", &[collection::EXT]);
                d = match &self.col_file {
                    Some(f) => d
                        .set_directory(f.parent().unwrap_or(Path::new(".")))
                        .set_file_name(f.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()),
                    None => d.set_file_name(format!("my sets.{}", collection::EXT)),
                };
                let Some(p) = d.save_file() else { return };
                p
            }
        };
        let mut sets: Vec<String> = self.checked.iter().cloned().collect();
        sets.sort();
        let su = self.current_setup();
        match collection::write(&p, &sets, &su) {
            Ok(()) => {
                self.col_saved = self.checked.clone();
                self.col_saved_setup = Some(su);
                self.message = format!("Collection {} saved: {} sets.", collection::name(&p), sets.len());
                self.col_recent(p.clone());
                self.cfg.open_collection = Some(p.clone());
                self.col_file = Some(p);
            }
            Err(e) => self.message = e,
        }
    }

    /// The folders and options as a collection saves them.
    fn current_setup(&self) -> collection::Setup {
        let c = &self.cfg;
        let dirs = self.art_dirs();
        collection::Setup {
            sources: c.sources.clone(),
            target: self.target(),
            snap_dir: dirs.custom(Kind::Snap).map(Path::to_path_buf),
            boxart_dir: dirs.custom(Kind::Boxart).map(Path::to_path_buf),
            marquee_dir: dirs.custom(Kind::Marquee).map(Path::to_path_buf),
            art_snap: c.art_snap,
            art_boxart: c.art_boxart,
            art_marquee: c.art_marquee,
            art_off: c.art_off,
            no_clones: c.no_clones,
            partial: c.partial,
            verify: c.verify,
            format: c.format,
        }
    }

    /// Takes a collection's folders and options.
    fn apply_setup(&mut self, su: collection::Setup) {
        let text = |p: &Option<PathBuf>| p.as_ref().map(|p| p.display().to_string()).unwrap_or_default();
        self.target_text = text(&su.target);
        self.art_text = [text(&su.snap_dir), text(&su.boxart_dir), text(&su.marquee_dir)];
        let c = &mut self.cfg;
        c.sources = su.sources;
        c.art_snap = su.art_snap;
        c.art_boxart = su.art_boxart;
        c.art_marquee = su.art_marquee;
        c.art_off = su.art_off;
        c.no_clones = su.no_clones;
        c.partial = su.partial;
        c.verify = su.verify;
        c.format = su.format;
        self.scan = None;
        self.scan_opts = None;
        self.selected = None;
        self.picked.clear();
        self.data_gen += 1;
        self.art_gen += 1;
        self.save_config();
    }

    /// A new collection: no collection open and nothing ticked, as on the first run.
    fn col_new(&mut self) {
        self.col_saved_setup = None;
        self.col_file = None;
        self.cfg.open_collection = None;
        self.checked.clear();
        self.col_saved.clear();
        self.checked_dirty = true;
        self.message = "New collection: nothing ticked.".into();
    }

    /// Puts a collection first in the recent ones.
    fn col_recent(&mut self, p: PathBuf) {
        self.cfg.recent_lists.retain(|q| q != &p);
        self.cfg.recent_lists.insert(0, p);
        self.cfg.recent_lists.truncate(collection::RECENT);
        self.checked_dirty = true;
    }

    /// The Collection menu: open, save, save as, the recent ones, open the latest at start.
    fn col_menu(&mut self, ui: &mut egui::Ui) {
        let idle = self.busy.is_none();
        if ui
            .add_enabled(idle, egui::Button::new("New collection"))
            .on_hover_text("Clear the ticks and close the collection, as on the first run")
            .clicked()
        {
            self.col_new();
            ui.close();
        }
        if ui.add_enabled(idle, egui::Button::new("Open collection...")).clicked() {
            if let Some(p) = rfd::FileDialog::new()
                .set_title("Open a collection (ticks its sets)")
                .add_filter("ReBOX collection", &[collection::EXT])
                .pick_file()
            {
                self.col_open(p);
            }
            ui.close();
        }
        if ui.add_enabled(idle, egui::Button::new("Save collection")).on_hover_text("The ticked sets").clicked() {
            self.col_save(false);
            ui.close();
        }
        if ui.add_enabled(idle, egui::Button::new("Save collection as...")).clicked() {
            self.col_save(true);
            ui.close();
        }
        ui.separator();
        ui.label(egui::RichText::new("Recent").color(DIM));
        if self.cfg.recent_lists.is_empty() {
            ui.label(egui::RichText::new("none yet").color(DIM));
        }
        let mut open = None;
        for p in &self.cfg.recent_lists {
            if ui
                .add_enabled(idle, egui::Button::new(collection::name(p)))
                .on_hover_text(p.display().to_string())
                .clicked()
            {
                open = Some(p.clone());
            }
        }
        if let Some(p) = open {
            self.col_open(p);
            ui.close();
        }
        ui.separator();
        let mut at_start = !self.cfg.no_open_last_list;
        if ui.checkbox(&mut at_start, "Open it again at start").changed() {
            self.cfg.no_open_last_list = !at_start;
            self.checked_dirty = true;
        }
    }

    /// Runs `work` on a worker thread.
    fn start(
        &mut self,
        what: &'static str,
        ctx: egui::Context,
        work: impl FnOnce(Arc<Shared>, mpsc::Sender<Job>) + Send + 'static,
    ) {
        let (tx, rx) = mpsc::channel();
        self.shared = Arc::new(Shared::default());
        let sh = self.shared.clone();
        self.rx = Some(rx);
        self.busy = Some(what);
        self.worker = Some(std::thread::spawn(move || {
            work(sh, tx);
            ctx.request_repaint();
        }));
    }

    fn options(&self) -> Option<Options> {
        let target = self.target_text.trim();
        if target.is_empty() || self.cfg.sources.is_empty() {
            return None;
        }
        Some(Options {
            sources: self.cfg.sources.clone(),
            target: PathBuf::from(target),
            sets: Vec::new(),
            no_clones: self.cfg.no_clones,
            partial: self.cfg.partial,
            verify: self.cfg.verify,
            format: self.cfg.format,
            jobs: 4,
        })
    }

    /// The scan and the writing can start.
    fn ready(&self) -> bool {
        self.busy.is_none() && self.list.is_some() && self.options().is_some()
    }

    /// Makes the Art column's marks again when the scan, the pictures or the folders changed: one listing of
    /// each art folder and lookups in the cached libretro-thumbnails index (no network).
    fn refresh_art_marks(&mut self) {
        let target = self.target();
        let dirs = self.art_dirs();
        let folders: Vec<Option<PathBuf>> = Kind::ALL.iter().map(|&k| dirs.dir(target.as_deref(), k)).collect();
        let key = (self.data_gen, self.art_gen, format!("{folders:?}"));
        if self.art_marks.as_ref().is_some_and(|(k, _)| *k == key) {
            return;
        }
        let (Some(s), Some(list)) = (&self.scan, self.list.clone()) else {
            self.art_marks = Some((key, HashMap::new()));
            self.art_ver += 1;
            return;
        };
        if self.art_index.is_none() {
            self.art_index = Some(art::cached_index());
        }
        let idx = self.art_index.as_ref().and_then(|i| i.as_ref());
        let have: Vec<HashSet<String>> = folders
            .iter()
            .map(|d| {
                d.as_ref()
                    .and_then(|d| std::fs::read_dir(d).ok())
                    .map(|rd| {
                        rd.filter_map(|e| e.ok())
                            .filter_map(|e| {
                                let n = e.file_name().to_string_lossy().to_lowercase();
                                n.strip_suffix(".png").map(str::to_string)
                            })
                            .collect()
                    })
                    .unwrap_or_default()
            })
            .collect();
        let mut m = HashMap::with_capacity(s.rows.len());
        for r in &s.rows {
            let g = self.game_ix.get(&r.name).map(|&i| &list.games[i]);
            let parent = g.and_then(|g| self.game_ix.get(&g.parent)).map(|&i| &list.games[i]);
            let mut v = [0u8; 3];
            for k in Kind::ALL {
                let i = k.index();
                v[i] = if have[i].contains(&r.name.to_lowercase()) {
                    2
                } else if g.is_some_and(|g| idx.and_then(|x| x.matchers.get(&k)).is_some_and(|mt| mt.find(g, parent).is_some())) {
                    1
                } else {
                    0
                };
            }
            m.insert(r.name.clone(), v);
        }
        self.art_marks = Some((key, m));
        self.art_ver += 1;
    }

    /// The Art column's marks of a set.
    fn art_mark(&self, name: &str) -> [u8; 3] {
        self.art_marks.as_ref().and_then(|(_, m)| m.get(name).copied()).unwrap_or([0; 3])
    }

    fn target(&self) -> Option<PathBuf> {
        let t = self.target_text.trim();
        (!t.is_empty()).then(|| PathBuf::from(t))
    }

    fn art_dirs(&self) -> ArtDirs {
        let p = |s: &String| {
            let s = s.trim();
            (!s.is_empty()).then(|| PathBuf::from(s))
        };
        ArtDirs::new(p(&self.art_text[0]), p(&self.art_text[1]), p(&self.art_text[2]))
    }

    fn save_config(&mut self) {
        self.cfg.target = self.target();
        let dirs = self.art_dirs();
        self.cfg.snap_dir = dirs.custom(Kind::Snap).map(Path::to_path_buf);
        self.cfg.boxart_dir = dirs.custom(Kind::Boxart).map(Path::to_path_buf);
        self.cfg.marquee_dir = dirs.custom(Kind::Marquee).map(Path::to_path_buf);
        let mut v: Vec<String> = self.checked.iter().cloned().collect();
        v.sort();
        self.cfg.checked = v;
        self.checked_dirty = false;
        self.ratings_dirty = false;
        if !self.no_save {
            config::save(&self.cfg);
        }
    }

    fn art_kinds(&self) -> Vec<Kind> {
        if self.cfg.art_off {
            return Vec::new();
        }
        self.chosen_kinds()
    }

    /// The kinds ticked in the settings (whether artwork is on or not).
    fn chosen_kinds(&self) -> Vec<Kind> {
        let c = &self.cfg;
        [
            (c.art_snap, Kind::Snap),
            (c.art_boxart, Kind::Boxart),
            (c.art_marquee, Kind::Marquee),
        ]
        .into_iter()
        .filter(|x| x.0)
        .map(|x| x.1)
        .collect()
    }

    /// The number of ticked sets of the list and the sum of their ROM sizes.
    fn checked_total(&self) -> (usize, u64) {
        let list = self.list.as_deref();
        self.checked
            .iter()
            .filter_map(|n| self.game_ix.get(n))
            .filter(|&&i| !self.cfg.no_clones || list.is_some_and(|l| l.games[i].parent.is_empty()))
            .fold((0, 0), |(n, b), &i| (n + 1, b + self.game_bytes[i]))
    }

    /// Whether a row passes the genre filter: with no genre chosen every
    /// row passes; otherwise the row has to be in a chosen genre.
    fn genre_ok(&self, r: &engine::SetRow) -> bool {
        if self.genres.is_empty() {
            return true;
        }
        r.genre.as_ref().is_some_and(|g| self.genres.contains(g))
    }

    /// The rating of a row in half stars: the user's rating if set, else the list's (bestgames.ini).
    fn rating_of(&self, r: &engine::SetRow) -> u8 {
        if let Some(s) = self.cfg.ratings.get(&r.name) {
            return *s;
        }
        r.rating
    }

    /// Sets the user's rating of a set in half stars (clicking the stars in the details); 0 drops it (the
    /// list's rating shows again).
    fn set_rating(&mut self, name: String, half: u8) {
        if half == 0 {
            self.cfg.ratings.remove(&name);
        } else {
            self.cfg.ratings.insert(name, half.min(10));
        }
        self.ratings_dirty = true;
        self.data_gen += 1; // (the Rating sort reads the ratings)
    }

    /// The sets of a system (only parents with No clones).
    fn system_sets(&self, name: &str) -> Vec<String> {
        let Some(list) = &self.list else {
            return Vec::new();
        };
        self.groups
            .iter()
            .filter(|(n, _)| n == name)
            .flat_map(|(_, v)| v.iter())
            .map(|&i| &list.games[i])
            .filter(|g| !self.cfg.no_clones || g.parent.is_empty())
            .map(|g| g.name.clone())
            .collect()
    }

    /// Gets the artwork of `sets`.
    fn do_art(&mut self, ctx: &egui::Context, sets: Vec<String>) {
        let kinds = self.art_kinds();
        let (Some(target), Some(list)) = (self.target(), self.list.clone()) else {
            return;
        };
        if kinds.is_empty() || sets.is_empty() || self.busy.is_some() {
            return;
        }
        self.save_config();
        self.message.clear();
        let dirs = self.art_dirs();
        self.start("Getting artwork", ctx.clone(), move |sh, tx| {
            let r = art::fetch(&list, &sets, &kinds, &target, &dirs, &*sh);
            let _ = tx.send(Job::Art(r));
        });
    }

    /// Writes the named sets and gets their artwork: sets that need writing go
    /// through the fix (which gets the art after), sets already complete only
    /// get their missing artwork.
    fn copy_sets(&mut self, ctx: &egui::Context, names: Vec<String>) {
        if !self.ready() || names.is_empty() {
            return;
        }
        let any_pending = self.scan.as_ref().is_none_or(|s| {
            s.rows
                .iter()
                .any(|r| pending(r.status()) && names.contains(&r.name))
        });
        if any_pending {
            self.do_fix(ctx, Some(names.into_iter().collect()));
        } else if self.art_kinds().is_empty() {
            self.message = "Already complete; artwork is off.".into();
        } else {
            self.do_art(ctx, names);
        }
    }

    /// Takes in a new list: its systems and sizes.
    fn is_new(&self, set: &str) -> bool {
        self.new_sets.as_ref().is_some_and(|n| n.names.contains(set))
    }

    /// Finds the sets the list's release added (on its own thread: it may download older lists).
    fn find_new_sets(&mut self, ctx: &egui::Context, offline: bool) {
        let Some(l) = &self.list else { return };
        let version = l.version.clone();
        let cur: HashSet<String> = l.games.iter().map(|g| g.name.clone()).collect();
        let (tx, rx) = mpsc::channel();
        self.new_rx = Some(rx);
        self.new_sets = None;
        self.only_new = false;
        let ctx = ctx.clone();
        std::thread::spawn(move || {
            let _ = tx.send(romlist::new_sets(&version, &cur, offline));
            ctx.request_repaint();
        });
    }

    fn set_list(&mut self, list: RomList) {
        self.groups = list.groups();
        self.game_ix = list
            .games
            .iter()
            .enumerate()
            .map(|(i, g)| (g.name.clone(), i))
            .collect();
        self.game_bytes = list.games.iter().map(|g| g.bytes()).collect();
        if self.sys.as_ref().is_some_and(|s| !self.groups.iter().any(|g| &g.0 == s)) {
            self.sys = None;
        }
        self.list = Some(Arc::new(list));
        self.data_gen += 1;
        self.art_index = None;
        self.art_gen += 1;
        self.clear_thumbs();
    }

    fn clear_thumbs(&mut self) {
        self.thumbs.clear();
        self.thumb_order.clear();
    }

    /// The preview of a set's artwork (loaded from disk once, LRU).
    fn thumb(&mut self, ctx: &egui::Context, set: &str, k: Kind) -> Option<Thumb> {
        let key = (set.to_string(), k);
        if let Some(t) = self.thumbs.get(&key) {
            let t = t.clone();
            if let Some(p) = self.thumb_order.iter().position(|x| *x == key) {
                let x = self.thumb_order.remove(p).unwrap();
                self.thumb_order.push_back(x);
            }
            return t;
        }
        let list = self.list.clone()?;
        let g = &list.games[*self.game_ix.get(set)?];
        let parent = self.game_ix.get(&g.parent).map(|&i| &list.games[i]);
        if self.art_index.is_none() {
            self.art_index = Some(art::cached_index());
        }
        let target = self.target();
        let dirs = self.art_dirs();
        let idx = self.art_index.as_ref().and_then(|i| i.as_ref());
        let th = art::local_file(target.as_deref(), &dirs, k, g, parent, idx).and_then(|path| {
            let img = image::load_from_memory(&std::fs::read(&path).ok()?).ok()?;
            let img = if img.width().max(img.height()) > art::MAX_SIDE {
                img.thumbnail(art::MAX_SIDE, art::MAX_SIDE)
            } else {
                img
            };
            let rgba = img.to_rgba8();
            let ci = egui::ColorImage::from_rgba_unmultiplied(
                [rgba.width() as usize, rgba.height() as usize],
                rgba.as_raw(),
            );
            let tex = ctx.load_texture(
                format!("art/{set}/{}", k.folder()),
                ci,
                egui::TextureOptions::LINEAR,
            );
            Some(Thumb { tex, path })
        });
        self.thumbs.insert(key.clone(), th.clone());
        self.thumb_order.push_back(key);
        while self.thumb_order.len() > THUMBS {
            if let Some(old) = self.thumb_order.pop_front() {
                self.thumbs.remove(&old);
            }
        }
        th
    }

    /// Opens the large viewer on a picture file.
    fn open_viewer(&mut self, ctx: &egui::Context, path: &Path) {
        let Ok(data) = std::fs::read(path) else {
            self.message = format!("Cannot read {}", path.display());
            return;
        };
        let Ok(img) = image::load_from_memory(&data) else {
            self.message = format!("Cannot decode {}", path.display());
            return;
        };
        let px = [img.width() as usize, img.height() as usize];
        let img = if img.width().max(img.height()) > 4096 {
            img.thumbnail(4096, 4096)
        } else {
            img
        };
        let rgba = img.to_rgba8();
        let ci = egui::ColorImage::from_rgba_unmultiplied(
            [rgba.width() as usize, rgba.height() as usize],
            rgba.as_raw(),
        );
        self.viewer = Some(Viewer {
            tex: ctx.load_texture("viewer", ci, egui::TextureOptions::LINEAR),
            path: path.to_path_buf(),
            px,
            bytes: data.len() as u64,
        });
    }

    /// Scans again when the table's scan was made with other folders, No clones, Partial or format (once per
    /// change: a failed scan is not retried).
    fn rescan_if_stale(&mut self, ctx: &egui::Context) {
        if self.busy.is_some() || self.scan.is_none() || self.list.is_none() {
            return;
        }
        let Some(s) = &self.scan_opts else { return };
        let c = &self.cfg;
        let saved = c.target.clone().unwrap_or_default();
        if s.sources == c.sources
            && s.target == saved
            && s.no_clones == c.no_clones
            && s.partial == c.partial
            && s.format == c.format
        {
            self.stale_tried = None;
            return;
        }
        let key = format!("{:?}|{:?}|{}|{}|{:?}", c.sources, saved, c.no_clones, c.partial, c.format);
        if self.stale_tried.as_deref() == Some(key.as_str()) || self.options().is_none() {
            return;
        }
        self.stale_tried = Some(key);
        self.do_scan(ctx);
    }

    fn do_scan(&mut self, ctx: &egui::Context) {
        let (Some(o), Some(list)) = (self.options(), self.list.clone()) else {
            return;
        };
        self.save_config();
        self.selected = None;
        self.picked.clear();
        self.fixstats = None;
        self.message.clear();
        self.start("Scanning", ctx.clone(), move |sh, tx| {
            let r = engine::scan(&list, &o, &*sh);
            let _ = tx.send(Job::Scan(r, o));
        });
    }

    /// Writes every pending set, or (`only`) just the named ones, then gets
    /// the artwork of the sets written, of the named sets complete in the
    /// target and (when writing all) of the ticked sets complete in the target.
    fn do_fix(&mut self, ctx: &egui::Context, only: Option<HashSet<String>>) {
        let (Some(o), Some(list)) = (self.options(), self.list.clone()) else {
            return;
        };
        self.save_config();
        // The plan holds while the folders and plan options are the same.
        let fresh = self.scan_opts.as_ref().is_some_and(|s| {
            s.sources == o.sources
                && s.target == o.target
                && s.no_clones == o.no_clones
                && s.partial == o.partial
                && s.format == o.format
        });
        let prev = if fresh { self.scan.take() } else { None };
        let name_of = |it: &Item| match (it, &self.scan.as_ref().or(prev.as_ref())) {
            (Item::Set(i), Some(s)) => s.rows.get(*i).map(|r| r.name.clone()),
            _ => None,
        };
        self.keep_sel = Some((self.selected.as_ref().and_then(name_of), self.picked.iter().filter_map(name_of).collect()));
        self.selected = None;
        self.picked.clear();
        self.message.clear();
        let kinds = self.art_kinds();
        let dirs = self.art_dirs();
        let checked = self.checked.clone();
        // (the ratings set on the Vita, in the app's Info: ROM Copy's own from now on)
        let my = meta::read_my_ratings(&art::art_root(&o.target));
        if !my.is_empty() {
            for (name, h) in my {
                self.cfg.ratings.insert(name, h);
            }
            self.ratings_dirty = true;
            self.data_gen += 1;
        }
        let ratings = self.cfg.ratings.clone();
        self.start("Writing", ctx.clone(), move |sh, tx| {
            let scan = match prev {
                Some(s) => Ok(s),
                None => engine::scan(&list, &o, &*sh),
            };
            let r = scan.map(|mut s| {
                let f = engine::fix(&mut s, &o, &*sh, only.as_ref());
                // (the ratings for the Vita app, next to the ROM folder like the artwork)
                if !f.stopped {
                    match meta::write_ratings(&art::art_root(&o.target), &list, &ratings) {
                        Ok(_) => meta::drop_my_ratings(&art::art_root(&o.target)),
                        Err(e) => sh.warn(format!("ratings: {e}")),
                    }
                }
                let mut a = None;
                if !kinds.is_empty() && !f.stopped {
                    let sets: Vec<String> = s
                        .rows
                        .iter()
                        .filter(|r| {
                            let wanted = match &only {
                                Some(only) => only.contains(&r.name),
                                None => checked.contains(&r.name),
                            };
                            r.done.is_some_and(|d| d != engine::Done::Failed)
                                || (r.in_target() && wanted)
                        })
                        .map(|r| r.name.clone())
                        .collect();
                    a = Some(match art::fetch(&list, &sets, &kinds, &o.target, &dirs, &*sh) {
                        Ok(a) => a,
                        Err(e) => {
                            sh.warn(format!("artwork: {e}"));
                            ArtStats {
                                stopped: Some(e),
                                ..Default::default()
                            }
                        }
                    });
                }
                (s, f, a)
            });
            let _ = tx.send(Job::Fix(r, o));
        });
    }

    /// The primary action: the ticked sets, or every set that needs writing.
    fn do_copy(&mut self, ctx: &egui::Context) {
        let n = self.checked_total().0;
        if n > 0 {
            let only: HashSet<String> = self
                .checked
                .iter()
                .filter(|s| {
                    self.game_ix.get(*s).is_some_and(|&i| {
                        !self.cfg.no_clones || self.list.as_ref().is_some_and(|l| l.games[i].parent.is_empty())
                    })
                })
                .cloned()
                .collect();
            self.do_fix(ctx, Some(only));
        } else {
            self.do_fix(ctx, None);
        }
    }

    fn check_updates(&mut self, ctx: &egui::Context) {
        if self.busy.is_some() {
            return;
        }
        self.update_note = "Checking...".into();
        let test = update::test_newer();
        self.start("Checking for updates", ctx.clone(), move |_, tx| {
            let r = match test {
                Some(t) => Ok(Some(t)),
                None => romlist::check_tool(),
            };
            let _ = tx.send(Job::Check(r));
        });
    }

    /// "Update...": asks first; without a file for this system it opens the
    /// release page instead.
    fn ask_update(&mut self, ctx: &egui::Context) {
        let Some(n) = &self.newer else { return };
        if update::pick_asset(n).is_some() {
            self.update_ask = true;
        } else {
            ctx.open_url(egui::OpenUrl::new_tab(&n.url));
            self.message = "No download for this system in that release; its page is open in the browser.".into();
        }
    }

    fn do_update(&mut self, ctx: &egui::Context) {
        let Some(n) = self.newer.clone() else { return };
        if self.busy.is_some() {
            return;
        }
        self.save_config();
        self.message.clear();
        self.start("Updating", ctx.clone(), move |sh, tx| {
            let _ = tx.send(Job::Update(update::install(&n, &*sh)));
        });
    }

    fn poll(&mut self, ctx: &egui::Context) {
        if let Some(Ok(n)) = self.new_rx.as_ref().map(|r| r.try_recv()) {
            self.new_rx = None;
            self.new_sets = n;
            if self.new_sets.is_some() && std::env::var_os("RBX_ROMCOPY_SHOT_NEW").is_some() {
                self.only_new = true;
            }
        }
        let Some(rx) = &self.rx else { return };
        let Ok(job) = rx.try_recv() else { return };
        let auto = self.autotest.clone();
        if let Some(path) = &auto {
            match &job {
                Job::List(_) => {}
                Job::Fix(Ok((s, f, a)), o) => {
                    let mut t = engine::report(s, Some(f), o);
                    if let Some(a) = a {
                        t.push_str(&art::report(a));
                    }
                    let _ = std::fs::write(path, t);
                    self.close_at = Some(Instant::now() + Duration::from_secs(6));
                }
                _ => self.close_at = Some(Instant::now() + Duration::from_secs(6)),
            }
        }
        self.rx = None;
        self.busy = None;
        self.clear_thumbs();
        match job {
            Job::List(Ok(l)) => {
                self.list_note = format!("ROM list: {}, {} sets", l.note, l.list.games.len());
                self.list_offline = l.offline;
                self.newer = update::test_newer().or(l.newer);
                let offline = l.offline;
                self.set_list(l.list);
                if auto.is_none() {
                    self.find_new_sets(ctx, offline);
                }
                if auto.is_some() {
                    // (REBOX_ROMCOPY_AUTOTEST_ONLY=a,b: the "Copy checked" path)
                    let only = std::env::var("REBOX_ROMCOPY_AUTOTEST_ONLY")
                        .ok()
                        .map(|v| v.split(',').map(|n| n.trim().to_string()).collect());
                    self.do_fix(ctx, only);
                } else if self.shot.as_ref().is_some_and(|s| s.scanned) {
                    self.sys = std::env::var("RBX_ROMCOPY_SHOT_SYS").ok();
                    self.do_scan(ctx);
                } else if std::env::var_os(update::TEST_GO_ENV).is_some() && self.newer.is_some() {
                    // Test hook only: confirm the update of the local test file.
                    self.do_update(ctx);
                }
            }
            Job::List(Err(e)) => {
                self.list_note = format!("No ROM list: {e}");
                self.list_offline = true;
                self.newer = update::test_newer();
            }
            Job::Scan(Ok(s), o) => {
                self.message = format!("Scan took {:.1} s.", s.secs);
                self.update_have(&s);
                self.data_gen += 1;
                self.art_gen += 1;
                self.scan = Some(s);
                self.scan_opts = Some(o);
            }
            Job::Scan(Err(e), _) => self.message = format!("Scan: {e}"),
            Job::Fix(Ok((s, f, a)), o) => {
                self.message = if f.stopped {
                    "Stopped; the file being written was removed.".into()
                } else {
                    format!("Done in {:.1} s.", f.secs)
                };
                if let Some(a) = &a {
                    self.message = format!("{}  {}", self.message, art::summary(a));
                    self.art_index = None;
                    self.art_gen += 1;
                }
                self.update_have(&s);
                self.data_gen += 1;
                // (the rows selected before the copy, again)
                if let Some((sel, picked)) = self.keep_sel.take() {
                    let ix = |n: &String| s.rows.iter().position(|r| &r.name == n).map(Item::Set);
                    self.selected = sel.as_ref().and_then(ix);
                    self.picked = picked.iter().filter_map(ix).collect();
                }
                self.scan = Some(s);
                self.scan_opts = Some(o);
                self.fixstats = Some(f);
                self.art_stats = a;
            }
            Job::Fix(Err(e), _) => self.message = format!("Copy: {e}"),
            Job::Art(Ok(a)) => {
                self.message = art::summary(&a);
                self.art_index = None;
                self.art_gen += 1;
                self.art_stats = Some(a);
            }
            Job::Art(Err(e)) => self.message = format!("Artwork: {e}"),
            Job::Check(Ok(n)) => {
                self.update_note = match &n {
                    Some(n) => format!("{} is out.", n.tag),
                    None => format!("You have the latest version ({}).", env!("CARGO_PKG_VERSION")),
                };
                self.newer = n;
            }
            Job::Check(Err(e)) => self.update_note = format!("Cannot check: {e}"),
            Job::Update(Ok(exe)) => match update::restart(&exe) {
                Ok(()) => {
                    self.save_config();
                    ctx.send_viewport_cmd(egui::ViewportCommand::Close);
                }
                Err(e) => {
                    self.message = format!("Updated; start the program again ({e})");
                }
            },
            Job::Update(Err(e)) => self.message = format!("Update failed: {e}"),
        }
    }

    /// Notes the sets complete in the target.
    fn update_have(&mut self, s: &Scan) {
        self.have = s
            .rows
            .iter()
            .filter(|r| r.in_target())
            .map(|r| r.name.clone())
            .collect();
    }

    /// The table's rows, filtered and sorted (rebuilt only when the scan, the
    /// filter or the sort changes).
    fn items(&mut self) -> Arc<Vec<Item>> {
        self.refresh_art_marks();
        let key = ItemsKey {
            gen: self.data_gen,
            art: self.art_ver,
            search: self.search.clone(),
            shown: Status::ALL.into_iter().filter(|s| self.shown.contains(s)).collect(),
            sys: self.sys.clone(),
            genres: {
                let mut g: Vec<String> = self.genres.iter().cloned().collect();
                g.sort();
                g
            },
            only_new: self.only_new,
            sort: (self.cfg.sort_col.clone(), self.cfg.sort_desc),
        };
        if let Some((k, v)) = &self.items_cache {
            if *k == key {
                return v.clone();
            }
        }
        let v = Arc::new(self.build_items());
        self.items_cache = Some((key, v.clone()));
        v
    }

    fn build_items(&self) -> Vec<Item> {
        let Some(s) = &self.scan else {
            return Vec::new();
        };
        let q = self.search.trim().to_lowercase();
        let hit = |a: &str, b: &str| {
            q.is_empty() || a.to_lowercase().contains(&q) || b.to_lowercase().contains(&q)
        };
        let mut v: Vec<Item> = s
            .rows
            .iter()
            .enumerate()
            .filter(|(_, r)| {
                self.shown.contains(&r.status())
                    && self.sys.as_ref().is_none_or(|t| &r.tab == t)
                    && (hit(&r.name, &r.title) || hit(&r.maker, &r.board))
                    && self.genre_ok(r)
                    && (!self.only_new || self.is_new(&r.name))
            })
            .map(|(i, _)| Item::Set(i))
            .collect();
        // Sorted by the chosen column, ties by set name; by default by
        // system, then set.
        let rank = |st: Status| Status::ALL.iter().position(|x| *x == st).unwrap_or(0);
        let col = self.cfg.sort_col.as_str();
        let lower = |a: &str| a.to_lowercase();
        let cmp = |a: &Item, b: &Item| {
            let (Item::Set(a), Item::Set(b)) = (a, b) else {
                return std::cmp::Ordering::Equal;
            };
            let (a, b) = (&s.rows[*a], &s.rows[*b]);
            let main = match col {
                "set" => std::cmp::Ordering::Equal,
                "title" => lower(&a.title).cmp(&lower(&b.title)),
                "maker" => lower(&a.maker).cmp(&lower(&b.maker)),
                "board" => lower(&a.board).cmp(&lower(&b.board)),
                "genre" => a.genre.as_deref().map(lower).cmp(&b.genre.as_deref().map(lower)),
                "parent" => lower(&a.parent).cmp(&lower(&b.parent)),
                "files" => a.files.cmp(&b.files),
                "rating" => self.rating_of(a).cmp(&self.rating_of(b)),
                "art" => {
                    // (the pictures in the art folder count most, then the ones to fetch)
                    let w = |m: [u8; 3]| m.iter().map(|&x| if x == 2 { 4 } else { x as u32 }).sum::<u32>();
                    w(self.art_mark(&a.name)).cmp(&w(self.art_mark(&b.name)))
                }
                "status" => rank(a.status()).cmp(&rank(b.status())),
                _ => lower(&a.tab).cmp(&lower(&b.tab)),
            };
            main.then_with(|| a.name.cmp(&b.name))
        };
        if self.cfg.sort_desc {
            v.sort_by(|a, b| cmp(b, a));
        } else {
            v.sort_by(cmp);
        }
        if self.shown.contains(&Status::Unknown) && self.sys.is_none() {
            for (i, p) in s.unknown.iter().enumerate() {
                if hit(&p.display().to_string(), "") {
                    v.push(Item::Unknown(i));
                }
            }
        }
        v
    }

    fn titlebar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if let Some(t) = &self.logo {
                ui.add(egui::Image::new(t).fit_to_exact_size(egui::vec2(20.0, 20.0)));
            }
            brand(ui, " ROM Copy", 15.0);
            ui.label(egui::RichText::new(env!("CARGO_PKG_VERSION")).color(DIM).size(12.0));
            if let Some(f) = &self.col_file {
                let changed = self.checked != self.col_saved
                    || self.col_saved_setup.as_ref().is_some_and(|s| *s != self.current_setup());
                let star = if changed { "*" } else { "" };
                ui.label(egui::RichText::new(format!("\u{b7}  {}{star}", collection::name(f))).size(13.0))
                    .on_hover_text(f.display().to_string());
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add(egui::Button::new("About").frame(false))
                    .on_hover_text("About this tool")
                    .clicked()
                {
                    self.about = true;
                }
                if ui
                    .add(egui::Button::new("\u{2699} Settings").frame(false))
                    .on_hover_text("Copy options, artwork folders, ROM list, report, updates")
                    .clicked()
                {
                    self.settings = true;
                }
                ui.menu_button("Collection", |ui| self.col_menu(ui))
                    .response
                    .on_hover_text("Save the ticked sets under a name, open them again");
            });
        });
    }

    /// The notices: a newer release, or no ROM list.
    fn notice(&mut self, ui: &mut egui::Ui) {
        let idle = self.busy.is_none();
        ui.horizontal(|ui| {
            if let Some(n) = self.newer.clone() {
                ui.label(egui::RichText::new(format!("rebox-romcopy {} is out.", n.tag.trim_start_matches("romcopy-"))).color(GOLD));
                if ui
                    .add_enabled(idle, egui::Button::new("Update..."))
                    .on_hover_text("Download it, replace this program and restart (asks first)")
                    .clicked()
                {
                    self.ask_update(ui.ctx());
                }
                if ui.button("Release page").on_hover_text(&n.url).clicked() {
                    ui.ctx().open_url(egui::OpenUrl::new_tab(&n.url));
                }
            }
            if self.list.is_none() && idle {
                ui.colored_label(WARN, &self.list_note);
                if ui.button("Retry").on_hover_text("Fetch the ROM list again").clicked() {
                    self.reload_list(ui.ctx());
                }
                if ui
                    .button("Open list file...")
                    .on_hover_text("A rebox_romlist.json downloaded from a ReBOX release (works offline)")
                    .clicked()
                {
                    self.open_list(ui.ctx());
                }
            }
        });
    }

    fn reload_list(&mut self, ctx: &egui::Context) {
        if self.busy.is_some() {
            return;
        }
        self.start("Loading the ROM list", ctx.clone(), |_, tx| {
            let _ = tx.send(Job::List(romlist::load(None, false)));
        });
    }

    fn open_list(&mut self, ctx: &egui::Context) {
        if self.busy.is_some() {
            return;
        }
        if let Some(p) = rfd::FileDialog::new()
            .set_title("rebox_romlist.json")
            .add_filter("ROM list", &["json"])
            .pick_file()
        {
            self.start("Loading the ROM list", ctx.clone(), move |_, tx| {
                let _ = tx.send(Job::List(romlist::load(Some(&p), false)));
            });
        }
    }

    /// The folders: sources and target.
    fn folders(&mut self, ui: &mut egui::Ui) {
        let idle = self.busy.is_none();
        let mut changed = false;
        ui.add_space(6.0);
        egui::Grid::new("folders")
            .num_columns(2)
            .spacing([12.0, 6.0])
            .min_col_width(64.0)
            .show(ui, |ui| {
                let mut remove = None;
                let mut open = None;
                for (i, s) in self.cfg.sources.iter().enumerate() {
                    if i == 0 {
                        ui.label("Sources").on_hover_text(
                            "MAME ROM folders (non-merged, split or merged); subfolders are searched",
                        );
                    } else {
                        ui.label("");
                    }
                    let mut t = s.display().to_string();
                    let (_, o, rm, _) = folder_row(
                        ui,
                        &mut t,
                        false,
                        "",
                        RowButtons { side: "Remove", side_tip: "Remove this source folder", open_empty: false, clear: false },
                        idle,
                    );
                    if o {
                        open = Some(s.clone());
                    }
                    if rm {
                        remove = Some(i);
                    }
                    ui.end_row();
                }
                if self.cfg.sources.is_empty() {
                    ui.label("Sources").on_hover_text(
                        "MAME ROM folders (non-merged, split or merged); subfolders are searched",
                    );
                } else {
                    ui.label("");
                }
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(idle, egui::Button::new("Add source folder..."))
                        .on_hover_text("Add a MAME ROM folder")
                        .clicked()
                    {
                        if let Some(p) = rfd::FileDialog::new().set_title("A MAME ROM folder").pick_folder() {
                            if !self.cfg.sources.contains(&p) {
                                self.cfg.sources.push(p);
                                changed = true;
                            }
                        }
                    }
                    if self.cfg.sources.is_empty() {
                        ui.weak("Your MAME ROM folders (any set type).");
                    }
                });
                ui.end_row();
                if let Some(i) = remove {
                    self.cfg.sources.remove(i);
                    changed = true;
                }
                if let Some(p) = open {
                    update::open_path(&p);
                }

                ui.label("Target").on_hover_text(
                    "The ReBOX roms folder: data/rebox/roms on the Vita's card (VitaShell USB or a card reader)",
                );
                let (r, o, browse, _) = folder_row(
                    ui,
                    &mut self.target_text,
                    true,
                    "The ReBOX roms folder, e.g. F:\\data\\rebox\\roms",
                    RowButtons { side: "Browse...", side_tip: "Pick the target folder", open_empty: false, clear: false },
                    idle,
                );
                if r.lost_focus() {
                    changed = true;
                }
                if o {
                    update::open_path(Path::new(self.target_text.trim()));
                }
                if browse {
                    let mut d = rfd::FileDialog::new().set_title("The ReBOX roms folder");
                    if !self.target_text.trim().is_empty() {
                        d = d.set_directory(self.target_text.trim());
                    }
                    if let Some(p) = d.pick_folder() {
                        self.target_text = p.display().to_string();
                        changed = true;
                    }
                }
                ui.end_row();
            });
        if changed {
            self.save_config();
        }
    }

    /// The main actions: Scan (Stop while working), Copy, the artwork toggle
    /// and the table's filter.
    fn actions(&mut self, ui: &mut egui::Ui) {
        ui.add_space(2.0);
        ui.horizontal(|ui| {
            let ready = self.ready();
            let size = egui::vec2(96.0, 26.0);
            if self.busy.is_some() && self.list.is_some() {
                if ui
                    .add(egui::Button::new("Stop").min_size(size))
                    .on_hover_text("Stop cleanly; the file being written is removed (Esc)")
                    .clicked()
                {
                    self.shared.cancel.store(true, Ordering::Relaxed);
                }
            } else if ui
                .add_enabled(ready, egui::Button::new("Scan").min_size(size))
                .on_hover_text("Check the target against the ROM list and plan the copies (F5)")
                .on_disabled_hover_text("Add a source folder and pick the target first")
                .clicked()
            {
                self.do_scan(ui.ctx());
            }
            let n = self.checked_total().0;
            let (label, tip) = if n > 0 {
                (
                    format!("Copy checked ({n})"),
                    "Write the ticked sets and get their artwork",
                )
            } else {
                (
                    "Copy all needed".to_string(),
                    "Write every set that can be completed (scans first if needed); tick sets to copy only those",
                )
            };
            let copy = egui::Button::new(egui::RichText::new(label).strong())
                .fill(egui::Color32::from_rgb(0x2b, 0x3d, 0x5c))
                .min_size(egui::vec2(150.0, 26.0));
            if ui
                .add_enabled(ready, copy)
                .on_hover_text(tip)
                .on_disabled_hover_text("Add a source folder and pick the target first")
                .clicked()
            {
                self.do_copy(ui.ctx());
            }
            ui.separator();
            let mut on = !self.cfg.art_off;
            let kinds: Vec<&str> = self.chosen_kinds().iter().map(|k| k.label()).collect();
            let tip = if kinds.is_empty() {
                "Get artwork with the ROMs; choose the kinds in Settings".to_string()
            } else {
                format!("Get artwork with the ROMs: {} (Settings to change)", kinds.join(", "))
            };
            if ui
                .add_enabled(self.busy.is_none(), egui::Checkbox::new(&mut on, "Artwork"))
                .on_hover_text(&tip)
                .changed()
            {
                self.cfg.art_off = !on;
                if on && kinds.is_empty() {
                    self.cfg.art_snap = true;
                    self.cfg.art_boxart = true;
                    self.cfg.art_marquee = true;
                }
                self.save_config();
            }
            let kinds: Vec<&str> = self.chosen_kinds().iter().map(|k| k.label()).collect();
            if ui
                .add(egui::Label::new(egui::RichText::new(kinds.join(", ")).color(DIM).size(12.0)).sense(egui::Sense::click()))
                .on_hover_text("Choose the kinds and folders in Settings")
                .clicked()
            {
                self.settings = true;
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                ui.add(
                    egui::TextEdit::singleline(&mut self.search)
                        .hint_text("Search sets")
                        .desired_width(180.0),
                )
                .on_hover_text("Set, title, manufacturer or board");
            });
        });
        ui.add_space(4.0);
    }

    fn settings_box(&mut self, ctx: &egui::Context) {
        let idle = self.busy.is_none();
        let mut changed = false;
        let mut close = false;
        let r = egui::Modal::new(egui::Id::unique("settings"))
            .backdrop_color(egui::Color32::from_black_alpha(150))
            .show(ctx, |ui| {
                ui.set_width(600.0);
                ui.label(egui::RichText::new("Settings").strong().size(17.0));
                section(ui, "Copying");
                ui.add_enabled_ui(idle, |ui| {
                    egui::Grid::new("set_copy").num_columns(2).spacing([12.0, 4.0]).show(ui, |ui| {
                        let mut row = |ui: &mut egui::Ui, v: &mut bool, name: &str, what: &str| {
                            changed |= ui.checkbox(v, name).changed();
                            ui.label(egui::RichText::new(what).color(DIM));
                            ui.end_row();
                        };
                        row(ui, &mut self.cfg.no_clones, "No clones", "Parent sets only");
                        row(ui, &mut self.cfg.partial, "Partial", "Also write sets that stay incomplete, when they gain files");
                        row(ui, &mut self.cfg.verify, "Verify", "Unpack every written file and check the CRCs");
                        ui.horizontal(|ui| {
                            ui.label("Write sets as");
                            changed |= ui.radio_value(&mut self.cfg.format, Format::Zip, "ZIP").changed();
                            changed |= ui.radio_value(&mut self.cfg.format, Format::SevenZ, "7z").changed();
                        });
                        ui.label(
                            egui::RichText::new(
                                "7z: LZMA2 with a dictionary of at most 16 MB. A set fixed in the other format is \
                                 written in this one, and its old file removed.",
                            )
                            .color(DIM),
                        );
                        ui.end_row();
                    });
                });

                section(ui, "Artwork");
                ui.label(
                    egui::RichText::new("From the libretro-thumbnails MAME collection, scaled to 512 px. Empty folder: the default one next to the roms folder.")
                        .color(DIM),
                );
                ui.add_space(2.0);
                let target = self.target();
                ui.add_enabled_ui(idle, |ui| {
                    egui::Grid::new("set_art").num_columns(2).spacing([12.0, 6.0]).min_col_width(80.0).show(ui, |ui| {
                        for k in Kind::ALL {
                            let on = match k {
                                Kind::Snap => &mut self.cfg.art_snap,
                                Kind::Boxart => &mut self.cfg.art_boxart,
                                Kind::Marquee => &mut self.cfg.art_marquee,
                            };
                            let name = match k {
                                Kind::Snap => "Snap",
                                Kind::Boxart => "Box art",
                                Kind::Marquee => "Marquee",
                            };
                            let tip = match k {
                                Kind::Snap => "A picture of the game running",
                                Kind::Boxart => "The cabinet flyer or box",
                                Kind::Marquee => "The game's logo",
                            };
                            changed |= ui.checkbox(on, name).on_hover_text(tip).changed();
                            let def = target
                                .as_deref()
                                .map(|t| art::art_root(t).join(k.folder()).display().to_string())
                                .unwrap_or_else(|| format!("{} next to the roms folder", k.folder()));
                            let text = &mut self.art_text[k.index()];
                            let (r, open, browse, clear) = folder_row(
                                ui,
                                text,
                                true,
                                &def,
                                RowButtons { side: "Browse...", side_tip: "Pick the folder", open_empty: target.is_some(), clear: true },
                                idle,
                            );
                            if r.lost_focus() {
                                changed = true;
                            }
                            if open {
                                let p = if text.trim().is_empty() { def.clone() } else { text.trim().to_string() };
                                update::open_path(Path::new(&p));
                            }
                            if browse {
                                if let Some(p) = rfd::FileDialog::new().set_title(format!("The {} folder", k.label())).pick_folder() {
                                    *text = p.display().to_string();
                                    changed = true;
                                }
                            }
                            if clear {
                                text.clear();
                                changed = true;
                            }
                            ui.end_row();
                        }
                    });
                });

                section(ui, "ROM list");
                ui.label(egui::RichText::new(&self.list_note).color(if self.list_offline { WARN } else { DIM }));
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(idle, egui::Button::new("Reload latest"))
                        .on_hover_text("Fetch the list of the latest ReBOX release")
                        .clicked()
                    {
                        self.reload_list(ui.ctx());
                    }
                    if ui
                        .add_enabled(idle, egui::Button::new("Open list file..."))
                        .on_hover_text("A rebox_romlist.json downloaded from a ReBOX release (works offline)")
                        .clicked()
                    {
                        self.open_list(ui.ctx());
                    }
                });

                section(ui, "Report");
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(idle && self.scan.is_some(), egui::Button::new("Save report..."))
                        .on_hover_text("Every set, the missing file names and the artwork results in a text file")
                        .on_disabled_hover_text("Scan first")
                        .clicked()
                    {
                        self.save_report();
                    }
                });

                section(ui, "Updates");
                self.update_row(ui);

                ui.add_space(8.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
                    if ui.button("Close").clicked() {
                        close = true;
                    }
                });
            });
        if changed {
            self.save_config();
        }
        if close || r.should_close() {
            self.save_config();
            self.settings = false;
        }
    }

    /// "Check for updates" and its answer (Settings and About).
    fn update_row(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if ui
                .add_enabled(self.busy.is_none(), egui::Button::new("Check for updates"))
                .on_hover_text("Ask GitHub for a newer rebox-romcopy")
                .clicked()
            {
                self.check_updates(ui.ctx());
            }
            if self.newer.is_some() {
                if ui
                    .add_enabled(self.busy.is_none(), egui::Button::new("Update..."))
                    .on_hover_text("Download it, replace this program and restart (asks first)")
                    .clicked()
                {
                    self.ask_update(ui.ctx());
                }
            }
            if !self.update_note.is_empty() {
                ui.label(egui::RichText::new(&self.update_note).color(DIM));
            }
        });
    }

    fn update_box(&mut self, ctx: &egui::Context) {
        let Some(n) = self.newer.clone() else {
            self.update_ask = false;
            return;
        };
        let file = update::pick_asset(&n).map(|a| a.0).unwrap_or_default();
        let mut go = false;
        let mut cancel = false;
        let r = egui::Modal::new(egui::Id::unique("update"))
            .backdrop_color(egui::Color32::from_black_alpha(150))
            .show(ctx, |ui| {
                ui.set_width(420.0);
                ui.label(
                    egui::RichText::new(format!(
                        "Update to {}?",
                        n.tag.trim_start_matches("romcopy-")
                    ))
                    .strong()
                    .size(16.0),
                );
                ui.add_space(6.0);
                ui.label(format!(
                    "{file} is downloaded from GitHub and replaces this program, which then starts again. Your folders and settings are kept."
                ));
                ui.add_space(10.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
                    if ui.button("Cancel").clicked() {
                        cancel = true;
                    }
                    if ui
                        .add(egui::Button::new(egui::RichText::new("Update and restart").strong()))
                        .clicked()
                    {
                        go = true;
                    }
                });
            });
        if go {
            self.update_ask = false;
            self.settings = false;
            self.about = false;
            self.do_update(ctx);
        } else if cancel || r.should_close() {
            self.update_ask = false;
        }
    }

    fn about_box(&mut self, ctx: &egui::Context) {
        let logo = self.logo.clone();
        let r = egui::Modal::new(egui::Id::unique("about"))
            .backdrop_color(egui::Color32::from_black_alpha(150))
            .show(ctx, |ui| {
                ui.set_width(400.0);
                ui.style_mut().interaction.selectable_labels = false;
                ui.horizontal(|ui| {
                    if let Some(t) = &logo {
                        ui.add(egui::Image::new(t).fit_to_exact_size(egui::vec2(48.0, 48.0)));
                    }
                    ui.vertical(|ui| {
                        ui.add_space(4.0);
                        brand(ui, " ROM Copy", 18.0);
                        ui.label(
                            egui::RichText::new(format!(
                                "Version {}  \u{b7}  copies the ROM sets ReBOX runs",
                                env!("CARGO_PKG_VERSION")
                            ))
                            .color(DIM)
                            .size(12.0),
                        );
                    });
                });
                let link = |ui: &mut egui::Ui, t: &str, url: &str| {
                    if ui.button(t).on_hover_text(url).clicked() {
                        ui.ctx().open_url(egui::OpenUrl::new_tab(url));
                    }
                };
                section(ui, "Developer");
                ui.label(egui::RichText::new("Reyanon").strong());
                ui.horizontal(|ui| {
                    link(ui, "GitHub", "https://github.com/Reyanon");
                    link(ui, "ReBOX project", "https://github.com/Reyanon/ReBOX");
                });
                section(ui, "Support");
                ui.horizontal(|ui| {
                    link(ui, "Ko-fi", "https://ko-fi.com/reyanon");
                    link(ui, "Patreon", "https://www.patreon.com/Reyanon");
                });
                section(ui, "Updates");
                self.update_row(ui);
                section(ui, "License");
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;
                    ui.label("This tool is part of ReBOX, under the ");
                    ui.hyperlink_to("GPL-3.0", "https://github.com/Reyanon/ReBOX/blob/main/LICENSE");
                    ui.label(". No ROMs are included or downloaded.");
                });
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;
                    ui.label("Genres (catver.ini) and ratings (bestgames.ini): ");
                    ui.hyperlink_to("progettoSNAPS", "https://www.progettosnaps.net/support/");
                    ui.label(" by AntoPISA.");
                });
                ui.add_space(10.0);
                ui.label(
                    egui::RichText::new("For ReBOX on PS Vita. Not affiliated with Sony.")
                        .color(DIM)
                        .size(12.0),
                );
                ui.add_space(4.0);
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
                    if ui.button("Close").clicked() {
                        ui.close();
                    }
                });
            });
        if r.should_close() {
            self.about = false;
        }
    }

    fn viewer_box(&mut self, ctx: &egui::Context) {
        let Some(v) = &self.viewer else { return };
        let screen = ctx.content_rect();
        let max = egui::vec2(screen.width() * 0.86, screen.height() * 0.78);
        let size = v.tex.resolution_vec2();
        let s = (max.x / size.x).min(max.y / size.y);
        let shown = size * s;
        let mut close = false;
        let mut open = None;
        let r = egui::Modal::new(egui::Id::unique("viewer"))
            .backdrop_color(egui::Color32::from_black_alpha(190))
            .show(ctx, |ui| {
                ui.set_width(shown.x.max(320.0));
                ui.horizontal(|ui| {
                    let name = v
                        .path
                        .file_name()
                        .map(|n| n.to_string_lossy().to_string())
                        .unwrap_or_default();
                    ui.label(egui::RichText::new(name).strong());
                    ui.label(
                        egui::RichText::new(format!(
                            "{} x {} px, {}",
                            v.px[0],
                            v.px[1],
                            engine::human(v.bytes)
                        ))
                        .color(DIM),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if icon_button(ui, true, "\u{1f5d9}", "Close (Esc or a click on the image)") {
                            close = true;
                        }
                        if icon_button(ui, true, OPEN_ICON, "Open its folder") {
                            open = v.path.parent().map(Path::to_path_buf);
                        }
                    });
                });
                ui.vertical_centered(|ui| {
                    let r = ui.add(
                        egui::Image::new(&v.tex)
                            .fit_to_exact_size(shown)
                            .sense(egui::Sense::click()),
                    );
                    if r.on_hover_cursor(egui::CursorIcon::PointingHand).clicked() {
                        close = true;
                    }
                });
            });
        if let Some(p) = open {
            update::open_path(&p);
        }
        if close || r.should_close() {
            self.viewer = None;
        }
    }

    fn save_report(&mut self) {
        let (Some(s), Some(o)) = (&self.scan, &self.scan_opts) else {
            return;
        };
        if let Some(p) = rfd::FileDialog::new()
            .set_file_name("rebox_romcopy_report.txt")
            .add_filter("Text", &["txt"])
            .save_file()
        {
            let mut text = engine::report(s, self.fixstats.as_ref(), o);
            if let Some(a) = &self.art_stats {
                text.push_str(&art::report(a));
            }
            self.message = match std::fs::write(&p, text) {
                Ok(()) => format!("Report saved: {}", p.display()),
                Err(e) => format!("Cannot save the report: {e}"),
            };
        }
    }

    fn status_bar(&mut self, ui: &mut egui::Ui) {
        ui.add_space(3.0);
        ui.horizontal(|ui| {
            // The ticked sets on the right.
            let right = if self.list.is_some() {
                let (n, bytes) = self.checked_total();
                format!("{n} checked \u{b7} {}", engine::human(bytes))
            } else {
                String::new()
            };
            let right_w = if right.is_empty() { 0.0 } else { 170.0 };
            let left_w = (ui.available_width() - right_w).max(100.0);
            ui.allocate_ui_with_layout(
                egui::vec2(left_w, 20.0),
                egui::Layout::left_to_right(egui::Align::Center),
                |ui| {
                    if let Some(what) = self.busy {
                        let sh = &self.shared;
                        let total = sh.total.load(Ordering::Relaxed);
                        let done = sh.done.load(Ordering::Relaxed).min(total);
                        let stage = sh.stage.lock().unwrap().clone();
                        let item = sh.item.lock().unwrap().clone();
                        let frac = if total > 0 { done as f32 / total as f32 } else { 0.0 };
                        let count = if total == 0 {
                            String::new()
                        } else if sh.bytes.load(Ordering::Relaxed) {
                            format!("{} / {}", engine::human(done), engine::human(total))
                        } else if stage == "artwork" {
                            format!("{done} / {total} pictures")
                        } else {
                            format!("{done} / {total} archives")
                        };
                        let stopping = if sh.cancelled() { " (stopping...)" } else { "" };
                        let now = if item.is_empty() { stage } else { item };
                        let text = format!("{what}{stopping}: {now}  {count}");
                        ui.add(egui::ProgressBar::new(frac).text(text).desired_width(left_w - 8.0));
                    } else if let Some(s) = &self.scan {
                        let pending: u64 = s
                            .rows
                            .iter()
                            .filter(|r| pending(r.status()))
                            .map(|r| r.plan_bytes())
                            .sum();
                        ui.add(
                            egui::Label::new(format!(
                                "{}.  To write: {}.  Target {} archives, sources {} archives{}.",
                                engine::summary(s, self.fixstats.as_ref()),
                                engine::human(pending),
                                s.target_zips,
                                s.source_zips,
                                if s.warnings.is_empty() {
                                    String::new()
                                } else {
                                    format!(", {} broken archives skipped", s.warnings.len())
                                }
                            ))
                            .truncate(),
                        );
                    } else {
                        ui.add(egui::Label::new(egui::RichText::new(&self.list_note).color(if self.list_offline { WARN } else { DIM })).truncate());
                    }
                },
            );
            if !right.is_empty() {
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(right);
                });
            }
        });
        if !self.message.is_empty() {
            ui.add(egui::Label::new(egui::RichText::new(&self.message).color(DIM)).truncate())
                .on_hover_text(&self.message);
        }
        ui.add_space(3.0);
    }

    /// The selected set: its files on the left, its pictures on the right.
    fn details(&mut self, ui: &mut egui::Ui) {
        let set = match (self.selected, &self.scan) {
            (Some(Item::Set(i)), Some(s)) => s.rows.get(i).map(|r| r.name.clone()),
            _ => None,
        };
        // Fill the panel so it keeps the size it is given.
        ui.set_min_height(ui.available_height());
        if let Some(set) = set {
            let ctx = ui.ctx().clone();
            let thumbs: Vec<(Kind, Option<Thumb>)> = Kind::ALL
                .into_iter()
                .map(|k| (k, self.thumb(&ctx, &set, k)))
                .collect();
            // Box art is tall, snaps 4:3, logos wide.
            let ratio = |k: &Kind| match k {
                Kind::Boxart => 0.72,
                Kind::Snap => 1.33,
                Kind::Marquee => 1.6,
            };
            let gaps = 2.0 * 10.0 + 16.0;
            let mut h = (ui.available_height() - 24.0).max(60.0);
            let sum: f32 = Kind::ALL.iter().map(ratio).sum();
            let cap = ui.available_width() * 0.6;
            if h * sum + gaps > cap {
                h = ((cap - gaps) / sum).max(40.0);
            }
            let total = h * sum + gaps;
            let mut view = None;
            let mut open = None;
            egui::Panel::right("previews")
                .resizable(false)
                .exact_size(total)
                .show_separator_line(false)
                .frame(egui::Frame::new().inner_margin(egui::Margin::symmetric(6, 4)))
                .show(ui, |ui| {
                    ui.spacing_mut().item_spacing.x = 10.0;
                    ui.horizontal_top(|ui| {
                        for (k, t) in &thumbs {
                            let w = h * ratio(k);
                            ui.vertical(|ui| {
                                ui.set_width(w);
                                ui.label(egui::RichText::new(k.label()).color(DIM).size(12.0));
                                let sense = if t.is_some() { egui::Sense::click() } else { egui::Sense::hover() };
                                let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, h), sense);
                                ui.painter().rect_filled(rect, 4.0, BG2);
                                match t {
                                    Some(t) => {
                                        egui::Image::new(&t.tex)
                                            .paint_at(ui, fit(rect.shrink(2.0), t.tex.resolution_vec2()));
                                        let resp = resp
                                            .on_hover_cursor(egui::CursorIcon::PointingHand)
                                            .on_hover_text("Click to view large; right-click for more");
                                        if resp.clicked() {
                                            view = Some(t.path.clone());
                                        }
                                        resp.context_menu(|ui| {
                                            if ui.button("View large").clicked() {
                                                view = Some(t.path.clone());
                                            }
                                            if ui.button("Open the image file").clicked() {
                                                open = Some(t.path.clone());
                                            }
                                            if ui.button("Open its folder").clicked() {
                                                open = t.path.parent().map(Path::to_path_buf);
                                            }
                                        });
                                    }
                                    None => {
                                        ui.painter().text(
                                            rect.center(),
                                            egui::Align2::CENTER_CENTER,
                                            "no picture",
                                            egui::FontId::proportional(12.0),
                                            DIM,
                                        );
                                    }
                                }
                            });
                        }
                    });
                });
            if let Some(p) = view {
                self.open_viewer(&ctx, &p);
            }
            if let Some(p) = open {
                update::open_path(&p);
            }
        }
        let Some(s) = &self.scan else {
            ui.add_space(6.0);
            ui.weak("The selected set's files and pictures show here after a scan.");
            return;
        };
        // A rating set by clicking a star in the details, applied after the
        // panel is drawn.
        let mut pending_rating: Option<(String, u8)> = None;
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                ui.add_space(4.0);
                match self.selected {
                    None => {
                        ui.weak("Select a set to see its files and pictures. Double-click a set to copy it with its artwork; right-click for more.");
                    }
                    Some(Item::Unknown(i)) => {
                        if let Some(p) = s.unknown.get(i) {
                            match engine::unused_note(s, p) {
                                Some(n) => ui.label(format!("{}: {n}.", p.display())),
                                None => ui.label(format!("{}: no ReBOX set has this name.", p.display())),
                            };
                        }
                    }
                    Some(Item::Set(i)) => {
                        let Some(r) = s.rows.get(i) else { return };
                        let st = r.status();
                        let rating = self.rating_of(r);
                        ui.horizontal_wrapped(|ui| {
                            ui.label(egui::RichText::new(&r.name).strong().size(15.0));
                            ui.label(&r.title);
                            ui.colored_label(status_color(st), st.label());
                        });
                        egui::Grid::new("details").num_columns(2).spacing([12.0, 3.0]).show(ui, |ui| {
                            let row = |ui: &mut egui::Ui, k: &str, v: String| {
                                ui.label(egui::RichText::new(k).color(DIM));
                                ui.add(egui::Label::new(v).wrap());
                                ui.end_row();
                            };
                            if !r.maker.is_empty() || !r.board.is_empty() {
                                row(ui, "Made by", format!("{}  \u{b7}  {}", r.maker, r.board));
                            }
                            if !r.parent.is_empty() {
                                row(ui, "Clone of", r.parent.clone());
                            }
                            if let Some(g) = &r.genre {
                                row(ui, "Genre", g.clone());
                            }
                            ui.label(egui::RichText::new("Rating").color(DIM));
                            ui.horizontal(|ui| {
                                if let Some(h) = stars(ui, rating, 16.0) {
                                    pending_rating = Some((r.name.clone(), h));
                                }
                                let mine = self.cfg.ratings.contains_key(&r.name);
                                let t = if rating == 0 {
                                    "not rated".to_string()
                                } else {
                                    format!("{}  {}", meta::stars_text(rating), meta::band(rating))
                                };
                                ui.label(egui::RichText::new(t).color(DIM)).on_hover_text(if mine {
                                    "Your rating (right click the stars: back to bestgames.ini's)"
                                } else {
                                    "bestgames.ini (progettoSNAPS); click the stars for your own"
                                });
                            });
                            ui.end_row();
                            ui.label(egui::RichText::new("Zip").color(DIM));
                            let zip = r.dest.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
                            ui.label(format!("{zip}  ({} files)", r.files))
                                .on_hover_text(r.dest.display().to_string());
                            ui.end_row();
                            let plan = r.plan_text();
                            if !plan.is_empty() && r.done.is_none() {
                                row(ui, "Plan", plan);
                            }
                            if !r.target_missing.is_empty() && r.done.is_none() && st != Status::Complete {
                                row(
                                    ui,
                                    "Not in target",
                                    format!("({}) {}", r.target_missing.len(), r.target_missing.join("  ")),
                                );
                            }
                        });
                        if let Some(e) = &r.error {
                            ui.colored_label(status_color(Status::Failed), e);
                        }
                        let lack = r.lacking();
                        if !lack.is_empty() {
                            ui.colored_label(
                                status_color(Status::CannotMissing),
                                format!("In no source ({}): {}", lack.len(), lack.join("  ")),
                            );
                        }
                    }
                }
            });
        if let Some((name, stars)) = pending_rating {
            self.set_rating(name, stars);
        }
    }

    /// The systems, drawn like the sets table: a tri-state box, the name
    /// (a click narrows the table), the games and the games in the target.
    fn systems(&mut self, ui: &mut egui::Ui) -> Option<Act> {
        let Some(list) = self.list.clone() else {
            ui.add_space(6.0);
            ui.weak("No ROM list yet.");
            return None;
        };
        let idle = self.busy.is_none();
        let no_clones = self.cfg.no_clones;
        // (index into groups or None for all, new tick state)
        let mut tick: Option<(Option<usize>, bool)> = None;
        let mut pick: Option<Option<String>> = None;
        let mut act = None;
        let all: Vec<usize> = (0..list.games.len()).collect();
        let rows: Vec<(Option<usize>, String, &Vec<usize>)> = std::iter::once((None, "All".to_string(), &all))
            .chain(
                self.groups
                    .iter()
                    .enumerate()
                    .map(|(i, (n, v))| (Some(i), n.clone(), v)),
            )
            .collect();
        // (games, have, ticked, eligible ticked)
        let counts: Vec<(usize, usize, usize, usize)> = rows
            .iter()
            .map(|(_, _, sets)| {
                let mut c = (0, 0, 0, 0);
                for &i in sets.iter() {
                    let g = &list.games[i];
                    let ok = !no_clones || g.parent.is_empty();
                    let on = self.checked.contains(&g.name);
                    if ok {
                        c.0 += 1;
                        c.3 += on as usize;
                    }
                    c.2 += on as usize;
                    c.1 += (ok && self.have.contains(&g.name)) as usize;
                }
                c
            })
            .collect();
        // "All systems" first, then the systems in the chosen order.
        let mut order: Vec<usize> = (1..rows.len()).collect();
        let scol = self.cfg.sys_sort_col.clone();
        order.sort_by(|&a, &b| {
            let by_name = || {
                let k = |i: usize| (rows[i].1 == "Others", rows[i].1.to_lowercase());
                k(a).cmp(&k(b))
            };
            match scol.as_str() {
                "games" => counts[a].0.cmp(&counts[b].0).then_with(by_name),
                "have" => counts[a].1.cmp(&counts[b].1).then_with(by_name),
                _ => by_name(),
            }
        });
        if self.cfg.sys_sort_desc {
            order.reverse();
        }
        order.insert(0, 0);
        let sorted = |c: &str| {
            let cur = if scol.is_empty() { "system" } else { scol.as_str() };
            (cur == c).then_some(self.cfg.sys_sort_desc)
        };
        let mut sort_click: Option<&'static str> = None;
        let mut sys_rect = None;
        ui.style_mut().interaction.selectable_labels = false;
        let mut tb = TableBuilder::new(ui)
            .id_salt("systems")
            .striped(true)
            .sense(egui::Sense::click())
            .auto_shrink([false, false]);
        if std::mem::take(&mut self.sys_scroll) {
            let cur = order
                .iter()
                .position(|&i| rows[i].0.is_some() && self.sys.as_deref() == Some(rows[i].1.as_str()));
            if let Some(r) = cur {
                tb = tb.scroll_to_row(r, Some(egui::Align::Center));
            }
        }
        tb.column(Column::exact(22.0))
            .column(Column::remainder().at_least(60.0).clip(true))
            .column(Column::exact(44.0))
            .column(Column::exact(38.0))
            .header(HEAD_H, |mut h| {
                h.col(|_| {});
                h.col(|ui| {
                    if sort_header(ui, "System", sorted("system"), "Sort by name; again to reverse") {
                        sort_click = Some("system");
                    }
                });
                h.col(|ui| {
                    if sort_header(ui, "Games", sorted("games"), "Sets in the list; click to sort") {
                        sort_click = Some("games");
                    }
                });
                h.col(|ui| {
                    if sort_header(ui, "Have", sorted("have"), "Complete in the target (after a scan); click to sort") {
                        sort_click = Some("have");
                    }
                });
            })
            .body(|body| {
                body.rows(ROW_H, rows.len(), |mut row| {
                    let ix = order[row.index()];
                    let (gi, name, _) = &rows[ix];
                    let (games, have, ticked, eligible) = counts[ix];
                    let current = match gi {
                        None => self.sys.is_none(),
                        Some(_) => self.sys.as_deref() == Some(name.as_str()),
                    };
                    row.set_selected(current);
                    row.col(|ui| {
                        let all_on = games > 0 && eligible == games;
                        let mut on = all_on;
                        let cb = egui::Checkbox::without_text(&mut on).indeterminate(!all_on && ticked > 0);
                        if ui
                            .add_enabled(idle && games > 0, cb)
                            .on_hover_text(format!("Tick / clear all its games ({ticked} ticked)"))
                            .changed()
                        {
                            tick = Some((*gi, !all_on));
                        }
                    });
                    row.col(|ui| {
                        ui.label(name);
                    });
                    row.col(|ui| {
                        ui.label(games.to_string());
                    });
                    row.col(|ui| {
                        ui.label(if self.scan.is_some() { have.to_string() } else { "-".into() });
                    });
                    let resp = row.response();
                    if current && gi.is_some() {
                        sys_rect = Some(resp.rect);
                    }
                    if resp.clicked() {
                        pick = Some(gi.map(|_| name.clone()));
                    }
                    resp.context_menu(|ui| {
                        if ui.add_enabled(idle, egui::Button::new("Check all")).clicked() {
                            tick = Some((*gi, true));
                        }
                        if ui.add_enabled(idle, egui::Button::new("Uncheck all")).clicked() {
                            tick = Some((*gi, false));
                        }
                        if ui.button("Show only this system").clicked() {
                            pick = Some(gi.map(|_| name.clone()));
                        }
                        if let Some(_) = gi {
                            ui.separator();
                            if ui
                                .add_enabled(self.ready(), egui::Button::new("Copy this system"))
                                .on_hover_text("Write its sets and get their artwork")
                                .clicked()
                            {
                                act = Some(Act::CopySystem(name.clone()));
                            }
                        }
                    });
                });
            });
        self.sys_rect = sys_rect;
        if let Some(c) = sort_click {
            let cur = if self.cfg.sys_sort_col.is_empty() { "system" } else { self.cfg.sys_sort_col.as_str() };
            if cur == c {
                self.cfg.sys_sort_desc = !self.cfg.sys_sort_desc;
            } else {
                self.cfg.sys_sort_col = c.to_string();
                self.cfg.sys_sort_desc = false;
            }
            self.checked_dirty = true;
        }
        if let Some(p) = pick {
            act = Some(Act::ShowSystem(p));
        }
        if let Some((gi, on)) = tick {
            match gi {
                None => {
                    if on {
                        for g in &list.games {
                            if !no_clones || g.parent.is_empty() {
                                self.checked.insert(g.name.clone());
                            }
                        }
                    } else {
                        self.checked.clear();
                    }
                    self.checked_dirty = true;
                }
                Some(i) => act = Some(Act::TickSystem(self.groups[i].0.clone(), on)),
            }
        }
        act
    }

    /// The status chips above the table.
    fn filter(&mut self, ui: &mut egui::Ui) {
        let counts = self.scan.as_ref().map(engine::counts).unwrap_or_default();
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = 6.0;
            ui.label(egui::RichText::new("Show").color(DIM));
            for s in Status::ALL {
                let n = counts.get(&s).copied().unwrap_or(0);
                if n == 0 {
                    continue;
                }
                let on = self.shown.contains(&s);
                let t = egui::RichText::new(format!("{} ({n})", s.label())).color(status_color(s));
                if ui.selectable_label(on, t).on_hover_text("Show / hide these sets").clicked() {
                    if on {
                        self.shown.remove(&s);
                    } else {
                        self.shown.insert(s);
                    }
                }
            }
            if self.shown.len() < Status::ALL.len()
                && ui.small_button("all").on_hover_text("Show every status").clicked()
            {
                self.shown = Status::ALL.into_iter().collect();
            }
            // The sets the latest release added: drawn in NEW, this chip shows only them.
            if let (Some(n), Some(s)) = (&self.new_sets, &self.scan) {
                let k = s.rows.iter().filter(|r| n.names.contains(&r.name)).count();
                if k > 0 {
                    let t = egui::RichText::new(format!("new in {} ({k})", n.added_in)).color(NEW);
                    let tip = format!("Only the sets ReBOX {} added (their names in this color)", n.added_in);
                    if ui.selectable_label(self.only_new, t).on_hover_text(tip).clicked() {
                        self.only_new = !self.only_new;
                    }
                }
            }
        });
        // The genre drop-down.
        // (the genres of the list's sets, the most common first)
        let mut gcounts: HashMap<&str, usize> = HashMap::new();
        if let Some(s) = &self.scan {
            for r in &s.rows {
                if let Some(g) = &r.genre {
                    *gcounts.entry(g.as_str()).or_insert(0) += 1;
                }
            }
        }
        let mut glist: Vec<(String, usize)> = gcounts.into_iter().map(|(g, n)| (g.to_string(), n)).collect();
        glist.sort_by(|a, b| b.1.cmp(&a.1).then_with(|| a.0.cmp(&b.0)));
        if glist.is_empty() {
            return;
        }
        ui.horizontal(|ui| {
            {
                ui.label(egui::RichText::new("Genre").color(DIM));
                let text = match self.genres.len() {
                    0 => "All genres".to_string(),
                    1 => self.genres.iter().next().cloned().unwrap_or_default(),
                    n => format!("{n} genres"),
                };
                egui::ComboBox::from_id_salt("genre_pick")
                    .selected_text(text)
                    .width(160.0)
                    .height(420.0)
                    .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside)
                    .show_ui(ui, |ui| {
                        if ui.selectable_label(self.genres.is_empty(), "All genres").clicked() {
                            self.genres.clear();
                        }
                        ui.separator();
                        for (g, n) in &glist {
                            let mut on = self.genres.contains(g);
                            if ui.checkbox(&mut on, format!("{g}  ({n})")).changed() {
                                if on {
                                    self.genres.insert(g.clone());
                                } else {
                                    self.genres.remove(g);
                                }
                            }
                        }
                    });
                ui.add_space(8.0);
            }
        });
    }

    /// Before the first scan: what to do.
    fn empty_state(&self, ui: &mut egui::Ui) {
        ui.vertical_centered(|ui| {
            ui.add_space((ui.available_height() * 0.28).max(10.0));
            if let Some(what) = self.busy {
                ui.spinner();
                ui.label(egui::RichText::new(format!("{what}...")).color(DIM));
                return;
            }
            ui.label(egui::RichText::new("No scan yet").size(18.0).strong());
            ui.add_space(8.0);
            let step = |ui: &mut egui::Ui, done: bool, t: &str| {
                let mark = if done { "\u{2714}" } else { "\u{2022}" };
                let c = if done { status_color(Status::Complete) } else { FG };
                ui.label(egui::RichText::new(format!("{mark}  {t}")).color(c));
            };
            step(ui, !self.cfg.sources.is_empty(), "Add your MAME ROM folders under Sources.");
            step(ui, self.target().is_some(), "Pick the target: data/rebox/roms on the Vita's card.");
            step(ui, false, "Press Scan (F5), then Copy.");
            ui.add_space(8.0);
            ui.label(
                egui::RichText::new("Tick systems or sets to copy only those. Right-click rows for more.")
                    .color(DIM)
                    .size(12.0),
            );
        });
    }

    fn table(&mut self, ui: &mut egui::Ui) -> Option<Act> {
        if self.scan.is_none() {
            self.empty_state(ui);
            return None;
        }
        let items = self.items();
        let Some(s) = &self.scan else { return None };
        let mut sort_click: Option<&'static str> = None;
        let idle = self.busy.is_none();
        let ready = self.ready();
        let have_art = !self.art_kinds().is_empty() && self.target().is_some();
        let mut clicked = None;
        let mut double = None;
        let mut right = None;
        let mut act = None;
        let mut toggles: Vec<(String, bool)> = Vec::new();
        // The header box ticks / clears every set shown.
        let shown_sets: Vec<&str> = items
            .iter()
            .filter_map(|it| match it {
                Item::Set(i) => Some(s.rows[*i].name.as_str()),
                _ => None,
            })
            .collect();
        let all_on = !shown_sets.is_empty() && shown_sets.iter().all(|n| self.checked.contains(*n));
        let mut set_all = None;
        // Keys (taken before the widgets see them; not while typing in a box).
        let typing = ui.ctx().egui_wants_keyboard_input();
        let (space, enter, all) = if typing {
            (false, false, false)
        } else {
            ui.input_mut(|i| {
                (
                    i.consume_key(egui::Modifiers::NONE, egui::Key::Space),
                    i.consume_key(egui::Modifiers::NONE, egui::Key::Enter),
                    i.consume_key(egui::Modifiers::COMMAND, egui::Key::A),
                )
            })
        };
        let mods = ui.input(|i| i.modifiers);
        // The picked sets shown, by name.
        let picked_sets: Vec<String> = items
            .iter()
            .filter(|it| self.picked.contains(*it))
            .filter_map(|it| match it {
                Item::Set(i) => Some(s.rows[*i].name.clone()),
                _ => None,
            })
            .collect();
        let mut sel_rect = None;
        // The cells' text is not selectable: a click anywhere picks the row.
        ui.style_mut().interaction.selectable_labels = false;
        let mut tb = TableBuilder::new(ui)
            .id_salt("sets_g")
            .striped(true)
            .sense(egui::Sense::click())
            .resizable(true)
            .auto_shrink([false, false]);
        if let Some(r) = self.scroll_to.take() {
            tb = tb.scroll_to_row(r, Some(egui::Align::Center));
        }
        tb.column(Column::exact(22.0))
            .column(Column::initial(100.0).at_least(60.0).clip(true))
            .column(Column::remainder().at_least(150.0).clip(true))
            .column(Column::initial(110.0).at_least(40.0).clip(true))
            .column(Column::initial(120.0).at_least(40.0).clip(true))
            .column(Column::initial(110.0).at_least(40.0).clip(true))
            .column(Column::initial(70.0).at_least(40.0).clip(true))
            .column(Column::initial(40.0).at_least(30.0))
            .column(Column::initial(50.0).at_least(40.0))
            .column(Column::initial(56.0).at_least(50.0))
            .column(Column::initial(170.0).at_least(80.0).clip(true))
            .header(HEAD_H, |mut h| {
                h.col(|ui| {
                    let mut on = all_on;
                    if ui
                        .add_enabled(idle && !shown_sets.is_empty(), egui::Checkbox::without_text(&mut on))
                        .on_hover_text("Tick / clear every set shown")
                        .changed()
                    {
                        set_all = Some(on);
                    }
                });
                for (c, t) in SET_COLS {
                    h.col(|ui| {
                        let sorted = (self.cfg.sort_col == c).then_some(self.cfg.sort_desc);
                        if sort_header(ui, t, sorted, "Sort by this column; again to reverse") {
                            sort_click = Some(c);
                        }
                    });
                }
            })
            .body(|body| {
                body.rows(ROW_H, items.len(), |mut row| {
                    let it = items[row.index()];
                    row.set_selected(self.picked.contains(&it));
                    match it {
                        Item::Set(i) => {
                            let r = &s.rows[i];
                            let st = r.status();
                            row.col(|ui| {
                                let mut on = self.checked.contains(&r.name);
                                if ui.add_enabled(idle, egui::Checkbox::without_text(&mut on)).changed() {
                                    toggles.push((r.name.clone(), on));
                                }
                            });
                            let new = self.is_new(&r.name);
                            row.col(|ui| {
                                if new {
                                    ui.colored_label(NEW, &r.name);
                                } else {
                                    ui.label(&r.name);
                                }
                            });
                            row.col(|ui| {
                                if new {
                                    ui.colored_label(NEW, &r.title);
                                } else {
                                    ui.label(&r.title);
                                }
                            });
                            row.col(|ui| {
                                ui.label(&r.maker);
                            });
                            row.col(|ui| {
                                ui.label(&r.board);
                            });
                            row.col(|ui| {
                                if let Some(g) = &r.genre {
                                    ui.label(g);
                                }
                            });
                            row.col(|ui| {
                                ui.label(&r.parent);
                            });
                            row.col(|ui| {
                                ui.label(r.files.to_string());
                            });
                            row.col(|ui| {
                                let h = self.rating_of(r);
                                if h > 0 {
                                    ui.label(meta::stars_text(h)).on_hover_text(meta::band(h));
                                }
                            });
                            row.col(|ui| {
                                art_marks_cell(ui, self.art_mark(&r.name));
                            });
                            row.col(|ui| {
                                ui.colored_label(status_color(st), st.label());
                            });
                        }
                        Item::Unknown(i) => {
                            let p = &s.unknown[i];
                            row.col(|_| {});
                            row.col(|ui| {
                                ui.label(engine::stem_lower(p));
                            });
                            row.col(|ui| {
                                ui.weak(p.display().to_string());
                            });
                            row.col(|_| {});
                            row.col(|_| {});
                            row.col(|_| {});
                            row.col(|_| {});
                            row.col(|_| {});
                            row.col(|_| {});
                            row.col(|_| {});
                            row.col(|ui| {
                                ui.colored_label(status_color(Status::Unknown), Status::Unknown.label());
                            });
                        }
                    }
                    let resp = row.response();
                    if Some(it) == self.selected {
                        sel_rect = Some(resp.rect);
                    }
                    if resp.clicked() {
                        clicked = Some(it);
                    }
                    if resp.double_clicked() {
                        double = Some(it);
                    }
                    if resp.secondary_clicked() {
                        right = Some(it);
                    }
                    resp.context_menu(|ui| {
                        // The picked rows when this one is among them, else this one.
                        let names: Vec<String> = match it {
                            Item::Set(_) if self.picked.contains(&it) && picked_sets.len() > 1 => picked_sets.clone(),
                            Item::Set(i) => vec![s.rows[i].name.clone()],
                            Item::Unknown(_) => Vec::new(),
                        };
                        let many = names.len() > 1;
                        if let Item::Set(i) = it {
                            let r = &s.rows[i];
                            let what = if many { format!("{} sets", names.len()) } else { "this set".into() };
                            if ui
                                .add_enabled(ready, egui::Button::new(format!("Copy {what} (ROM + art)")))
                                .on_hover_text("Write it if needed and get its missing artwork (double-click)")
                                .clicked()
                            {
                                act = Some(Act::CopySets(names.clone()));
                            }
                            if ui
                                .add_enabled(idle && have_art, egui::Button::new("Get artwork only"))
                                .on_disabled_hover_text("Turn Artwork on and pick the target first")
                                .clicked()
                            {
                                act = Some(Act::ArtOnly(names.clone()));
                            }
                            ui.separator();
                            let all_ticked = names.iter().all(|n| self.checked.contains(n));
                            let label = match (many, all_ticked) {
                                (true, false) => "Check selected",
                                (true, true) => "Uncheck selected",
                                (false, false) => "Check",
                                (false, true) => "Uncheck",
                            };
                            if ui.add_enabled(idle, egui::Button::new(label)).on_hover_text("Space").clicked() {
                                act = Some(Act::Tick(names.clone(), !all_ticked));
                            }
                            if !r.tab.is_empty()
                                && ui
                                    .add_enabled(idle, egui::Button::new(format!("Check all in {}", r.tab)))
                                    .clicked()
                            {
                                act = Some(Act::TickSystem(r.tab.clone(), true));
                            }
                            ui.separator();
                        }
                        if ui.button("Open target folder").clicked() {
                            act = Some(Act::OpenTarget);
                        }
                        let name = match it {
                            Item::Set(i) => s.rows[i].name.clone(),
                            Item::Unknown(i) => engine::stem_lower(&s.unknown[i]),
                        };
                        if ui.button("Copy set name").clicked() {
                            act = Some(Act::CopyText(name));
                        }
                    });
                });
            });
        self.sel_rect = sel_rect;
        if let Some(c) = sort_click {
            if self.cfg.sort_col == c {
                self.cfg.sort_desc = !self.cfg.sort_desc;
            } else {
                self.cfg.sort_col = c.to_string();
                self.cfg.sort_desc = false;
            }
            self.checked_dirty = true;
        }
        let names: Vec<String> = shown_sets.iter().map(|n| n.to_string()).collect();
        // A right click on a row outside the picked ones picks it alone.
        if let Some(it) = right {
            if !self.picked.contains(&it) {
                self.picked = HashSet::from([it]);
                self.selected = Some(it);
            }
        }
        if let Some(it) = clicked {
            if mods.shift {
                // A range from the last clicked row (added with Ctrl).
                let a = self.selected.and_then(|a| items.iter().position(|x| *x == a));
                let b = items.iter().position(|x| *x == it);
                if let (Some(a), Some(b)) = (a, b) {
                    if !mods.command {
                        self.picked.clear();
                    }
                    self.picked.extend(items[a.min(b)..=a.max(b)].iter().copied());
                } else {
                    self.picked = HashSet::from([it]);
                    self.selected = Some(it);
                }
            } else if mods.command {
                if !self.picked.remove(&it) {
                    self.picked.insert(it);
                }
                self.selected = Some(it);
            } else {
                self.picked = HashSet::from([it]);
                self.selected = Some(it);
            }
        }
        if all {
            self.picked = items.iter().copied().collect();
        }
        if space && idle && !picked_sets.is_empty() {
            // Ticks them all, or clears them when all are ticked already.
            let on = !picked_sets.iter().all(|n| self.checked.contains(n));
            act = Some(Act::Tick(picked_sets.clone(), on));
        }
        if enter && ready && !picked_sets.is_empty() {
            act = Some(Act::CopySets(picked_sets.clone()));
        }
        if !toggles.is_empty() || set_all.is_some() {
            self.checked_dirty = true;
        }
        for (n, on) in toggles {
            if on {
                self.checked.insert(n);
            } else {
                self.checked.remove(&n);
            }
        }
        if let Some(on) = set_all {
            for n in names {
                if on {
                    self.checked.insert(n);
                } else {
                    self.checked.remove(&n);
                }
            }
        }
        // Double-click: write that set if needed and get its artwork.
        if let Some(Item::Set(i)) = double {
            if let Some(n) = self.scan.as_ref().map(|s| s.rows[i].name.clone()) {
                act = Some(Act::CopySets(vec![n]));
            }
        }
        act
    }

    fn run_act(&mut self, ctx: &egui::Context, a: Act) {
        match a {
            Act::CopySets(v) => self.copy_sets(ctx, v),
            Act::ArtOnly(v) => self.do_art(ctx, v),
            Act::Tick(v, on) => {
                for n in v {
                    if on {
                        self.checked.insert(n);
                    } else {
                        self.checked.remove(&n);
                    }
                }
                self.checked_dirty = true;
            }
            Act::TickSystem(sys, on) => {
                let sets = if on {
                    self.system_sets(&sys)
                } else {
                    // Clearing clears clones too.
                    let Some(list) = &self.list else { return };
                    self.groups
                        .iter()
                        .filter(|(n, _)| *n == sys)
                        .flat_map(|(_, v)| v.iter())
                        .map(|&i| list.games[i].name.clone())
                        .collect()
                };
                for n in sets {
                    if on {
                        self.checked.insert(n);
                    } else {
                        self.checked.remove(&n);
                    }
                }
                self.checked_dirty = true;
            }
            Act::ShowSystem(s) => self.sys = s,
            Act::CopySystem(sys) => {
                let sets = self.system_sets(&sys);
                self.copy_sets(ctx, sets);
            }
            Act::OpenTarget => {
                if let Some(t) = self.target() {
                    update::open_path(&t);
                }
            }
            Act::CopyText(t) => ctx.copy_text(t),
        }
    }

    /// The screenshot test hook, run once per frame.
    fn shot_step(&mut self, ctx: &egui::Context) {
        let Some(shot) = &self.shot else { return };
        ctx.request_repaint_after(Duration::from_millis(30));
        if shot.started.elapsed() > Duration::from_secs(120) {
            eprintln!("screenshot: timed out");
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        // The picture arrived: save it and close.
        let img = shot.image.lock().unwrap().take();
        if let Some(img) = img {
            let path = shot.path.clone();
            let raw: Vec<u8> = img.pixels().iter().flat_map(|c| c.to_array()).collect();
            let r = image::RgbaImage::from_raw(img.resolution()[0] as u32, img.resolution()[1] as u32, raw)
                .ok_or_else(|| "bad image".to_string())
                .and_then(|b| b.save(&path).map_err(|e| e.to_string()));
            if let Err(e) = r {
                eprintln!("screenshot: {}: {e}", path.display());
            }
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        if shot.requested {
            return;
        }
        let ready = self.list.is_some()
            && self.busy.is_none()
            && (!shot.scanned || self.scan.is_some());
        if !ready {
            return;
        }
        // (RBX_ROMCOPY_SHOT_NOCLONES=1: tick No clones after the scan, as in the Settings)
        if self.scan.is_some() && !self.cfg.no_clones && std::env::var_os("RBX_ROMCOPY_SHOT_NOCLONES").is_some() {
            self.cfg.no_clones = true;
            return;
        }
        // (RBX_ROMCOPY_SHOT_NEW=1: wait for the new sets, then show only them)
        if std::env::var_os("RBX_ROMCOPY_SHOT_NEW").is_some() && (self.new_rx.is_some() || self.scan.is_none()) {
            return;
        }
        let frame = self.frame;
        let view = shot.view.clone();
        match shot.ready_frame {
            None => {
                self.shot.as_mut().unwrap().ready_frame = Some(frame);
                self.shot_setup(ctx, &view);
            }
            Some(f) => {
                // Wait until the scrolled rows stand still (rows move while
                // a table scrolls to the selection).
                let rect = if view == "menu" { self.sel_rect } else { self.sys_rect };
                let sh = self.shot.as_mut().unwrap();
                if rect.is_some() && rect == sh.last_rect {
                    sh.still += 1;
                } else {
                    sh.still = 0;
                }
                sh.last_rect = rect;
                let settled = sh.still >= 5 || (self.sys.is_none() && view != "menu");
                if sh.shoot_at.is_none() && frame >= f + 10 && (settled || frame >= f + 300) {
                    if view == "menu" || view == "sysmenu" {
                        // The right click, then time for the menu to open.
                        if let Some(r) = rect {
                            sh.inject = Some((r.left_center() + egui::vec2(70.0, 0.0), 0));
                        }
                        sh.shoot_at = Some(frame + 30);
                    } else {
                        sh.shoot_at = Some(frame + 5);
                    }
                }
                if sh.shoot_at.is_some_and(|t| frame >= t) {
                    sh.requested = true;
                    let slot = sh.image.clone();
                    let c = ctx.clone();
                    ctx.request_screenshot(move |img| {
                        *slot.lock().unwrap() = Some(img);
                        c.request_repaint();
                    });
                }
            }
        }
    }

    /// Sets up the screenshot's view once the state is ready.
    fn shot_setup(&mut self, ctx: &egui::Context, view: &str) {
        if self.scan.is_some() {
            let items = self.items();
            let want = std::env::var("RBX_ROMCOPY_SHOT_SELECT").ok();
            let list = self.list.clone();
            let mut pick = None;
            for (row, it) in items.iter().enumerate().take(400) {
                let Item::Set(i) = *it else { continue };
                let name = self.scan.as_ref().unwrap().rows[i].name.clone();
                let hit = match &want {
                    Some(w) => *w == name,
                    None => {
                        let ctx = ctx.clone();
                        list.is_some() && Kind::ALL.iter().any(|k| self.thumb(&ctx, &name, *k).is_some())
                    }
                };
                if hit {
                    pick = Some((row, *it, name));
                    break;
                }
            }
            if let Some((row, it, name)) = pick {
                self.selected = Some(it);
                self.picked = HashSet::from([it]);
                self.scroll_to = Some(row);
                if view == "viewer" {
                    let path = Kind::ALL
                        .iter()
                        .find_map(|k| self.thumb(ctx, &name, *k))
                        .map(|t| t.path);
                    if let Some(p) = path {
                        self.open_viewer(ctx, &p);
                    }
                }
            }
        }
        self.sys_scroll = self.sys.is_some();
        match view {
            "settings" => self.settings = true,
            "about" => self.about = true,
            "update" => self.update_ask = self.newer.is_some(),
            _ => {}
        }
    }
}

impl eframe::App for App {
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw: &mut egui::RawInput) {
        // The screenshot hook's right click: move, press, release over frames.
        let Some(shot) = self.shot.as_mut() else { return };
        let Some((pos, step)) = shot.inject else { return };
        let ev = match step {
            0 => egui::Event::PointerMoved(pos),
            1 | 2 => egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Secondary,
                pressed: step == 1,
                modifiers: egui::Modifiers::NONE,
            },
            _ => {
                shot.inject = None;
                return;
            }
        };
        raw.events.push(ev);
        shot.inject = Some((pos, step + 1));
    }

    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.frame += 1;
        let ctx = ui.ctx().clone();
        self.poll(&ctx);
        self.rescan_if_stale(&ctx);
        // (a collection opened: scan once the ROM list is there and nothing runs; no folders: nothing)
        if self.scan_on_list && self.list.is_some() && self.busy.is_none() {
            self.scan_on_list = false;
            self.do_scan(&ctx);
        }
        if let Some(t) = self.close_at {
            if Instant::now() >= t {
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            ctx.request_repaint_after(Duration::from_millis(200));
        }
        if self.busy.is_some() {
            ctx.request_repaint_after(Duration::from_millis(100));
        }
        // Keys for the whole window (not while typing or in a box).
        let modal = self.about || self.settings || self.update_ask || self.viewer.is_some();
        if !modal && !ctx.egui_wants_keyboard_input() {
            let (f5, esc) = ctx.input_mut(|i| {
                (
                    i.consume_key(egui::Modifiers::NONE, egui::Key::F5),
                    i.consume_key(egui::Modifiers::NONE, egui::Key::Escape),
                )
            });
            if f5 && self.ready() {
                self.do_scan(&ctx);
            }
            if esc && self.busy.is_some() {
                self.shared.cancel.store(true, Ordering::Relaxed);
            }
        }
        egui::Panel::top("titlebar")
            .frame(
                egui::Frame::new()
                    .fill(TITLE_BG)
                    .inner_margin(egui::Margin::symmetric(12, 6))
                    .stroke(egui::Stroke::new(1.0, LINE)),
            )
            .show(ui, |ui| self.titlebar(ui));
        if self.newer.is_some() || (self.list.is_none() && self.busy.is_none()) {
            egui::Panel::top("notice")
                .frame(
                    egui::Frame::new()
                        .fill(BG3)
                        .inner_margin(egui::Margin::symmetric(12, 5)),
                )
                .show(ui, |ui| self.notice(ui));
        }
        egui::Panel::top("top")
            .frame(egui::Frame::new().fill(BG).inner_margin(egui::Margin::symmetric(12, 4)))
            .show(ui, |ui| {
                self.folders(ui);
                ui.add_space(2.0);
                self.actions(ui);
            });
        egui::Panel::bottom("status")
            .frame(egui::Frame::new().fill(TITLE_BG).inner_margin(egui::Margin::symmetric(12, 2)))
            .show(ui, |ui| self.status_bar(ui));
        egui::Panel::bottom("details")
            .resizable(true)
            .default_size(220.0)
            .min_size(120.0)
            .frame(egui::Frame::new().fill(BG).inner_margin(egui::Margin::symmetric(12, 6)))
            .show(ui, |ui| self.details(ui));
        let mut acts = Vec::new();
        egui::Panel::left("systems")
            .resizable(true)
            .default_size(240.0)
            .min_size(180.0)
            .max_size(420.0)
            .frame(egui::Frame::new().fill(BG).inner_margin(egui::Margin { left: 12, right: 6, top: 6, bottom: 4 }))
            .show(ui, |ui| acts.extend(self.systems(ui)));
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(BG).inner_margin(egui::Margin { left: 6, right: 12, top: 6, bottom: 4 }))
            .show(ui, |ui| {
                if self.scan.is_some() {
                    self.filter(ui);
                    ui.add_space(2.0);
                }
                acts.extend(self.table(ui));
            });
        for a in acts {
            self.run_act(&ctx, a);
        }
        if self.about {
            self.about_box(&ctx);
        }
        if self.settings {
            self.settings_box(&ctx);
        }
        if self.update_ask {
            self.update_box(&ctx);
        }
        if self.viewer.is_some() {
            self.viewer_box(&ctx);
        }
        if self.checked_dirty || self.ratings_dirty {
            self.save_config();
        }
        self.shot_step(&ctx);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        // Stop the worker and wait: it removes the zip it was writing.
        self.shared.cancel.store(true, Ordering::Relaxed);
        // (The ROM list download is not waited for; it writes nothing half.)
        if let Some(h) = self.worker.take() {
            if self.busy != Some("Loading the ROM list") {
                let _ = h.join();
            }
        }
        self.save_config();
    }
}

/// The window icon: the round ReBOX bubble (assets/make_icon.py), 64x64 RGBA.
fn icon() -> egui::IconData {
    egui::IconData {
        rgba: include_bytes!("../assets/icon64.rgba").to_vec(),
        width: 64,
        height: 64,
    }
}

pub fn run() -> Result<(), String> {
    let opts = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(format!("ReBOX ROM Copy {}", env!("CARGO_PKG_VERSION")))
            .with_inner_size([1180.0, 780.0])
            .with_min_inner_size([820.0, 540.0])
            .with_icon(icon()),
        ..Default::default()
    };
    eframe::run_native(
        "rebox-romcopy",
        opts,
        Box::new(|cc| Ok(Box::new(App::new(cc)))),
    )
    .map_err(|e| e.to_string())
}
