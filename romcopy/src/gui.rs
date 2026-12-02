// This file is part of ReBOX. GPL-3.0-or-later.
//
// The window (eframe/egui): folders and options, Scan / Fix / Stop, a
// clrmamepro-like table of the sets with a status filter and a search box, the
// missing files of the selected set, and the progress of the background work.

use crate::config::{self, Config};
use crate::engine::{self, FixStats, Options, Progress, Scan, Status};
use crate::romlist::{self, Loaded, RomList};
use eframe::egui;
use egui_extras::{Column, TableBuilder};
use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::time::Duration;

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
    Fix(Result<(Scan, FixStats), String>, Options),
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
enum Item {
    Set(usize),
    Unknown(usize),
}

struct App {
    cfg: Config,
    target_text: String,
    list: Option<Arc<RomList>>,
    list_note: String,
    list_offline: bool,
    newer: Option<(String, String)>,
    shared: Arc<Shared>,
    rx: Option<mpsc::Receiver<Job>>,
    worker: Option<std::thread::JoinHandle<()>>,
    busy: Option<&'static str>,
    scan: Option<Scan>,
    scan_opts: Option<Options>,
    fixstats: Option<FixStats>,
    shown: HashSet<Status>,
    search: String,
    selected: Option<Item>,
    /// The rows picked in the table (click, Ctrl+click, Shift+click, Ctrl+A):
    /// Space ticks / clears them, Enter writes them.
    picked: HashSet<Item>,
    /// Sets ticked in the table: "Copy checked" writes only these.
    checked: HashSet<String>,
    message: String,
    /// Test hook (REBOX_ROMCOPY_AUTOTEST=<report file>): Fix once the list is
    /// in, save the report there, close.
    autotest: Option<PathBuf>,
    close_at: Option<std::time::Instant>,
    /// The About box is open.
    about: bool,
    /// The bubble icon for the title bar and the About box.
    logo: Option<egui::TextureHandle>,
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
        s.spacing.item_spacing = egui::vec2(8.0, 5.0);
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

/// A set the Fix would write (so it can be ticked or double-clicked).
fn pending(s: Status) -> bool {
    matches!(s, Status::WillCopy | Status::WillBuild | Status::WillBuildPartial)
}

fn status_color(s: Status) -> egui::Color32 {
    match s {
        Status::Complete | Status::Copied | Status::Built => {
            egui::Color32::from_rgb(0x3c, 0xb3, 0x71)
        }
        Status::WillCopy | Status::WillBuild => egui::Color32::from_rgb(0x4a, 0x90, 0xe2),
        Status::WillBuildPartial | Status::BuiltPartial | Status::CannotIncomplete => {
            egui::Color32::from_rgb(0xe0, 0x9a, 0x20)
        }
        Status::CannotMissing | Status::Failed => egui::Color32::from_rgb(0xe0, 0x4a, 0x4a),
        Status::Unknown => egui::Color32::GRAY,
    }
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let cfg = config::load();
        let target_text = cfg
            .target
            .as_ref()
            .map(|p| p.display().to_string())
            .unwrap_or_default();
        let mut app = App {
            cfg,
            target_text,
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
            fixstats: None,
            shown: Status::ALL.into_iter().collect(),
            search: String::new(),
            selected: None,
            picked: HashSet::new(),
            checked: HashSet::new(),
            message: String::new(),
            autotest: std::env::var_os("REBOX_ROMCOPY_AUTOTEST").map(PathBuf::from),
            close_at: None,
            about: false,
            logo: None,
        };
        theme(&cc.egui_ctx);
        let ic = icon();
        app.logo = Some(cc.egui_ctx.load_texture(
            "logo",
            egui::ColorImage::from_rgba_unmultiplied([64, 64], &ic.rgba),
            egui::TextureOptions::LINEAR,
        ));
        let ctx = cc.egui_ctx.clone();
        app.start("Loading the ROM list", ctx, |_, tx| {
            let _ = tx.send(Job::List(romlist::load(None, false)));
        });
        app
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
            remove_unknown: self.cfg.remove_unknown,
            jobs: 4,
        })
    }

    fn save_config(&mut self) {
        let t = self.target_text.trim();
        self.cfg.target = if t.is_empty() {
            None
        } else {
            Some(PathBuf::from(t))
        };
        config::save(&self.cfg);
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

    /// Writes every pending set, or (`only`) just the named ones.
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
        });
        let prev = if fresh { self.scan.take() } else { None };
        self.selected = None;
        self.picked.clear();
        self.message.clear();
        self.start("Writing", ctx.clone(), move |sh, tx| {
            let scan = match prev {
                Some(s) => Ok(s),
                None => engine::scan(&list, &o, &*sh),
            };
            let r = scan.map(|mut s| {
                let f = engine::fix(&mut s, &o, &*sh, only.as_ref());
                (s, f)
            });
            let _ = tx.send(Job::Fix(r, o));
        });
    }

    fn poll(&mut self, ctx: &egui::Context) {
        let Some(rx) = &self.rx else { return };
        let Ok(job) = rx.try_recv() else { return };
        let auto = self.autotest.clone();
        if let Some(path) = &auto {
            match &job {
                Job::List(_) => {}
                Job::Fix(Ok((s, f)), o) => {
                    let _ = std::fs::write(path, engine::report(s, Some(f), o));
                    self.close_at = Some(std::time::Instant::now() + Duration::from_secs(6));
                }
                _ => self.close_at = Some(std::time::Instant::now() + Duration::from_secs(6)),
            }
        }
        self.rx = None;
        self.busy = None;
        match job {
            Job::List(Ok(l)) => {
                self.list_note = format!("ROM list: {}, {} sets", l.note, l.list.games.len());
                self.list_offline = l.offline;
                self.newer = l.newer;
                self.list = Some(Arc::new(l.list));
                if auto.is_some() {
                    // (REBOX_ROMCOPY_AUTOTEST_ONLY=a,b: the "Copy checked" path)
                    let only = std::env::var("REBOX_ROMCOPY_AUTOTEST_ONLY")
                        .ok()
                        .map(|v| v.split(',').map(|n| n.trim().to_string()).collect());
                    self.do_fix(ctx, only);
                }
            }
            Job::List(Err(e)) => {
                self.list_note = format!("No ROM list: {e}");
                self.list_offline = true;
            }
            Job::Scan(Ok(s), o) => {
                self.message = format!("Scan took {:.1} s.", s.secs);
                self.keep_checked(&s);
                self.scan = Some(s);
                self.scan_opts = Some(o);
            }
            Job::Scan(Err(e), _) => self.message = format!("Scan: {e}"),
            Job::Fix(Ok((s, f)), o) => {
                self.message = if f.stopped {
                    "Stopped; the zip being written was removed.".into()
                } else {
                    format!("Done in {:.1} s.", f.secs)
                };
                self.keep_checked(&s);
                self.scan = Some(s);
                self.scan_opts = Some(o);
                self.fixstats = Some(f);
            }
            Job::Fix(Err(e), _) => self.message = format!("Fix: {e}"),
        }
    }

    /// Drops the ticks of the sets that have nothing left to write.
    fn keep_checked(&mut self, s: &Scan) {
        let live: HashSet<&str> = s
            .rows
            .iter()
            .filter(|r| pending(r.status()))
            .map(|r| r.name.as_str())
            .collect();
        self.checked.retain(|n| live.contains(n.as_str()));
    }

    fn items(&self) -> Vec<Item> {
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
                    && (hit(&r.name, &r.title) || hit(&r.maker, &r.board))
            })
            .map(|(i, _)| Item::Set(i))
            .collect();
        if self.shown.contains(&Status::Unknown) {
            for (i, p) in s.unknown.iter().enumerate() {
                if hit(&p.display().to_string(), "") {
                    v.push(Item::Unknown(i));
                }
            }
        }
        v
    }

    fn top(&mut self, ui: &mut egui::Ui) {
        let idle = self.busy.is_none();
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            let c = if self.list_offline {
                egui::Color32::from_rgb(0xe0, 0x9a, 0x20)
            } else {
                ui.visuals().text_color()
            };
            ui.colored_label(c, &self.list_note);
            if self.list.is_none()
                && idle
                && ui
                    .button("Open list file...")
                    .on_hover_text("A rebox_romlist.json downloaded from a ReBOX release (works offline)")
                    .clicked()
            {
                if let Some(p) = rfd::FileDialog::new()
                    .set_title("rebox_romlist.json")
                    .add_filter("ROM list", &["json"])
                    .pick_file()
                {
                    let ctx = ui.ctx().clone();
                    self.start("Loading the ROM list", ctx, move |_, tx| {
                        let _ = tx.send(Job::List(romlist::load(Some(&p), false)));
                    });
                }
            }
            if self.list.is_none() && self.busy.is_none() && ui.button("Retry").clicked() {
                {
                    let ctx = ui.ctx().clone();
                    self.start("Loading the ROM list", ctx, |_, tx| {
                        let _ = tx.send(Job::List(romlist::load(None, false)));
                    });
                }
            }
        });
        if let Some((tag, url)) = &self.newer {
            ui.horizontal(|ui| {
                ui.label(format!("A newer rebox-romcopy is out ({tag}):"));
                ui.hyperlink_to("download page", url);
            });
        }
        ui.separator();

        let mut changed = false;
        egui::Grid::new("folders").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
            ui.label("Source folders")
                .on_hover_text("MAME ROM folders (non-merged, split or merged); subfolders are searched.");
            ui.vertical(|ui| {
                let mut remove = None;
                for (i, s) in self.cfg.sources.iter().enumerate() {
                    ui.horizontal(|ui| {
                        if ui.add_enabled(idle, egui::Button::new("x").small()).on_hover_text("Remove this folder").clicked() {
                            remove = Some(i);
                        }
                        ui.label(s.display().to_string());
                    });
                }
                if let Some(i) = remove {
                    self.cfg.sources.remove(i);
                    changed = true;
                }
                if ui.add_enabled(idle, egui::Button::new("Add folder...")).clicked() {
                    if let Some(p) = rfd::FileDialog::new().set_title("A MAME ROM folder").pick_folder() {
                        if !self.cfg.sources.contains(&p) {
                            self.cfg.sources.push(p);
                            changed = true;
                        }
                    }
                }
            });
            ui.end_row();
            ui.label("Target folder")
                .on_hover_text("The ReBOX roms folder: data/rebox/roms on the Vita's card (VitaShell USB or a card reader).");
            ui.horizontal(|ui| {
                let w = (ui.available_width() - 90.0).max(200.0);
                let r = ui.add_enabled(idle, egui::TextEdit::singleline(&mut self.target_text).desired_width(w));
                if r.lost_focus() {
                    changed = true;
                }
                if ui.add_enabled(idle, egui::Button::new("Browse...")).clicked() {
                    let mut d = rfd::FileDialog::new().set_title("The ReBOX roms folder");
                    if !self.target_text.is_empty() {
                        d = d.set_directory(self.target_text.trim());
                    }
                    if let Some(p) = d.pick_folder() {
                        self.target_text = p.display().to_string();
                        changed = true;
                    }
                }
            });
            ui.end_row();
        });
        ui.horizontal(|ui| {
            ui.add_enabled_ui(idle, |ui| {
                changed |= ui
                    .checkbox(&mut self.cfg.no_clones, "No clones")
                    .on_hover_text("Parent sets only")
                    .changed();
                changed |= ui
                    .checkbox(&mut self.cfg.partial, "Partial")
                    .on_hover_text("Also write sets that stay incomplete, when they gain files")
                    .changed();
                changed |= ui
                    .checkbox(&mut self.cfg.verify, "Verify")
                    .on_hover_text("Unpack every written zip and check the CRCs")
                    .changed();
                changed |= ui
                    .checkbox(&mut self.cfg.remove_unknown, "Remove unknown")
                    .on_hover_text("Delete the target's zips that are no ReBOX set (on Fix)")
                    .changed();
            });
        });
        if changed {
            self.save_config();
        }
        ui.horizontal(|ui| {
            let ready = idle && self.list.is_some() && self.options().is_some();
            if ui
                .add_enabled(
                    ready,
                    egui::Button::new("Scan").min_size([80.0, 24.0].into()),
                )
                .clicked()
            {
                self.do_scan(ui.ctx());
            }
            let fix = egui::Button::new("Fix (copy / build)").min_size([120.0, 24.0].into());
            if ui
                .add_enabled(ready, fix)
                .on_hover_text(
                    "Copy or build every set that can be completed (scans first if needed)",
                )
                .clicked()
            {
                self.do_fix(ui.ctx(), None);
            }
            let n = self.checked.len();
            if ui
                .add_enabled(
                    ready && n > 0,
                    egui::Button::new(format!("Copy checked ({n})")).min_size([120.0, 24.0].into()),
                )
                .on_hover_text("Copy or build only the ticked sets (double-click a set for just that one)")
                .clicked()
            {
                let only = self.checked.clone();
                self.do_fix(ui.ctx(), Some(only));
            }
            if ui
                .add_enabled(
                    self.busy.is_some() && self.list.is_some(),
                    egui::Button::new("Stop").min_size([60.0, 24.0].into()),
                )
                .clicked()
            {
                self.shared.cancel.store(true, Ordering::Relaxed);
            }
            if ui
                .add_enabled(
                    idle && self.scan.is_some(),
                    egui::Button::new("Save report..."),
                )
                .clicked()
            {
                self.save_report();
            }
            if !self.message.is_empty() {
                ui.label(&self.message);
            }
        });
        ui.add_space(4.0);
    }

    fn titlebar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if let Some(t) = &self.logo {
                ui.add(egui::Image::new(t).fit_to_exact_size(egui::vec2(20.0, 20.0)));
            }
            let mut job = egui::text::LayoutJob::default();
            let f = egui::FontId::proportional(15.0);
            let fmt = |c| egui::TextFormat {
                font_id: f.clone(),
                color: c,
                ..Default::default()
            };
            job.append("Re", 0.0, fmt(FG));
            job.append("BOX", 0.0, fmt(GOLD));
            job.append(" ROM Copy", 0.0, fmt(FG));
            ui.add(egui::Label::new(job).selectable(false));
            ui.label(egui::RichText::new(env!("CARGO_PKG_VERSION")).color(DIM).size(12.0));
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add(egui::Button::new("About").frame(false))
                    .on_hover_text("About this tool")
                    .clicked()
                {
                    self.about = true;
                }
            });
        });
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
                                "Version {}  ·  copies the ROM sets ReBOX runs",
                                env!("CARGO_PKG_VERSION")
                            ))
                            .color(DIM)
                            .size(12.0),
                        );
                    });
                });
                let section = |ui: &mut egui::Ui, t: &str| {
                    ui.add_space(10.0);
                    ui.label(egui::RichText::new(t).strong().size(14.0));
                    ui.add_space(2.0);
                };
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
                section(ui, "License");
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 0.0;
                    ui.label("This tool is part of ReBOX, under the ");
                    ui.hyperlink_to("GPL-3.0", "https://github.com/Reyanon/ReBOX/blob/main/LICENSE");
                    ui.label(". No ROMs are included or downloaded.");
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

    fn save_report(&mut self) {
        let (Some(s), Some(o)) = (&self.scan, &self.scan_opts) else {
            return;
        };
        if let Some(p) = rfd::FileDialog::new()
            .set_file_name("rebox_romcopy_report.txt")
            .add_filter("Text", &["txt"])
            .save_file()
        {
            self.message = match std::fs::write(&p, engine::report(s, self.fixstats.as_ref(), o)) {
                Ok(()) => format!("Report saved: {}", p.display()),
                Err(e) => format!("Cannot save the report: {e}"),
            };
        }
    }

    fn bottom(&mut self, ui: &mut egui::Ui) {
        ui.add_space(3.0);
        if let Some(what) = self.busy {
            let sh = &self.shared;
            let total = sh.total.load(Ordering::Relaxed);
            let done = sh.done.load(Ordering::Relaxed).min(total);
            let stage = sh.stage.lock().unwrap().clone();
            let item = sh.item.lock().unwrap().clone();
            let frac = if total > 0 {
                done as f32 / total as f32
            } else {
                0.0
            };
            let count = if sh.bytes.load(Ordering::Relaxed) {
                format!("{} / {}", engine::human(done), engine::human(total))
            } else {
                format!("{done} / {total} zips")
            };
            let stopping = if sh.cancelled() { " (stopping...)" } else { "" };
            let now = if item.is_empty() { stage } else { item };
            let text = format!("{what}{stopping}: {now}  {count}");
            ui.add(egui::ProgressBar::new(frac).text(text));
        } else if let Some(s) = &self.scan {
            let pending: u64 = s
                .rows
                .iter()
                .filter(|r| {
                    matches!(
                        r.status(),
                        Status::WillCopy | Status::WillBuild | Status::WillBuildPartial
                    )
                })
                .map(|r| r.plan_bytes())
                .sum();
            ui.label(format!(
                "{}.  To write: {}.  Target {} zips, sources {} zips{}.",
                engine::summary(s, self.fixstats.as_ref()),
                engine::human(pending),
                s.target_zips,
                s.source_zips,
                if s.warnings.is_empty() {
                    String::new()
                } else {
                    format!(", {} broken zips skipped", s.warnings.len())
                }
            ));
        } else {
            ui.label("Choose the folders, then Scan.");
        }
        ui.add_space(3.0);
    }

    fn details(&mut self, ui: &mut egui::Ui) {
        let Some(s) = &self.scan else { return };
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| match self.selected {
                None => {
                    ui.weak("Select a set to see its files.");
                }
                Some(Item::Unknown(i)) => {
                    if let Some(p) = s.unknown.get(i) {
                        ui.label(format!("{}: no ReBOX set has this name.", p.display()));
                    }
                }
                Some(Item::Set(i)) => {
                    let Some(r) = s.rows.get(i) else { return };
                    let st = r.status();
                    ui.horizontal(|ui| {
                        ui.strong(&r.name);
                        ui.label(&r.title);
                        ui.colored_label(status_color(st), st.label());
                    });
                    if !r.maker.is_empty() || !r.board.is_empty() {
                        ui.label(format!("{}  ·  {}", r.maker, r.board));
                    }
                    if !r.parent.is_empty() {
                        ui.label(format!("Clone of {}", r.parent));
                    }
                    ui.label(format!("Zip: {}  ({} files)", r.dest.display(), r.files));
                    let plan = r.plan_text();
                    if !plan.is_empty() && r.done.is_none() {
                        ui.label(format!("Plan: {plan}"));
                    }
                    if let Some(e) = &r.error {
                        ui.colored_label(status_color(Status::Failed), e);
                    }
                    if !r.target_missing.is_empty() && r.done.is_none() && st != Status::Complete {
                        ui.label(format!(
                            "Not in the target ({}): {}",
                            r.target_missing.len(),
                            r.target_missing.join("  ")
                        ));
                    }
                    let lack = r.lacking();
                    if !lack.is_empty() {
                        ui.colored_label(
                            status_color(Status::CannotMissing),
                            format!("In no source ({}): {}", lack.len(), lack.join("  ")),
                        );
                    }
                }
            });
    }

    fn filter(&mut self, ui: &mut egui::Ui) {
        let counts = self.scan.as_ref().map(engine::counts).unwrap_or_default();
        ui.horizontal_wrapped(|ui| {
            ui.label("Show:");
            for s in Status::ALL {
                let n = counts.get(&s).copied().unwrap_or(0);
                if n == 0 {
                    continue;
                }
                let on = self.shown.contains(&s);
                let t = egui::RichText::new(format!("{} {n}", s.label())).color(status_color(s));
                if ui.selectable_label(on, t).clicked() {
                    if on {
                        self.shown.remove(&s);
                    } else {
                        self.shown.insert(s);
                    }
                }
            }
            if ui.small_button("all").clicked() {
                self.shown = Status::ALL.into_iter().collect();
            }
            ui.separator();
            ui.label("Search:");
            ui.add(egui::TextEdit::singleline(&mut self.search).desired_width(160.0))
                .on_hover_text("Set, title, manufacturer or board");
        });
    }

    fn table(&mut self, ui: &mut egui::Ui) {
        let Some(s) = &self.scan else {
            ui.centered_and_justified(|ui| {
                ui.weak(if self.busy.is_some() {
                    "Working..."
                } else {
                    "No scan yet."
                });
            });
            return;
        };
        let items = self.items();
        let idle = self.busy.is_none();
        let mut clicked = None;
        let mut double = None;
        let mut toggles: Vec<(String, bool)> = Vec::new();
        // The header box ticks / clears every pending set shown.
        let shown_pending: Vec<&str> = items
            .iter()
            .filter_map(|it| match it {
                Item::Set(i) if pending(s.rows[*i].status()) => Some(s.rows[*i].name.as_str()),
                _ => None,
            })
            .collect();
        let all_on = !shown_pending.is_empty()
            && shown_pending.iter().all(|n| self.checked.contains(*n));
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
        // The picked rows shown that can be written, by name.
        let picked_pending: Vec<String> = items
            .iter()
            .filter(|it| self.picked.contains(*it))
            .filter_map(|it| match it {
                Item::Set(i) if pending(s.rows[*i].status()) => Some(s.rows[*i].name.clone()),
                _ => None,
            })
            .collect();
        // The cells' text is not selectable: a click anywhere picks the row.
        ui.style_mut().interaction.selectable_labels = false;
        TableBuilder::new(ui)
            .striped(true)
            .sense(egui::Sense::click())
            .resizable(true)
            .auto_shrink([false, false])
            .column(Column::exact(22.0))
            .column(Column::initial(110.0).at_least(60.0))
            .column(Column::remainder().at_least(150.0).clip(true))
            .column(Column::initial(120.0).at_least(40.0).clip(true))
            .column(Column::initial(130.0).at_least(40.0).clip(true))
            .column(Column::initial(80.0).at_least(40.0))
            .column(Column::initial(45.0).at_least(30.0))
            .column(Column::initial(190.0).at_least(80.0))
            .header(20.0, |mut h| {
                h.col(|ui| {
                    let mut on = all_on;
                    if ui
                        .add_enabled(idle && !shown_pending.is_empty(), egui::Checkbox::without_text(&mut on))
                        .on_hover_text("Tick / clear every set shown that can be written")
                        .changed()
                    {
                        set_all = Some(on);
                    }
                });
                for t in ["Set", "Title", "Manufacturer", "Board", "Parent", "Files", "Status"] {
                    h.col(|ui| {
                        ui.strong(t);
                    });
                }
            })
            .body(|body| {
                body.rows(18.0, items.len(), |mut row| {
                    let it = items[row.index()];
                    row.set_selected(self.picked.contains(&it));
                    match it {
                        Item::Set(i) => {
                            let r = &s.rows[i];
                            let st = r.status();
                            row.col(|ui| {
                                if pending(st) {
                                    let mut on = self.checked.contains(&r.name);
                                    if ui
                                        .add_enabled(idle, egui::Checkbox::without_text(&mut on))
                                        .changed()
                                    {
                                        toggles.push((r.name.clone(), on));
                                    }
                                }
                            });
                            row.col(|ui| {
                                ui.label(&r.name);
                            });
                            row.col(|ui| {
                                ui.label(&r.title);
                            });
                            row.col(|ui| {
                                ui.label(&r.maker);
                            });
                            row.col(|ui| {
                                ui.label(&r.board);
                            });
                            row.col(|ui| {
                                ui.label(&r.parent);
                            });
                            row.col(|ui| {
                                ui.label(r.files.to_string());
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
                            row.col(|ui| {
                                ui.colored_label(
                                    status_color(Status::Unknown),
                                    Status::Unknown.label(),
                                );
                            });
                        }
                    }
                    let resp = row.response();
                    if resp.clicked() {
                        clicked = Some(it);
                    }
                    if resp.double_clicked() {
                        double = Some(it);
                    }
                });
            });
        let names: Vec<String> = shown_pending.iter().map(|n| n.to_string()).collect();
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
        if space && idle && !picked_pending.is_empty() {
            // Ticks them all, or clears them when all are ticked already.
            if picked_pending.iter().all(|n| self.checked.contains(n)) {
                for n in &picked_pending {
                    self.checked.remove(n);
                }
            } else {
                self.checked.extend(picked_pending.iter().cloned());
            }
        }
        if enter && idle && !picked_pending.is_empty() && self.list.is_some() && self.options().is_some() {
            let only: HashSet<String> = picked_pending.into_iter().collect();
            self.do_fix(ui.ctx(), Some(only));
            return;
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
        // Double-click: write just that set.
        if let Some(Item::Set(i)) = double {
            let name = self
                .scan
                .as_ref()
                .map(|s| (s.rows[i].name.clone(), pending(s.rows[i].status())));
            if let Some((name, true)) = name {
                if idle && self.list.is_some() && self.options().is_some() {
                    self.do_fix(ui.ctx(), Some(HashSet::from([name])));
                }
            }
        }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.poll(&ui.ctx().clone());
        if let Some(t) = self.close_at {
            if std::time::Instant::now() >= t {
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            }
            ui.ctx().request_repaint_after(Duration::from_millis(200));
        }
        if self.busy.is_some() {
            ui.ctx().request_repaint_after(Duration::from_millis(100));
        }
        egui::Panel::top("titlebar")
            .frame(
                egui::Frame::new()
                    .fill(TITLE_BG)
                    .inner_margin(egui::Margin::symmetric(12, 6))
                    .stroke(egui::Stroke::new(1.0, LINE)),
            )
            .show(ui, |ui| self.titlebar(ui));
        egui::Panel::top("top").show(ui, |ui| self.top(ui));
        egui::Panel::bottom("status").show(ui, |ui| self.bottom(ui));
        egui::Panel::bottom("details")
            .resizable(true)
            .default_size(120.0)
            .min_size(60.0)
            .show(ui, |ui| self.details(ui));
        egui::CentralPanel::default().show(ui, |ui| {
            self.filter(ui);
            ui.separator();
            self.table(ui);
        });
        if self.about {
            self.about_box(ui.ctx());
        }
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
            .with_inner_size([960.0, 680.0])
            .with_min_inner_size([640.0, 420.0])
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
