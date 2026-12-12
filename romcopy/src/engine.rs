// This file is part of ReBOX. GPL-3.0-or-later.
//
// The scan and the fix, shared by the command line and the window: the target
// is scanned like clrmamepro (complete / incomplete / missing / unknown), every
// set that is not complete gets a plan from the sources (copy a zip as it is, or
// build it from files found by CRC anywhere), and the fix carries the plans out.

use crate::fix;
use crate::meta;
use crate::romlist::RomList;
use crate::zipdir;
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;
use std::time::Instant;

pub type Key = (u32, u64);

/// Progress and cancellation, reported by the scan and the fix.
pub trait Progress: Sync {
    /// A new stage: "target", "sources", "index", "writing"; `total` items or bytes.
    fn begin(&self, stage: &str, total: u64, bytes: bool);
    /// The set being worked on.
    fn item(&self, _name: &str) {}
    fn inc(&self, n: u64);
    fn warn(&self, msg: String);
    fn cancelled(&self) -> bool {
        false
    }
    fn end(&self) {}
}

#[derive(Clone)]
pub struct Options {
    pub sources: Vec<PathBuf>,
    pub target: PathBuf,
    /// Only these sets (empty: all).
    pub sets: Vec<String>,
    pub no_clones: bool,
    pub partial: bool,
    pub verify: bool,
    pub remove_unknown: bool,
    pub jobs: usize,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum TargetState {
    Complete,
    Incomplete,
    Missing,
}

pub enum Plan {
    /// Complete already, or nothing in the sources helps.
    Nothing,
    Copy {
        src: PathBuf,
        size: u64,
    },
    Build {
        parts: Vec<fix::Part>,
        missing: Vec<String>,
    },
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Done {
    Copied,
    Built,
    BuiltPartial,
    Failed,
}

/// What a row shows, in the order of the status filter.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Status {
    Complete,
    WillCopy,
    WillBuild,
    WillBuildPartial,
    CannotMissing,
    CannotIncomplete,
    Copied,
    Built,
    BuiltPartial,
    Failed,
    Unknown,
}

impl Status {
    pub const ALL: [Status; 11] = [
        Status::Complete,
        Status::WillCopy,
        Status::WillBuild,
        Status::WillBuildPartial,
        Status::CannotMissing,
        Status::CannotIncomplete,
        Status::Copied,
        Status::Built,
        Status::BuiltPartial,
        Status::Failed,
        Status::Unknown,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Status::Complete => "complete",
            Status::WillCopy => "will copy",
            Status::WillBuild => "will build",
            Status::WillBuildPartial => "will build (incomplete)",
            Status::CannotMissing => "missing, cannot complete",
            Status::CannotIncomplete => "incomplete, cannot complete",
            Status::Copied => "copied",
            Status::Built => "built",
            Status::BuiltPartial => "built (incomplete)",
            Status::Failed => "error",
            Status::Unknown => "unknown zip",
        }
    }
}

pub struct SetRow {
    pub name: String,
    pub title: String,
    /// The manufacturer (MAME's) and the ReBOX board ("Taito B System").
    pub maker: String,
    pub board: String,
    /// The system (the Vita app's list tab, or the manufacturer).
    pub tab: String,
    pub parent: String,
    /// The genre of the game (meta::game_genre), if any.
    pub genre: Option<&'static str>,
    /// The curated rating of the game (meta::game_rating), 0 when unrated.
    pub rating: u8,
    pub files: usize,
    pub state: TargetState,
    /// The files the target's zip lacks.
    pub target_missing: Vec<String>,
    pub plan: Plan,
    /// The files no source has (for sets that stay incomplete).
    pub left: Vec<String>,
    pub done: Option<Done>,
    pub error: Option<String>,
    /// The zip to write.
    pub dest: PathBuf,
    /// The (name, key) of every file, for the verify step.
    keys: Vec<(String, Option<Key>)>,
    /// The BIOS set's files: a partial set needs more than these.
    bios_keys: HashSet<Key>,
    bios: String,
}

impl SetRow {
    pub fn status(&self) -> Status {
        match self.done {
            Some(Done::Copied) => return Status::Copied,
            Some(Done::Built) => return Status::Built,
            Some(Done::BuiltPartial) => return Status::BuiltPartial,
            Some(Done::Failed) => return Status::Failed,
            None => {}
        }
        match (&self.plan, self.state) {
            (_, TargetState::Complete) => Status::Complete,
            (Plan::Copy { .. }, _) => Status::WillCopy,
            (Plan::Build { missing, .. }, _) if missing.is_empty() => Status::WillBuild,
            (Plan::Build { .. }, _) => Status::WillBuildPartial,
            (Plan::Nothing, TargetState::Missing) => Status::CannotMissing,
            (Plan::Nothing, _) => Status::CannotIncomplete,
        }
    }

    /// Where the files come from, one line.
    pub fn plan_text(&self) -> String {
        match &self.plan {
            Plan::Nothing => String::new(),
            Plan::Copy { src, .. } => format!("copy {}", src.display()),
            Plan::Build { parts, missing } => {
                let mut zs: Vec<String> = parts
                    .iter()
                    .map(|p| p.zip.as_path())
                    .collect::<HashSet<_>>()
                    .into_iter()
                    .map(stem_lower)
                    .collect();
                zs.sort();
                if missing.is_empty() {
                    format!("build from {}", zs.join(" "))
                } else {
                    format!(
                        "build from {} (still missing: {})",
                        zs.join(" "),
                        missing.join(" ")
                    )
                }
            }
        }
    }

    /// Complete in the target (before or after the fix).
    pub fn in_target(&self) -> bool {
        matches!(
            self.status(),
            Status::Complete | Status::Copied | Status::Built
        )
    }

    pub fn plan_bytes(&self) -> u64 {
        match &self.plan {
            Plan::Nothing => 0,
            Plan::Copy { size, .. } => *size,
            Plan::Build { parts, .. } => parts.iter().map(|p| p.csize).sum(),
        }
    }

    /// The files this set still lacks after the plan (or after the fix).
    pub fn lacking(&self) -> &[String] {
        match (&self.plan, self.state) {
            (_, TargetState::Complete) => &[],
            (Plan::Copy { .. }, _) => &[],
            (Plan::Build { missing, .. }, _) => missing,
            (Plan::Nothing, _) => &self.left,
        }
    }
}

pub struct Scan {
    pub list_version: String,
    pub rows: Vec<SetRow>,
    pub unknown: Vec<PathBuf>,
    pub warnings: Vec<String>,
    pub target_zips: usize,
    pub source_zips: usize,
    pub secs: f64,
}

#[derive(Default)]
pub struct FixStats {
    pub written: u64,
    pub removed: Vec<String>,
    pub errors: Vec<String>,
    pub stopped: bool,
    pub secs: f64,
}

pub fn stem_lower(p: &Path) -> String {
    p.file_stem()
        .map(|s| s.to_string_lossy().to_lowercase())
        .unwrap_or_default()
}

/// Every .zip under `dir` (with subfolders when `deep`).
fn find_zips(dir: &Path, deep: bool, out: &mut Vec<PathBuf>, p: &dyn Progress) {
    let Ok(rd) = fs::read_dir(dir) else {
        p.warn(format!("cannot read {}", dir.display()));
        return;
    };
    for e in rd.flatten() {
        let path = e.path();
        let Ok(ft) = e.file_type() else { continue };
        if ft.is_dir() {
            if deep {
                find_zips(&path, deep, out, p);
            }
        } else if path
            .extension()
            .is_some_and(|x| x.eq_ignore_ascii_case("zip"))
        {
            out.push(path);
        }
    }
}

/// Reads the central directories of `paths` on `jobs` threads, keeping only the
/// entries `keep` accepts. A zip that cannot be read gives None (with a warning).
fn read_many(
    paths: &[PathBuf],
    jobs: usize,
    keep: &(dyn Fn(&zipdir::Entry) -> bool + Sync),
    stage: &str,
    p: &dyn Progress,
    warnings: &Mutex<Vec<String>>,
) -> Vec<Option<Vec<zipdir::Entry>>> {
    p.begin(stage, paths.len() as u64, false);
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<Option<Vec<zipdir::Entry>>>> =
        Mutex::new((0..paths.len()).map(|_| None).collect());
    std::thread::scope(|s| {
        for _ in 0..jobs.max(1) {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                if i >= paths.len() || p.cancelled() {
                    break;
                }
                match zipdir::read(&paths[i]) {
                    Ok(v) => {
                        let v: Vec<_> = v.into_iter().filter(|e| keep(e)).collect();
                        out.lock().unwrap()[i] = Some(v);
                    }
                    Err(e) => {
                        let m = format!("skipped broken zip {}: {e}", paths[i].display());
                        p.warn(m.clone());
                        warnings.lock().unwrap().push(m);
                    }
                }
                p.inc(1);
            });
        }
    });
    p.end();
    out.into_inner().unwrap()
}

/// Scans the target and plans the fix from the sources.
pub fn scan(list: &RomList, o: &Options, p: &dyn Progress) -> Result<Scan, String> {
    let t0 = Instant::now();
    let target = &o.target;
    if !target.is_dir() && !target.parent().is_some_and(|d| d.is_dir()) {
        return Err(format!("target {} is not a folder", target.display()));
    }
    for s in &o.sources {
        if !s.is_dir() {
            return Err(format!("source {} is not a folder", s.display()));
        }
    }
    let all: HashMap<String, usize> = list
        .games
        .iter()
        .enumerate()
        .map(|(i, g)| (g.name.to_lowercase(), i))
        .collect();
    let mut selected: Vec<usize> = Vec::new();
    if o.sets.is_empty() {
        selected.extend(0..list.games.len());
    } else {
        for s in &o.sets {
            match all.get(&s.trim().to_lowercase()) {
                Some(&i) => selected.push(i),
                None => p.warn(format!("{s} is not in the ReBOX list")),
            }
        }
    }
    if o.no_clones {
        selected.retain(|&i| list.games[i].parent.is_empty());
    }
    let mut seen = HashSet::new();
    selected.retain(|&i| seen.insert(i));
    let warnings = Mutex::new(Vec::<String>::new());
    let stopped = || Err::<Scan, String>("stopped".into());

    // 1. The target.
    let mut tzips = Vec::new();
    if target.is_dir() {
        find_zips(target, false, &mut tzips, p);
    }
    tzips.sort();
    let tdirs = read_many(&tzips, o.jobs, &|_| true, "target", p, &warnings);
    if p.cancelled() {
        return stopped();
    }
    let mut tmap: HashMap<String, (PathBuf, HashSet<Key>)> = HashMap::new();
    let mut unknown: Vec<PathBuf> = Vec::new();
    for (path, d) in tzips.iter().zip(tdirs.iter()) {
        let st = stem_lower(path);
        if !all.contains_key(&st) {
            unknown.push(path.clone());
            continue;
        }
        let keys = d
            .as_ref()
            .map(|v| v.iter().map(|e| (e.crc, e.size)).collect())
            .unwrap_or_default();
        tmap.insert(st, (path.clone(), keys));
    }
    // The BIOS files: those at least a quarter of a BIOS's sets share (the BIOS
    // itself is no set of the list, and its sets differ in a few BIOS files).
    // Clones name no BIOS; theirs is the parent's.
    let bios_of = |g: &crate::romlist::Game| -> String {
        if !g.bios.is_empty() || g.parent.is_empty() {
            return g.bios.to_lowercase();
        }
        all.get(&g.parent.to_lowercase())
            .map(|&p| list.games[p].bios.to_lowercase())
            .unwrap_or_default()
    };
    let mut bios_count: HashMap<String, (usize, HashMap<Key, usize>)> = HashMap::new();
    for g in &list.games {
        let b = bios_of(g);
        if b.is_empty() {
            continue;
        }
        let e = bios_count.entry(b).or_default();
        e.0 += 1;
        let k: HashSet<Key> = g.roms.iter().filter_map(|r| r.key()).collect();
        for x in k {
            *e.1.entry(x).or_default() += 1;
        }
    }
    let bios_keys: HashMap<String, HashSet<Key>> = bios_count
        .into_iter()
        .map(|(b, (n, c))| {
            let k = c
                .into_iter()
                .filter(|&(_, m)| m * 4 >= n)
                .map(|(k, _)| k)
                .collect();
            (b, k)
        })
        .collect();
    let mut rows: Vec<SetRow> = selected
        .iter()
        .map(|&gi| {
            let g = &list.games[gi];
            let t = tmap.get(&g.name.to_lowercase());
            let (state, target_missing) = match t {
                None => (
                    TargetState::Missing,
                    g.roms.iter().map(|r| r.name.clone()).collect(),
                ),
                Some((_, keys)) => {
                    let miss: Vec<String> = g
                        .roms
                        .iter()
                        .filter(|r| r.key().is_none_or(|k| !keys.contains(&k)))
                        .map(|r| r.name.clone())
                        .collect();
                    if miss.is_empty() {
                        (TargetState::Complete, miss)
                    } else {
                        (TargetState::Incomplete, miss)
                    }
                }
            };
            SetRow {
                name: g.name.clone(),
                title: g.title.clone(),
                maker: g.maker.clone(),
                board: g.board.clone(),
                tab: g.group().to_string(),
                parent: g.parent.clone(),
                genre: meta::game_genre(g),
                rating: meta::game_rating(g),
                files: g.roms.len(),
                state,
                target_missing,
                plan: Plan::Nothing,
                left: Vec::new(),
                done: None,
                error: None,
                dest: t
                    .map(|t| t.0.clone())
                    .unwrap_or_else(|| target.join(format!("{}.zip", g.name))),
                keys: g.roms.iter().map(|r| (r.name.clone(), r.key())).collect(),
                bios_keys: bios_keys.get(&bios_of(g)).cloned().unwrap_or_default(),
                bios: bios_of(g),
            }
        })
        .collect();
    let need: Vec<usize> = (0..rows.len())
        .filter(|&i| rows[i].state != TargetState::Complete)
        .collect();

    // 2. The sources.
    let mut src_zips = Vec::new();
    if !need.is_empty() {
        for s in &o.sources {
            find_zips(s, true, &mut src_zips, p);
        }
        src_zips.sort();
        src_zips.dedup();
        // The target's zips are read separately (they are written over).
        let tcanon = target.canonicalize().ok();
        let mut dir_is_target: HashMap<PathBuf, bool> = HashMap::new();
        src_zips.retain(|z| {
            let d = z.parent().unwrap_or(Path::new(".")).to_path_buf();
            let t = *dir_is_target
                .entry(d.clone())
                .or_insert_with(|| d.canonicalize().ok() == tcanon);
            !t
        });

        // 2a. A source zip named like the set with exactly its files: copy as is.
        let mut by_stem: HashMap<String, Vec<usize>> = HashMap::new();
        for (i, z) in src_zips.iter().enumerate() {
            by_stem.entry(stem_lower(z)).or_default().push(i);
        }
        let mut cand: Vec<(usize, PathBuf)> = Vec::new();
        for &i in &need {
            if let Some(v) = by_stem.get(&rows[i].name.to_lowercase()) {
                for &z in v {
                    cand.push((i, src_zips[z].clone()));
                }
            }
        }
        let cpaths: Vec<PathBuf> = cand.iter().map(|c| c.1.clone()).collect();
        let cdirs = read_many(&cpaths, o.jobs, &|_| true, "sources", p, &warnings);
        if p.cancelled() {
            return stopped();
        }
        for ((i, z), d) in cand.iter().zip(cdirs.iter()) {
            let Some(d) = d else { continue };
            let row = &mut rows[*i];
            if !matches!(row.plan, Plan::Nothing) {
                continue;
            }
            let want: HashSet<Key> = row.keys.iter().filter_map(|k| k.1).collect();
            let have: HashSet<Key> = d.iter().map(|e| (e.crc, e.size)).collect();
            if want == have && want.len() == row.keys.len() {
                let size = fs::metadata(z).map(|m| m.len()).unwrap_or(0);
                row.plan = Plan::Copy {
                    src: z.clone(),
                    size,
                };
            }
        }

        // 2b. Build the rest from any zip holding the files (sources first, then the target).
        let rest: Vec<usize> = need
            .iter()
            .copied()
            .filter(|&i| matches!(rows[i].plan, Plan::Nothing))
            .collect();
        if !rest.is_empty() {
            let keys: HashSet<Key> = rest
                .iter()
                .flat_map(|&i| rows[i].keys.iter().filter_map(|k| k.1))
                .collect();
            let keep = |e: &zipdir::Entry| keys.contains(&(e.crc, e.size));
            let sdirs = read_many(&src_zips, o.jobs, &keep, "index", p, &warnings);
            if p.cancelled() {
                return stopped();
            }
            let mut loc: HashMap<Key, (PathBuf, String, u64)> = HashMap::new();
            for (z, d) in src_zips.iter().zip(sdirs) {
                for e in d.into_iter().flatten() {
                    loc.entry((e.crc, e.size))
                        .or_insert_with(|| (z.clone(), e.name, e.csize));
                }
            }
            for (z, d) in tzips.iter().zip(tdirs.iter()) {
                for e in d.iter().flatten() {
                    if keys.contains(&(e.crc, e.size)) {
                        loc.entry((e.crc, e.size))
                            .or_insert_with(|| (z.clone(), e.name.clone(), e.csize));
                    }
                }
            }
            for &i in &rest {
                let row = &mut rows[i];
                let mut parts = Vec::new();
                let mut missing = Vec::new();
                let mut names = HashSet::new();
                for (name, key) in &row.keys {
                    if !names.insert(name.to_lowercase()) {
                        continue;
                    }
                    match key.and_then(|k| loc.get(&k)) {
                        Some((z, e, c)) => parts.push(fix::Part {
                            name: name.clone(),
                            zip: z.clone(),
                            entry: e.clone(),
                            csize: *c,
                        }),
                        None => missing.push(name.clone()),
                    }
                }
                let have_now = row.files - row.target_missing.len();
                // A partial set is only worth writing with some of its own files,
                // not just the BIOS (every Neo Geo set would get a BIOS-only zip).
                let own = parts.iter().any(|p| {
                    (row.bios.is_empty() || stem_lower(&p.zip) != row.bios)
                        && row
                            .keys
                            .iter()
                            .find(|k| k.0 == p.name)
                            .and_then(|k| k.1)
                            .is_some_and(|k| !row.bios_keys.contains(&k))
                });
                let gain = missing.is_empty() || (o.partial && own && parts.len() > have_now);
                if gain && !parts.is_empty() {
                    row.plan = Plan::Build { parts, missing };
                } else {
                    row.left = missing;
                }
            }
        }
    }
    rows.sort_by(|a, b| a.name.cmp(&b.name));
    Ok(Scan {
        list_version: list.version.clone(),
        rows,
        unknown,
        warnings: warnings.into_inner().unwrap(),
        target_zips: tzips.len(),
        source_zips: src_zips.len(),
        secs: t0.elapsed().as_secs_f64(),
    })
}

/// Carries out the plans of `scan` (and deletes the unknown zips when asked).
/// `only`: just these sets (by name; the unknown zips are then left alone).
pub fn fix(
    scan: &mut Scan,
    o: &Options,
    p: &dyn Progress,
    only: Option<&std::collections::HashSet<String>>,
) -> FixStats {
    let t0 = Instant::now();
    let mut st = FixStats::default();
    if !o.target.is_dir() {
        if let Err(e) = fs::create_dir(&o.target) {
            st.errors.push(format!("{}: {e}", o.target.display()));
            return st;
        }
    }
    // Half-written zips of an interrupted run.
    if let Ok(rd) = fs::read_dir(&o.target) {
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().to_lowercase();
            if n.ends_with(".zip.tmp") && e.file_type().is_ok_and(|t| t.is_file()) {
                let _ = fs::remove_file(e.path());
            }
        }
    }
    let todo: Vec<usize> = (0..scan.rows.len())
        .filter(|&i| {
            let r = &scan.rows[i];
            r.done.is_none()
                && r.state != TargetState::Complete
                && !matches!(r.plan, Plan::Nothing)
                && only.is_none_or(|s| s.contains(&r.name))
        })
        .collect();
    let total: u64 = todo.iter().map(|&i| scan.rows[i].plan_bytes()).sum();
    p.begin("writing", total, true);
    for &i in &todo {
        if p.cancelled() {
            st.stopped = true;
            break;
        }
        let row = &mut scan.rows[i];
        p.item(&row.name);
        let r = match &row.plan {
            Plan::Copy { src, .. } => fix::copy_zip(src, &row.dest, p),
            Plan::Build { parts, .. } => fix::build_zip(parts, &row.dest, p),
            Plan::Nothing => continue,
        };
        match r {
            Ok(n) => {
                st.written += n;
                let missing: &[String] = match &row.plan {
                    Plan::Build { missing, .. } => missing,
                    _ => &[],
                };
                if o.verify {
                    let want: Vec<Key> = row
                        .keys
                        .iter()
                        .filter(|(n, _)| !missing.contains(n))
                        .filter_map(|k| k.1)
                        .collect();
                    let bad: Vec<String> = match fix::verify(&row.dest, &want) {
                        Ok(b) => row
                            .keys
                            .iter()
                            .filter(|k| k.1.is_some_and(|k| b.contains(&k)))
                            .map(|k| k.0.clone())
                            .collect(),
                        Err(e) => vec![format!("(cannot open: {e})")],
                    };
                    if !bad.is_empty() {
                        let m = format!("{}: verify failed: {}", row.name, bad.join(" "));
                        row.done = Some(Done::Failed);
                        row.error = Some(m.clone());
                        st.errors.push(m);
                        continue;
                    }
                }
                row.done = Some(match &row.plan {
                    Plan::Copy { .. } => Done::Copied,
                    _ if missing.is_empty() => Done::Built,
                    _ => Done::BuiltPartial,
                });
            }
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => {
                st.stopped = true;
                break;
            }
            Err(e) => {
                let m = format!("{}: {e}", row.name);
                p.warn(format!("error: {m}"));
                row.done = Some(Done::Failed);
                row.error = Some(e.to_string());
                st.errors.push(m);
            }
        }
    }
    p.end();
    if o.remove_unknown && !st.stopped && only.is_none() {
        let mut kept = Vec::new();
        for z in scan.unknown.drain(..) {
            match fs::remove_file(&z) {
                Ok(()) => st.removed.push(z.display().to_string()),
                Err(e) => {
                    st.errors
                        .push(format!("{}: cannot delete: {e}", z.display()));
                    kept.push(z);
                }
            }
        }
        scan.unknown = kept;
    }
    st.secs = t0.elapsed().as_secs_f64();
    st
}

pub fn human(b: u64) -> String {
    let f = b as f64;
    if f >= 1e9 {
        format!("{:.2} GB", f / 1e9)
    } else if f >= 1e6 {
        format!("{:.1} MB", f / 1e6)
    } else if f >= 1e3 {
        format!("{:.1} KB", f / 1e3)
    } else {
        format!("{b} B")
    }
}

/// Counts per status.
pub fn counts(scan: &Scan) -> HashMap<Status, usize> {
    let mut c: HashMap<Status, usize> = HashMap::new();
    for r in &scan.rows {
        *c.entry(r.status()).or_default() += 1;
    }
    if !scan.unknown.is_empty() {
        c.insert(Status::Unknown, scan.unknown.len());
    }
    c
}

/// One line per set in a status, for the report.
pub fn line(r: &SetRow) -> String {
    match r.status() {
        Status::Complete => r.name.clone(),
        Status::WillCopy | Status::WillBuild | Status::WillBuildPartial => {
            format!("{}: {}", r.name, r.plan_text())
        }
        Status::Copied => format!(
            "{} <- {}",
            r.name,
            r.plan_text().trim_start_matches("copy ")
        ),
        Status::Built => r.name.clone(),
        Status::BuiltPartial => format!("{} (still missing: {})", r.name, r.lacking().join(" ")),
        Status::CannotMissing | Status::CannotIncomplete => format!(
            "{} ({} of {} files missing: {})",
            r.name,
            r.left.len(),
            r.files,
            r.left.join(" ")
        ),
        Status::Failed => format!("{}: {}", r.name, r.error.as_deref().unwrap_or("")),
        Status::Unknown => r.name.clone(),
    }
}

/// The sections of the report: (title, lines), in the status order.
pub fn sections(scan: &Scan, with_complete: bool) -> Vec<(String, Vec<String>)> {
    let mut out = Vec::new();
    for s in Status::ALL {
        if s == Status::Complete && !with_complete {
            continue;
        }
        let v: Vec<String> = if s == Status::Unknown {
            scan.unknown
                .iter()
                .map(|p| p.display().to_string())
                .collect()
        } else {
            scan.rows
                .iter()
                .filter(|r| r.status() == s)
                .map(line)
                .collect()
        };
        if !v.is_empty() {
            out.push((s.label().to_string(), v));
        }
    }
    out
}

pub fn summary(scan: &Scan, fix: Option<&FixStats>) -> String {
    let c = counts(scan);
    let n = |s: Status| c.get(&s).copied().unwrap_or(0);
    let mut s = format!(
        "{} sets: {} complete, {} to copy, {} to build, {} cannot complete, {} unknown zips",
        scan.rows.len(),
        n(Status::Complete),
        n(Status::WillCopy),
        n(Status::WillBuild) + n(Status::WillBuildPartial),
        n(Status::CannotMissing) + n(Status::CannotIncomplete),
        n(Status::Unknown)
    );
    if let Some(f) = fix {
        let _ = write!(
            s,
            "; {} copied, {} built, {} built incomplete, {} errors; {} written in {:.1} s{}",
            n(Status::Copied),
            n(Status::Built),
            n(Status::BuiltPartial),
            f.errors.len(),
            human(f.written),
            f.secs,
            if f.stopped { " (stopped)" } else { "" }
        );
    }
    s
}

/// The full text report.
pub fn report(scan: &Scan, fix: Option<&FixStats>, o: &Options) -> String {
    let mut r = String::new();
    let _ = writeln!(
        r,
        "rebox-romcopy {}, ReBOX {} list",
        env!("CARGO_PKG_VERSION"),
        scan.list_version
    );
    let _ = writeln!(r, "target: {}", o.target.display());
    for s in &o.sources {
        let _ = writeln!(r, "source: {}", s.display());
    }
    let _ = writeln!(r, "\n{}\n", summary(scan, fix));
    for (t, v) in sections(scan, true) {
        let _ = writeln!(r, "[{t}] {}", v.len());
        for l in v {
            let _ = writeln!(r, "  {l}");
        }
    }
    if let Some(f) = fix {
        if !f.removed.is_empty() {
            let _ = writeln!(r, "[deleted unknown zips] {}", f.removed.len());
            for l in &f.removed {
                let _ = writeln!(r, "  {l}");
            }
        }
        if !f.errors.is_empty() {
            let _ = writeln!(r, "[errors] {}", f.errors.len());
            for l in &f.errors {
                let _ = writeln!(r, "  {l}");
            }
        }
    }
    if !scan.warnings.is_empty() {
        let _ = writeln!(r, "[warnings] {}", scan.warnings.len());
        for l in &scan.warnings {
            let _ = writeln!(r, "  {l}");
        }
    }
    r
}
