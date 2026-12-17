// This file is part of ReBOX. GPL-3.0-or-later.
//
// The scan and the fix, shared by the command line and the window: the target
// is scanned like clrmamepro (complete / incomplete / missing / unknown), every
// set that is not complete gets a plan from the sources (copy an archive as it
// is, or build it from files found by CRC anywhere), and the fix carries the
// plans out. Sets are zips or 7z archives, in the target and in the sources.

use crate::fix;
use crate::meta;
use crate::romlist::RomList;
use crate::sevenz;
use crate::zipdir;
use serde::{Deserialize, Serialize};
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

/// The kind of file a set is written as.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Format {
    #[default]
    Zip,
    #[serde(rename = "7z")]
    SevenZ,
}

impl Format {
    pub fn ext(self) -> &'static str {
        match self {
            Format::Zip => "zip",
            Format::SevenZ => "7z",
        }
    }
    pub fn of(path: &Path) -> Format {
        if sevenz::is_7z(path) {
            Format::SevenZ
        } else {
            Format::Zip
        }
    }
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
    /// What new and rebuilt sets are written as.
    pub format: Format,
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
            Status::Unknown => "unknown file",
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
    /// The genre of the game (the ROM list's, meta::game_genre), if any.
    pub genre: Option<String>,
    /// The rating of the game in half stars (meta::game_rating), 0 when unrated.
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
    /// The file to write (a .zip or a .7z).
    pub dest: PathBuf,
    /// The set's file in the target in the other format, removed once `dest` is written.
    pub replaces: Option<PathBuf>,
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
    /// Files in the target that are no set of the list, and the .7z of sets that
    /// have a .zip too (ReBOX uses the .zip); never deleted.
    pub unknown: Vec<PathBuf>,
    /// The .7z files of `unknown` that are not used because of a .zip.
    pub unused: Vec<PathBuf>,
    pub warnings: Vec<String>,
    pub target_zips: usize,
    pub source_zips: usize,
    pub secs: f64,
}

#[derive(Default)]
pub struct FixStats {
    pub written: u64,
    pub errors: Vec<String>,
    pub stopped: bool,
    pub secs: f64,
}

pub fn stem_lower(p: &Path) -> String {
    p.file_stem()
        .map(|s| s.to_string_lossy().to_lowercase())
        .unwrap_or_default()
}

/// Every .zip and .7z under `dir` (with subfolders when `deep`).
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
            .is_some_and(|x| x.eq_ignore_ascii_case("zip") || x.eq_ignore_ascii_case("7z"))
        {
            out.push(path);
        }
    }
}

/// Reads the entry lists of `paths` (zip central directories, 7z headers) on
/// `jobs` threads, keeping only the entries `keep` accepts. An archive that
/// cannot be read gives None (with a warning).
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
                match zipdir::read_any(&paths[i]) {
                    Ok(v) => {
                        let v: Vec<_> = v.into_iter().filter(|e| keep(e)).collect();
                        out.lock().unwrap()[i] = Some(v);
                    }
                    Err(e) => {
                        let m = format!("skipped broken archive {}: {e}", paths[i].display());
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
    let mut unused: Vec<PathBuf> = Vec::new();
    // A set with a .zip and a .7z: ReBOX uses the .zip (the zips come first here).
    let mut order: Vec<usize> = (0..tzips.len()).collect();
    order.sort_by_key(|&i| sevenz::is_7z(&tzips[i]));
    for i in order {
        let (path, d) = (&tzips[i], &tdirs[i]);
        let st = stem_lower(path);
        if !all.contains_key(&st) {
            unknown.push(path.clone());
            continue;
        }
        if tmap.contains_key(&st) {
            unknown.push(path.clone());
            unused.push(path.clone());
            continue;
        }
        let keys = d
            .as_ref()
            .map(|v| v.iter().map(|e| (e.crc, e.size)).collect())
            .unwrap_or_default();
        tmap.insert(st, (path.clone(), keys));
    }
    unknown.sort();
    let both: HashSet<String> = unused.iter().map(|p| stem_lower(p)).collect();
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
            let both = both.contains(&g.name.to_lowercase());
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
                dest: match t {
                    // A set with both files: the .zip ReBOX uses is fixed, the .7z left alone.
                    Some(t) if Format::of(&t.0) == o.format || both => t.0.clone(),
                    _ => target.join(format!("{}.{}", g.name, o.format.ext())),
                },
                replaces: t
                    .filter(|t| Format::of(&t.0) != o.format && !both)
                    .map(|t| t.0.clone()),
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

        // 2a. A source archive named like the set, of the kind written, with exactly
        // its files: copy as is (a 7z only when ReBOX can unpack it with little memory).
        let mut by_stem: HashMap<String, Vec<usize>> = HashMap::new();
        for (i, z) in src_zips.iter().enumerate() {
            by_stem.entry(stem_lower(z)).or_default().push(i);
        }
        let mut cand: Vec<(usize, PathBuf)> = Vec::new();
        for &i in &need {
            if let Some(v) = by_stem.get(&rows[i].name.to_lowercase()) {
                for &z in v {
                    if Format::of(&src_zips[z]) == Format::of(&rows[i].dest) {
                        cand.push((i, src_zips[z].clone()));
                    }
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
            if want == have
                && want.len() == row.keys.len()
                && (!sevenz::is_7z(z) || sevenz::vita_friendly(z))
            {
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
            // A file in a zip is taken before one in a 7z (copied without unpacking).
            let mut loc: HashMap<Key, (PathBuf, String, u64)> = HashMap::new();
            let mut in_7z: HashSet<Key> = HashSet::new();
            let mut put = |k: Key, z: &PathBuf, name: &str, csize: u64| {
                let z7 = sevenz::is_7z(z);
                if !loc.contains_key(&k) || (!z7 && in_7z.remove(&k)) {
                    loc.insert(k, (z.clone(), name.to_string(), csize));
                    if z7 {
                        in_7z.insert(k);
                    }
                }
            };
            for (z, d) in src_zips.iter().zip(sdirs) {
                for e in d.into_iter().flatten() {
                    put((e.crc, e.size), z, &e.name, e.csize);
                }
            }
            for (z, d) in tzips.iter().zip(tdirs.iter()) {
                for e in d.iter().flatten() {
                    if keys.contains(&(e.crc, e.size)) {
                        put((e.crc, e.size), z, &e.name, e.csize);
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
                    match key.and_then(|k| loc.get(&k).map(|l| (k, l))) {
                        Some((k, (z, e, c))) => parts.push(fix::Part {
                            name: name.clone(),
                            zip: z.clone(),
                            entry: e.clone(),
                            csize: *c,
                            crc: k.0,
                            size: k.1,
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
        unused,
        warnings: warnings.into_inner().unwrap(),
        target_zips: tzips.len(),
        source_zips: src_zips.len(),
        secs: t0.elapsed().as_secs_f64(),
    })
}

/// Carries out the plans of `scan` (unknown zips in the target are only reported, never deleted).
/// `only`: just these sets (by name).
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
    // Half-written files of an interrupted run.
    if let Ok(rd) = fs::read_dir(&o.target) {
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().to_lowercase();
            if (n.ends_with(".zip.tmp") || n.ends_with(".7z.tmp"))
                && e.file_type().is_ok_and(|t| t.is_file())
            {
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
            Plan::Build { parts, .. } if sevenz::is_7z(&row.dest) => {
                fix::build_7z(parts, &row.dest, p)
            }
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
                // The set's file in the other format is replaced by the one written.
                if let Some(old) = row.replaces.take() {
                    if old != row.dest {
                        if let Err(e) = fs::remove_file(&old) {
                            p.warn(format!("cannot remove {}: {e}", old.display()));
                        }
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
    st.secs = t0.elapsed().as_secs_f64();
    st
}

fn unused_has(unused: &[PathBuf], p: &Path) -> bool {
    unused.iter().any(|u| u.as_path() == p)
}

/// Why a file of the target is not used, for one of `scan.unused`.
pub fn unused_note(scan: &Scan, p: &Path) -> Option<String> {
    unused_has(&scan.unused, p).then(|| format!("not used: ReBOX uses {}.zip", stem_lower(p)))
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
                .map(|p| match unused_note(scan, p) {
                    Some(n) => format!("{} ({n})", p.display()),
                    None => p.display().to_string(),
                })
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
        "{} sets: {} complete, {} to copy, {} to build, {} cannot complete, {} unknown files",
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

#[cfg(test)]
mod tests {
    use super::*;
    use sevenz_rust2::{ArchiveEntry, ArchiveWriter, SourceReader};
    use std::io::Write;

    struct Quiet;
    impl Progress for Quiet {
        fn begin(&self, _: &str, _: u64, _: bool) {}
        fn inc(&self, _: u64) {}
        fn warn(&self, _: String) {}
    }

    fn data(seed: u32, n: usize) -> Vec<u8> {
        let mut x = seed.wrapping_mul(2_654_435_761).max(1);
        (0..n)
            .map(|i| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                // Half noise, half runs: something to compress.
                if i % 512 < 256 { x as u8 } else { (i / 512) as u8 }
            })
            .collect()
    }

    /// A fresh folder for one test.
    fn folder(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("rbx_romcopy_test_{}_{name}", std::process::id()));
        if d.exists() {
            fs::remove_dir_all(&d).unwrap();
        }
        fs::create_dir_all(&d).unwrap();
        d
    }

    fn mk_zip(path: &Path, files: &[(&str, &[u8])]) {
        let mut w = zip::ZipWriter::new(fs::File::create(path).unwrap());
        let o = zip::write::SimpleFileOptions::default();
        for (n, d) in files {
            w.start_file(*n, o).unwrap();
            w.write_all(d).unwrap();
        }
        w.finish().unwrap();
    }

    fn mk_7z(path: &Path, files: &[(&str, &[u8])]) {
        let mut w = ArchiveWriter::create(path).unwrap();
        w.push_archive_entries(
            files.iter().map(|f| ArchiveEntry::new_file(f.0)).collect(),
            files.iter().map(|f| SourceReader::new(f.1)).collect(),
        )
        .unwrap();
        w.finish().unwrap();
    }

    type Files<'a> = &'a [(&'a str, &'a [u8])];

    fn list(games: &[(&str, Files)]) -> RomList {
        let g: Vec<_> = games
            .iter()
            .map(|(name, roms)| {
                let r: Vec<_> = roms
                    .iter()
                    .map(|(n, d)| {
                        serde_json::json!({"name": n, "size": d.len(), "crc": format!("{:08x}", crc32fast::hash(d))})
                    })
                    .collect();
                serde_json::json!({"name": name, "roms": r})
            })
            .collect();
        serde_json::from_value(serde_json::json!({"format": 1, "version": "t", "games": g})).unwrap()
    }

    fn opts(src: &Path, dst: &Path, format: Format) -> Options {
        Options {
            sources: vec![src.to_path_buf()],
            target: dst.to_path_buf(),
            sets: Vec::new(),
            no_clones: false,
            partial: false,
            verify: true,
            format,
            jobs: 2,
        }
    }

    fn row<'a>(s: &'a Scan, name: &str) -> &'a SetRow {
        s.rows.iter().find(|r| r.name == name).unwrap()
    }

    /// The (name, CRC, size) of every file in a written zip or 7z, sorted.
    fn contents(p: &Path) -> Vec<(String, u32, u64)> {
        let mut v: Vec<_> = zipdir::read_any(p)
            .unwrap()
            .into_iter()
            .map(|e| (e.name, e.crc, e.size))
            .collect();
        v.sort();
        v
    }

    fn want(files: &[(&str, &[u8])]) -> Vec<(String, u32, u64)> {
        let mut v: Vec<_> = files
            .iter()
            .map(|(n, d)| (n.to_string(), crc32fast::hash(d), d.len() as u64))
            .collect();
        v.sort();
        v
    }

    #[test]
    fn target_7z_states() {
        let (a, b, c) = (data(1, 5000), data(2, 7000), data(3, 300));
        let g: &[(&str, &[u8])] = &[("a.bin", &a), ("b.bin", &b)];
        let l = list(&[("full", g), ("part", g), ("bad", g), ("both", g), ("none", g)]);
        let root = folder("states");
        let (src, dst) = (root.join("src"), root.join("dst"));
        fs::create_dir_all(&src).unwrap();
        fs::create_dir_all(&dst).unwrap();
        mk_7z(&dst.join("full.7z"), g);
        mk_7z(&dst.join("part.7z"), &[("a.bin", &a), ("c.bin", &c)]);
        fs::write(dst.join("bad.7z"), b"not an archive at all").unwrap();
        mk_zip(&dst.join("both.zip"), g);
        mk_7z(&dst.join("both.7z"), &[("a.bin", &a)]);
        mk_7z(&dst.join("other.7z"), g);
        let s = scan(&l, &opts(&src, &dst, Format::Zip), &Quiet).unwrap();
        assert!(row(&s, "full").state == TargetState::Complete);
        assert!(row(&s, "part").state == TargetState::Incomplete);
        assert_eq!(row(&s, "part").target_missing, vec!["b.bin".to_string()]);
        assert!(row(&s, "bad").state == TargetState::Incomplete);
        assert_eq!(s.warnings.len(), 1);
        // Both: the zip is the set's file, the 7z is reported and left alone.
        assert!(row(&s, "both").state == TargetState::Complete);
        assert_eq!(s.unused, vec![dst.join("both.7z")]);
        assert_eq!(s.unknown, vec![dst.join("both.7z"), dst.join("other.7z")]);
        assert!(unused_note(&s, &dst.join("both.7z")).is_some());
        assert!(row(&s, "none").state == TargetState::Missing);
        // The incomplete 7z is rebuilt as a zip from the target's own files; it
        // replaces the 7z.
        let r = row(&s, "part");
        assert_eq!(r.dest, dst.join("part.zip"));
        assert_eq!(r.replaces.as_deref(), Some(dst.join("part.7z").as_path()));
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn copy_and_build_from_7z() {
        let (a, b, c) = (data(4, 300_000), data(5, 120_000), data(6, 999));
        let g1: &[(&str, &[u8])] = &[("a.bin", &a), ("b.bin", &b)];
        // g2 takes a.bin from the 7z, c.bin from a zip, and c.bin again under another name.
        let g2: &[(&str, &[u8])] = &[("x.bin", &a), ("c.bin", &c), ("c2.bin", &c)];
        let l = list(&[("g1", g1), ("g2", g2)]);
        let root = folder("build");
        let src = root.join("src");
        fs::create_dir_all(src.join("sub")).unwrap();
        mk_7z(&src.join("sub").join("g1.7z"), g1);
        mk_zip(&src.join("misc.zip"), &[("c.bin", &c)]);
        for (fmt, dir) in [(Format::SevenZ, "out7z"), (Format::Zip, "outzip")] {
            let dst = root.join(dir);
            let o = opts(&src, &dst, fmt);
            let mut s = scan(&l, &o, &Quiet).unwrap();
            let p1 = &row(&s, "g1").plan;
            match fmt {
                // The matching 7z is copied as it is only for 7z output.
                Format::SevenZ => assert!(matches!(p1, Plan::Copy { .. })),
                Format::Zip => assert!(matches!(p1, Plan::Build { missing, .. } if missing.is_empty())),
            }
            assert!(matches!(&row(&s, "g2").plan, Plan::Build { missing, .. } if missing.is_empty()));
            let st = fix(&mut s, &o, &Quiet, None);
            assert!(st.errors.is_empty(), "{:?}", st.errors);
            for (n, g) in [("g1", g1), ("g2", g2)] {
                let p = dst.join(format!("{n}.{}", fmt.ext()));
                assert_eq!(contents(&p), want(g), "{}", p.display());
                let keys: Vec<Key> = g.iter().map(|(_, d)| (crc32fast::hash(d), d.len() as u64)).collect();
                assert!(fix::verify(&p, &keys).unwrap().is_empty());
                if fmt == Format::SevenZ {
                    assert!(sevenz::vita_friendly(&p));
                }
            }
            assert!(row(&s, "g1").status() == if fmt == Format::SevenZ { Status::Copied } else { Status::Built });
            // A second scan finds both complete.
            let s2 = scan(&l, &o, &Quiet).unwrap();
            assert!(s2.rows.iter().all(|r| r.state == TargetState::Complete));
        }
        let _ = fs::remove_dir_all(&root);
    }

    /// Stops once `after` bytes went by.
    struct StopAt {
        after: u64,
        seen: std::sync::atomic::AtomicU64,
    }
    impl Progress for StopAt {
        fn begin(&self, _: &str, _: u64, _: bool) {}
        fn inc(&self, n: u64) {
            self.seen.fetch_add(n, Ordering::Relaxed);
        }
        fn warn(&self, _: String) {}
        fn cancelled(&self) -> bool {
            self.seen.load(Ordering::Relaxed) >= self.after
        }
    }

    #[test]
    fn stop_while_writing() {
        let parts: Vec<Vec<u8>> = (0..6).map(|i| data(20 + i, 200_000)).collect();
        let g: Vec<(String, &[u8])> = parts.iter().enumerate().map(|(i, d)| (format!("{i}.bin"), &d[..])).collect();
        let g: Vec<(&str, &[u8])> = g.iter().map(|(n, d)| (n.as_str(), *d)).collect();
        let l = list(&[("big", &g)]);
        let root = folder("stop");
        let src = root.join("src");
        fs::create_dir_all(&src).unwrap();
        mk_7z(&src.join("pack.7z"), &g);
        for fmt in [Format::SevenZ, Format::Zip] {
            let dst = root.join(fmt.ext());
            let o = opts(&src, &dst, fmt);
            let mut s = scan(&l, &o, &Quiet).unwrap();
            let p = StopAt { after: 500_000, seen: Default::default() };
            let st = fix(&mut s, &o, &p, None);
            assert!(st.stopped);
            assert_eq!(fs::read_dir(&dst).unwrap().count(), 0, "{fmt:?}");
        }
        let _ = fs::remove_dir_all(&root);
    }

    #[test]
    fn other_format_replaced() {
        let (a, b) = (data(7, 40_000), data(8, 50_000));
        let g: &[(&str, &[u8])] = &[("a.bin", &a), ("b.bin", &b)];
        let l = list(&[("one", g), ("two", g)]);
        let root = folder("replace");
        let (src, dst) = (root.join("src"), root.join("dst"));
        fs::create_dir_all(&src).unwrap();
        fs::create_dir_all(&dst).unwrap();
        mk_zip(&src.join("one.zip"), g);
        // one: an incomplete zip in the target, rebuilt as 7z.
        mk_zip(&dst.join("one.zip"), &[("a.bin", &a)]);
        // two: an incomplete zip and a 7z: the zip is fixed, the 7z kept.
        mk_zip(&dst.join("two.zip"), &[("b.bin", &b)]);
        mk_7z(&dst.join("two.7z"), &[("a.bin", &a)]);
        let o = opts(&src, &dst, Format::SevenZ);
        let mut s = scan(&l, &o, &Quiet).unwrap();
        assert_eq!(row(&s, "two").dest, dst.join("two.zip"));
        assert!(row(&s, "two").replaces.is_none());
        let st = fix(&mut s, &o, &Quiet, None);
        assert!(st.errors.is_empty(), "{:?}", st.errors);
        assert!(!dst.join("one.zip").exists());
        assert_eq!(contents(&dst.join("one.7z")), want(g));
        assert_eq!(contents(&dst.join("two.zip")), want(g));
        assert_eq!(contents(&dst.join("two.7z")), want(&[("a.bin", &a)]));
        let _ = fs::remove_dir_all(&root);
    }
}
