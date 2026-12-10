// This file is part of ReBOX. GPL-3.0-or-later.
//
// Artwork from the libretro-thumbnails MAME repository: snaps, box art and logos
// (used as marquees). The file index of a folder comes from the GitHub API (one
// call per folder, cached for a day); the files come from the GitHub CDN one at
// a time, scaled down to 512 px and kept in a local cache, so each file is
// fetched at most once per PC.

use crate::engine::Progress;
use crate::romlist::{self, Game, RomList};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;
use std::fs;
use std::io::{Cursor, Read};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const RAW: &str = "https://raw.githubusercontent.com/libretro-thumbnails/MAME/master";
const API: &str = "https://api.github.com/repos/libretro-thumbnails/MAME/git/trees";
const UA: &str = concat!("rebox-romcopy/", env!("CARGO_PKG_VERSION"));
/// The longer side of a saved image, at most.
pub const MAX_SIDE: u32 = 512;
const DAY: u64 = 24 * 60 * 60;
/// Network errors in a row that end a run.
const MAX_FAILS: usize = 3;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Kind {
    Snap,
    Boxart,
    Marquee,
}

impl Kind {
    pub const ALL: [Kind; 3] = [Kind::Snap, Kind::Boxart, Kind::Marquee];

    /// The folder in the libretro repository.
    pub fn dir(self) -> &'static str {
        match self {
            Kind::Snap => "Named_Snaps",
            Kind::Boxart => "Named_Boxarts",
            Kind::Marquee => "Named_Logos",
        }
    }

    /// The folder next to the roms folder that ReBOX reads.
    pub fn folder(self) -> &'static str {
        match self {
            Kind::Snap => "snap",
            Kind::Boxart => "boxart",
            Kind::Marquee => "marquee",
        }
    }

    /// The position in `ALL`.
    pub fn index(self) -> usize {
        match self {
            Kind::Snap => 0,
            Kind::Boxart => 1,
            Kind::Marquee => 2,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Kind::Snap => "snap",
            Kind::Boxart => "box art",
            Kind::Marquee => "marquee",
        }
    }

    pub fn parse(s: &str) -> Option<Kind> {
        match s.trim().to_lowercase().as_str() {
            "snap" | "snaps" => Some(Kind::Snap),
            "boxart" | "box" | "boxarts" => Some(Kind::Boxart),
            "marquee" | "marquees" | "logo" | "logos" => Some(Kind::Marquee),
            _ => None,
        }
    }
}

/// libretro's file name for a title: `&*/:`<>?\|"` become `_`.
pub fn file_name(title: &str) -> String {
    title
        .chars()
        .map(|c| if "&*/:`<>?\\|\"".contains(c) { '_' } else { c })
        .collect()
}

/// The title without its "(...)" part, lower case.
fn base(t: &str) -> String {
    t.split('(').next().unwrap_or("").trim().to_lowercase()
}

/// How much a file is preferred among those of the same base title (lower first).
fn rank(name: &str) -> u8 {
    if name.contains("(World") {
        0
    } else if name.contains("(US") {
        1
    } else {
        2
    }
}

/// The files of one folder (names without .png) and the lookup of a set's file.
pub struct Matcher {
    exact: HashSet<String>,
    by_base: HashMap<String, String>,
}

impl Matcher {
    fn new(files: &[String]) -> Self {
        let mut sorted: Vec<&String> = files.iter().collect();
        sorted.sort();
        let mut by_base: HashMap<String, String> = HashMap::new();
        for f in &sorted {
            let b = base(f);
            if b.is_empty() {
                continue;
            }
            match by_base.get(&b) {
                Some(old) if rank(old) <= rank(f) => {}
                _ => {
                    by_base.insert(b, (*f).clone());
                }
            }
        }
        Matcher {
            exact: files.iter().cloned().collect(),
            by_base,
        }
    }

    /// The file for a set: its title, its parent's title, then any file with
    /// the same title before " (" (a World or US one first).
    pub fn find(&self, g: &Game, parent: Option<&Game>) -> Option<String> {
        let own = file_name(&g.title);
        if self.exact.contains(&own) {
            return Some(own);
        }
        let par = parent.map(|p| file_name(&p.title));
        if let Some(p) = &par {
            if self.exact.contains(p) {
                return Some(p.clone());
            }
        }
        std::iter::once(own)
            .chain(par)
            .find_map(|t| self.by_base.get(&base(&t)).cloned())
    }
}

#[derive(Serialize, Deserialize, Default)]
struct IndexFile {
    #[serde(default)]
    dirs: HashMap<String, DirIndex>,
}

#[derive(Serialize, Deserialize, Clone)]
struct DirIndex {
    /// When it was fetched (seconds since 1970).
    time: u64,
    files: Vec<String>,
}

#[derive(Deserialize)]
struct Tree {
    tree: Vec<TreeEntry>,
}

#[derive(Deserialize)]
struct TreeEntry {
    path: String,
    #[serde(rename = "type")]
    kind: String,
    #[serde(default)]
    sha: String,
}

/// The file index of some folders.
pub struct Index {
    pub matchers: HashMap<Kind, Matcher>,
}

fn now() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn index_path() -> PathBuf {
    romlist::cache_dir().join("art_index.json")
}

/// The local download cache of a folder.
fn cache_folder(k: Kind) -> PathBuf {
    romlist::cache_dir().join("art").join(k.dir())
}

fn read_index_file() -> IndexFile {
    fs::read(index_path())
        .ok()
        .and_then(|d| serde_json::from_slice(&d).ok())
        .unwrap_or_default()
}

fn agent() -> ureq::Agent {
    ureq::AgentBuilder::new()
        .timeout_connect(Duration::from_secs(10))
        .timeout_read(Duration::from_secs(60))
        .user_agent(UA)
        .build()
}

fn api_get(ag: &ureq::Agent, url: &str) -> Result<Tree, String> {
    match ag
        .get(url)
        .set("Accept", "application/vnd.github+json")
        .call()
    {
        Ok(r) => r.into_json().map_err(|e| e.to_string()),
        Err(ureq::Error::Status(403 | 429, _)) => {
            Err("the GitHub API limit is reached (60 calls an hour); try again later".into())
        }
        Err(e) => Err(e.to_string()),
    }
}

/// The index without going online (any age); None when nothing is cached.
pub fn cached_index() -> Option<Index> {
    let f = read_index_file();
    let matchers: HashMap<Kind, Matcher> = Kind::ALL
        .into_iter()
        .filter_map(|k| f.dirs.get(k.dir()).map(|d| (k, Matcher::new(&d.files))))
        .collect();
    (!matchers.is_empty()).then_some(Index { matchers })
}

/// The index of `kinds`: cached when less than a day old, else fetched (an
/// older cached copy is used when GitHub cannot be reached).
fn load_index(kinds: &[Kind], p: &dyn Progress) -> Result<Index, String> {
    let mut f = read_index_file();
    let t = now();
    let stale: Vec<Kind> = kinds
        .iter()
        .copied()
        .filter(|k| {
            f.dirs
                .get(k.dir())
                .is_none_or(|d| t.saturating_sub(d.time) >= DAY)
        })
        .collect();
    if !stale.is_empty() {
        let ag = agent();
        let fetched = (|| -> Result<Vec<(Kind, Vec<String>)>, String> {
            let root = api_get(&ag, &format!("{API}/HEAD"))?;
            let mut out = Vec::new();
            for k in &stale {
                let sha = root
                    .tree
                    .iter()
                    .find(|e| e.path == k.dir() && e.kind == "tree")
                    .map(|e| e.sha.clone())
                    .ok_or_else(|| format!("{} is not in the repository", k.dir()))?;
                let tree = api_get(&ag, &format!("{API}/{sha}"))?;
                let files = tree
                    .tree
                    .into_iter()
                    .filter(|e| e.kind == "blob")
                    .filter_map(|e| e.path.strip_suffix(".png").map(str::to_string))
                    .collect();
                out.push((*k, files));
            }
            Ok(out)
        })();
        match fetched {
            Ok(v) => {
                for (k, files) in v {
                    f.dirs.insert(k.dir().to_string(), DirIndex { time: t, files });
                }
                let path = index_path();
                if let Some(d) = path.parent() {
                    let _ = fs::create_dir_all(d);
                }
                if let Ok(s) = serde_json::to_vec(&f) {
                    let tmp = path.with_extension("json.tmp");
                    if fs::write(&tmp, s).is_ok() {
                        let _ = fs::rename(&tmp, &path);
                    }
                }
            }
            Err(e) => {
                if stale.iter().any(|k| !f.dirs.contains_key(k.dir())) {
                    return Err(format!("cannot get the artwork index: {e}"));
                }
                p.warn(format!("cannot refresh the artwork index ({e}); using the cached one"));
            }
        }
    }
    Ok(Index {
        matchers: kinds
            .iter()
            .filter_map(|k| f.dirs.get(k.dir()).map(|d| (*k, Matcher::new(&d.files))))
            .collect(),
    })
}

/// Where the art folders go: next to the roms folder, or inside the target
/// when it is not named "roms".
pub fn art_root(target: &Path) -> PathBuf {
    let is_roms = target
        .file_name()
        .is_some_and(|n| n.to_string_lossy().eq_ignore_ascii_case("roms"));
    match target.parent() {
        Some(p) if is_roms => p.to_path_buf(),
        _ => target.to_path_buf(),
    }
}

/// The folders chosen for each kind of artwork; a kind without one uses the
/// default folder from `art_root`.
#[derive(Clone, Default, PartialEq, Eq)]
pub struct ArtDirs {
    dirs: [Option<PathBuf>; 3],
}

impl ArtDirs {
    pub fn new(snap: Option<PathBuf>, boxart: Option<PathBuf>, marquee: Option<PathBuf>) -> Self {
        let clean = |p: Option<PathBuf>| p.filter(|p| !p.as_os_str().is_empty());
        ArtDirs {
            dirs: [clean(snap), clean(boxart), clean(marquee)],
        }
    }

    /// The folder chosen for a kind, if any.
    pub fn custom(&self, k: Kind) -> Option<&Path> {
        self.dirs[k.index()].as_deref()
    }

    /// The folder a kind is saved in: the chosen one, else the default one of
    /// the target (None when there is neither).
    pub fn dir(&self, target: Option<&Path>, k: Kind) -> Option<PathBuf> {
        self.custom(k)
            .map(Path::to_path_buf)
            .or_else(|| target.map(|t| art_root(t).join(k.folder())))
    }
}

/// The art file of a set.
pub fn target_file(dirs: &ArtDirs, target: &Path, k: Kind, set: &str) -> PathBuf {
    dirs.dir(Some(target), k)
        .unwrap_or_else(|| art_root(target).join(k.folder()))
        .join(format!("{set}.png"))
}

/// A picture of a set on this PC (the art folder first, then the download
/// cache), without going online.
pub fn local_file(
    target: Option<&Path>,
    dirs: &ArtDirs,
    k: Kind,
    g: &Game,
    parent: Option<&Game>,
    idx: Option<&Index>,
) -> Option<PathBuf> {
    if let Some(d) = dirs.dir(target, k) {
        let f = d.join(format!("{}.png", g.name));
        if f.is_file() {
            return Some(f);
        }
    }
    let names: Vec<String> = match idx.and_then(|i| i.matchers.get(&k)) {
        Some(m) => m.find(g, parent).into_iter().collect(),
        None => std::iter::once(&g.title)
            .chain(parent.map(|p| &p.title))
            .map(|t| file_name(t))
            .collect(),
    };
    names
        .into_iter()
        .map(|n| cache_folder(k).join(format!("{n}.png")))
        .find(|f| f.is_file())
}

/// Percent-encodes a path segment.
fn enc(s: &str) -> String {
    let mut o = String::new();
    for b in s.bytes() {
        if b.is_ascii_alphanumeric() || b"-._~".contains(&b) {
            o.push(b as char);
        } else {
            let _ = write!(o, "%{b:02X}");
        }
    }
    o
}

/// Scales an image whose longer side is over MAX_SIDE down to fit (PNG out).
pub fn shrink(data: Vec<u8>) -> Result<Vec<u8>, String> {
    let (w, h) = image::ImageReader::new(Cursor::new(&data))
        .with_guessed_format()
        .map_err(|e| e.to_string())?
        .into_dimensions()
        .map_err(|e| e.to_string())?;
    if w.max(h) <= MAX_SIDE {
        return Ok(data);
    }
    let img = image::load_from_memory(&data).map_err(|e| e.to_string())?;
    let img = img.resize(MAX_SIDE, MAX_SIDE, image::imageops::FilterType::Lanczos3);
    let mut out = Vec::new();
    img.write_to(&mut Cursor::new(&mut out), image::ImageFormat::Png)
        .map_err(|e| e.to_string())?;
    Ok(out)
}

enum Fail {
    /// Not on the server (or not a picture): skip this file.
    File(String),
    /// The network: counts toward stopping.
    Net(String),
    /// Stop now (rate limit).
    Stop(String),
}

fn download(ag: &ureq::Agent, k: Kind, file: &str) -> Result<Vec<u8>, Fail> {
    let url = format!("{RAW}/{}/{}.png", k.dir(), enc(file));
    let r = match ag.get(&url).call() {
        Ok(r) => r,
        Err(ureq::Error::Status(404, _)) => return Err(Fail::File("not on the server".into())),
        Err(ureq::Error::Status(c @ (403 | 429), _)) => {
            return Err(Fail::Stop(format!("the server refused more downloads (HTTP {c})")))
        }
        Err(e) => return Err(Fail::Net(e.to_string())),
    };
    let mut v = Vec::new();
    r.into_reader()
        .take(32 << 20)
        .read_to_end(&mut v)
        .map_err(|e| Fail::Net(e.to_string()))?;
    shrink(v).map_err(Fail::File)
}

/// Writes `data` to `path` through a temporary file.
fn write_file(path: &Path, data: &[u8]) -> std::io::Result<()> {
    if let Some(d) = path.parent() {
        fs::create_dir_all(d)?;
    }
    let tmp = path.with_extension("png.tmp");
    fs::write(&tmp, data)?;
    fs::rename(&tmp, path)
}

#[derive(Default)]
pub struct KindStats {
    /// In the target already.
    pub have: usize,
    /// Copied from the local cache.
    pub cached: usize,
    pub downloaded: usize,
    /// Sets with no matching file.
    pub missing: Vec<String>,
    pub errors: Vec<String>,
}

#[derive(Default)]
pub struct ArtStats {
    pub kinds: Vec<(Kind, KindStats)>,
    /// The folder each kind went into.
    pub folders: Vec<(Kind, PathBuf)>,
    /// Why the run ended early.
    pub stopped: Option<String>,
    pub secs: f64,
}

/// Gets the art of `sets` into the art folders.
pub fn fetch(
    list: &RomList,
    sets: &[String],
    kinds: &[Kind],
    target: &Path,
    dirs: &ArtDirs,
    p: &dyn Progress,
) -> Result<ArtStats, String> {
    let t0 = Instant::now();
    let mut st = ArtStats {
        kinds: kinds.iter().map(|k| (*k, KindStats::default())).collect(),
        folders: kinds
            .iter()
            .map(|k| (*k, dirs.dir(Some(target), *k).unwrap_or_default()))
            .collect(),
        ..Default::default()
    };
    if sets.is_empty() || kinds.is_empty() {
        return Ok(st);
    }
    let by_name: HashMap<String, &Game> = list
        .games
        .iter()
        .map(|g| (g.name.to_lowercase(), g))
        .collect();
    let games: Vec<&Game> = sets
        .iter()
        .filter_map(|s| by_name.get(&s.to_lowercase()).copied())
        .collect();
    // The index only for the kinds some set still lacks.
    let need: Vec<Kind> = kinds
        .iter()
        .copied()
        .filter(|k| games.iter().any(|g| !target_file(dirs, target, *k, &g.name).is_file()))
        .collect();
    let idx = if need.is_empty() {
        Index {
            matchers: HashMap::new(),
        }
    } else {
        load_index(&need, p)?
    };
    let ag = agent();
    let mut fails = 0;
    p.begin("artwork", (games.len() * kinds.len()) as u64, false);
    'all: for g in &games {
        p.item(&g.name);
        let parent = (!g.parent.is_empty())
            .then(|| by_name.get(&g.parent.to_lowercase()).copied())
            .flatten();
        for (k, ks) in st.kinds.iter_mut() {
            if p.cancelled() {
                st.stopped = Some("stopped".into());
                break 'all;
            }
            p.inc(1);
            let dest = target_file(dirs, target, *k, &g.name);
            if dest.is_file() {
                ks.have += 1;
                continue;
            }
            let Some(file) = idx.matchers.get(k).and_then(|m| m.find(g, parent)) else {
                ks.missing.push(g.name.clone());
                continue;
            };
            let cached = cache_folder(*k).join(format!("{file}.png"));
            let data = if cached.is_file() {
                match fs::read(&cached) {
                    Ok(d) => {
                        ks.cached += 1;
                        d
                    }
                    Err(e) => {
                        ks.errors.push(format!("{}: {}: {e}", g.name, cached.display()));
                        continue;
                    }
                }
            } else {
                match download(&ag, *k, &file) {
                    Ok(d) => {
                        fails = 0;
                        if let Err(e) = write_file(&cached, &d) {
                            p.warn(format!("cannot cache {}: {e}", cached.display()));
                        }
                        ks.downloaded += 1;
                        d
                    }
                    Err(Fail::File(e)) => {
                        ks.errors.push(format!("{} ({file}): {e}", g.name));
                        continue;
                    }
                    Err(Fail::Net(e)) => {
                        ks.errors.push(format!("{} ({file}): {e}", g.name));
                        fails += 1;
                        if fails >= MAX_FAILS {
                            st.stopped = Some(format!("stopped after {MAX_FAILS} network errors in a row: {e}"));
                            break 'all;
                        }
                        continue;
                    }
                    Err(Fail::Stop(e)) => {
                        st.stopped = Some(e);
                        break 'all;
                    }
                }
            };
            if let Err(e) = write_file(&dest, &data) {
                ks.errors.push(format!("{}: {}: {e}", g.name, dest.display()));
            }
        }
    }
    p.end();
    st.secs = t0.elapsed().as_secs_f64();
    Ok(st)
}

/// One line: what each kind got.
pub fn summary(st: &ArtStats) -> String {
    let mut parts = Vec::new();
    for (k, s) in &st.kinds {
        parts.push(format!(
            "{} {} ({} downloaded, {} from the cache, {} there already), {} not found{}",
            k.label(),
            s.have + s.cached + s.downloaded,
            s.downloaded,
            s.cached,
            s.have,
            s.missing.len(),
            if s.errors.is_empty() {
                String::new()
            } else {
                format!(", {} errors", s.errors.len())
            }
        ));
    }
    let mut s = format!("Artwork: {}", parts.join("; "));
    if let Some(why) = &st.stopped {
        let _ = write!(s, " ({why})");
    }
    s
}

/// The report section: the summary and the sets without art.
pub fn report(st: &ArtStats) -> String {
    let mut r = String::new();
    let _ = writeln!(r, "\n{}", summary(st));
    for (k, d) in &st.folders {
        let _ = writeln!(r, "{} folder: {}", k.label(), d.display());
    }
    for (k, s) in &st.kinds {
        if !s.missing.is_empty() {
            let _ = writeln!(r, "[no {} found] {}", k.label(), s.missing.len());
            for l in &s.missing {
                let _ = writeln!(r, "  {l}");
            }
        }
        if !s.errors.is_empty() {
            let _ = writeln!(r, "[{} errors] {}", k.label(), s.errors.len());
            for l in &s.errors {
                let _ = writeln!(r, "  {l}");
            }
        }
    }
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    fn game(name: &str, title: &str, parent: &str) -> Game {
        serde_json::from_value(serde_json::json!({
            "name": name, "title": title, "parent": parent, "roms": []
        }))
        .unwrap()
    }

    #[test]
    fn names_and_lookup() {
        assert_eq!(file_name("A/B: C?"), "A_B_ C_");
        let m = Matcher::new(&[
            "Gunbird (Japan)".into(),
            "Gunbird (World)".into(),
            "Strikers 1945 (US)".into(),
            "Sengoku Ace (Japan, set 1)".into(),
        ]);
        let p = game("gunbird", "Gunbird (World)", "");
        assert_eq!(m.find(&p, None).as_deref(), Some("Gunbird (World)"));
        let c = game("gunbirdk", "Gunbird (Korea)", "gunbird");
        assert_eq!(m.find(&c, Some(&p)).as_deref(), Some("Gunbird (World)"));
        let s = game("s1945j", "Strikers 1945 (Japan)", "");
        assert_eq!(m.find(&s, None).as_deref(), Some("Strikers 1945 (US)"));
        let x = game("sngkace", "Sengoku Ace (Japan, set 2)", "");
        assert_eq!(m.find(&x, None).as_deref(), Some("Sengoku Ace (Japan, set 1)"));
        assert_eq!(enc("A b&(1)"), "A%20b%26%281%29");
    }
}
