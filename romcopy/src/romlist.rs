// This file is part of ReBOX. GPL-3.0-or-later.
//
// The ROM list of a ReBOX release (rebox_romlist.json): fetched from the latest
// GitHub release when it is newer than the cached copy.

use serde::Deserialize;
use std::fs;
use std::path::{Path, PathBuf};
use std::time::Duration;

const REPO: &str = "Reyanon/ReBOX";
const ASSET: &str = "rebox_romlist.json";
const UA: &str = "rebox-romcopy";

#[derive(Deserialize)]
pub struct RomList {
    pub format: u32,
    pub version: String,
    pub games: Vec<Game>,
}

#[derive(Deserialize, Clone)]
#[allow(dead_code)]
pub struct Game {
    pub name: String,
    #[serde(default)]
    pub parent: String,
    #[serde(default)]
    pub bios: String,
    #[serde(default)]
    pub title: String,
    #[serde(default)]
    pub year: String,
    #[serde(default)]
    pub maker: String,
    /// The ReBOX board ("Taito B System"; lists before 12-02 have none).
    #[serde(default)]
    pub board: String,
    /// The Vita app's list tab ("SNK"; lists before 1.1.0 of this tool have none).
    #[serde(default)]
    pub tab: String,
    /// The genre of the Vita app's list ("Shooter", "Fighter"; from catver.ini; lists before 1.1.4 have none).
    #[serde(default)]
    pub genre: String,
    /// The rating in half stars, 1 to 10 (bestgames.ini's ten bands; 0: none, and lists before 1.1.4).
    #[serde(default)]
    pub rating: u8,
    pub roms: Vec<Rom>,
}

impl Game {
    /// The system the set is shown under: its tab, else its manufacturer.
    pub fn group(&self) -> &str {
        if !self.tab.is_empty() {
            &self.tab
        } else if !self.maker.is_empty() {
            &self.maker
        } else {
            "Others"
        }
    }

    /// The sum of the ROM sizes.
    pub fn bytes(&self) -> u64 {
        self.roms.iter().map(|r| r.size).sum()
    }
}

#[derive(Deserialize, Clone)]
pub struct Rom {
    pub name: String,
    pub size: u64,
    pub crc: String,
}

impl Rom {
    pub fn key(&self) -> Option<(u32, u64)> {
        u32::from_str_radix(&self.crc, 16)
            .ok()
            .map(|c| (c, self.size))
    }
}

#[derive(Deserialize)]
struct Release {
    tag_name: String,
    #[serde(default)]
    draft: bool,
    #[serde(default)]
    prerelease: bool,
    #[serde(default)]
    html_url: String,
    #[serde(default)]
    assets: Vec<Asset>,
}

#[derive(Deserialize)]
struct Asset {
    name: String,
    browser_download_url: String,
    /// (A list replaced in the same release is fetched again.)
    #[serde(default)]
    updated_at: String,
}

pub fn cache_dir() -> PathBuf {
    dirs::cache_dir()
        .unwrap_or_else(std::env::temp_dir)
        .join("rebox-romcopy")
}

fn parse(path: &Path) -> Result<RomList, String> {
    let data = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let list: RomList =
        serde_json::from_slice(&data).map_err(|e| format!("{}: {e}", path.display()))?;
    if list.format != 1 {
        return Err(format!(
            "{}: list format {} is newer than this tool understands; update rebox-romcopy",
            path.display(),
            list.format
        ));
    }
    Ok(list)
}

fn version_tuple(s: &str) -> Vec<u64> {
    s.trim_start_matches('v')
        .split(|c: char| !c.is_ascii_digit())
        .filter(|p| !p.is_empty())
        .map(|p| p.parse().unwrap_or(0))
        .collect()
}

fn agent() -> ureq::Agent {
    ureq::AgentBuilder::new()
        .timeout_connect(Duration::from_secs(10))
        .timeout_read(Duration::from_secs(60))
        .user_agent(UA)
        .build()
}

/// A loaded list and what to tell the user about it.
pub struct Loaded {
    pub list: RomList,
    /// Where the list came from ("ReBOX v0.19.1 (cached)", the offline notice ...).
    pub note: String,
    /// True when GitHub could not be reached and the cached list is used.
    pub offline: bool,
    /// A newer rebox-romcopy release.
    pub newer: Option<Newer>,
}

/// A rebox-romcopy release newer than this program.
#[derive(Clone)]
pub struct Newer {
    pub tag: String,
    /// The release page.
    pub url: String,
    /// The files of the release: (name, download URL).
    pub assets: Vec<(String, String)>,
}

/// The newest rebox-romcopy release, when it is newer than this program.
fn newest_tool(releases: &[Release]) -> Option<Newer> {
    let mine = version_tuple(env!("CARGO_PKG_VERSION"));
    releases
        .iter()
        .filter(|r| !r.draft && !r.prerelease && r.tag_name.starts_with("romcopy-v"))
        .max_by(|a, b| {
            version_tuple(&a.tag_name["romcopy-".len()..])
                .cmp(&version_tuple(&b.tag_name["romcopy-".len()..]))
        })
        .filter(|r| version_tuple(&r.tag_name["romcopy-".len()..]) > mine)
        .map(|r| Newer {
            tag: r.tag_name.clone(),
            url: r.html_url.clone(),
            assets: r
                .assets
                .iter()
                .map(|a| (a.name.clone(), a.browser_download_url.clone()))
                .collect(),
        })
}

fn releases(ag: &ureq::Agent) -> Result<Vec<Release>, String> {
    let url = format!("https://api.github.com/repos/{REPO}/releases?per_page=40");
    ag.get(&url)
        .set("Accept", "application/vnd.github+json")
        .call()
        .map_err(|e| e.to_string())?
        .into_json()
        .map_err(|e| e.to_string())
}

/// Asks GitHub for a newer rebox-romcopy (the "Check for updates" button).
pub fn check_tool() -> Result<Option<Newer>, String> {
    Ok(newest_tool(&releases(&agent())?))
}

/// Loads the ROM list: `local` if given, else the latest release's list (cached).
pub fn load(local: Option<&Path>, offline: bool) -> Result<Loaded, String> {
    if let Some(p) = local {
        let list = parse(p)?;
        let note = format!("ReBOX {} list from {}", list.version, p.display());
        return Ok(Loaded {
            list,
            note,
            offline: false,
            newer: None,
        });
    }
    let dir = cache_dir();
    let cached = dir.join(ASSET);
    let tag_file = dir.join("romlist_tag.txt");
    let cached_tag = fs::read_to_string(&tag_file)
        .unwrap_or_default()
        .trim()
        .to_string();

    let fallback = |why: String, newer: Option<Newer>| -> Result<Loaded, String> {
        if cached.exists() {
            let list = parse(&cached)?;
            let note = format!(
                "Offline ({why}): using the cached ROM list of ReBOX {}.",
                list.version
            );
            Ok(Loaded {
                list,
                note,
                offline: true,
                newer,
            })
        } else {
            Err(format!(
                "cannot reach GitHub ({why}) and no ROM list is cached yet: connect once, or open a {ASSET} downloaded from a ReBOX release (--romlist on the command line)"
            ))
        }
    };
    if offline {
        return fallback("--offline".into(), None);
    }

    let ag = agent();
    let releases = match releases(&ag) {
        Ok(v) => v,
        Err(e) => return fallback(e, None),
    };

    // A newer rebox-romcopy release is a notice; the window offers to update.
    let newer = newest_tool(&releases);

    // The ReBOX releases come newest first; the first one carrying the list wins.
    let rel = releases.iter().find(|r| {
        !r.draft
            && !r.prerelease
            && !r.tag_name.starts_with("romcopy-")
            && r.assets.iter().any(|a| a.name == ASSET)
    });
    let Some(rel) = rel else {
        return fallback(format!("no release has {ASSET}"), newer);
    };
    let asset = rel.assets.iter().find(|a| a.name == ASSET).unwrap();
    let key = format!("{} {}", rel.tag_name, asset.updated_at);
    if (key == cached_tag || rel.tag_name == cached_tag && asset.updated_at.is_empty())
        && cached.exists()
    {
        let list = parse(&cached)?;
        let note = format!("ReBOX {} (latest release, cached)", rel.tag_name);
        return Ok(Loaded {
            list,
            note,
            offline: false,
            newer,
        });
    }
    let body = match ag.get(&asset.browser_download_url).call() {
        Ok(r) => {
            let mut v = Vec::new();
            if let Err(e) = std::io::Read::read_to_end(&mut r.into_reader(), &mut v) {
                return fallback(e.to_string(), newer);
            }
            v
        }
        Err(e) => return fallback(e.to_string(), newer),
    };
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let tmp = dir.join(format!("{ASSET}.tmp"));
    fs::write(&tmp, &body).map_err(|e| format!("{}: {e}", tmp.display()))?;
    // Check it parses before it replaces the cached list.
    let list = parse(&tmp)?;
    fs::rename(&tmp, &cached).map_err(|e| format!("{}: {e}", cached.display()))?;
    let _ = fs::write(&tag_file, &key);
    let note = format!("ReBOX {} (latest release, downloaded)", rel.tag_name);
    Ok(Loaded {
        list,
        note,
        offline: false,
        newer,
    })
}

impl RomList {
    /// The systems and their sets (indices into `games`), by name with "Others" last.
    pub fn groups(&self) -> Vec<(String, Vec<usize>)> {
        let mut m: std::collections::HashMap<&str, Vec<usize>> = Default::default();
        for (i, g) in self.games.iter().enumerate() {
            m.entry(g.group()).or_default().push(i);
        }
        let mut v: Vec<(String, Vec<usize>)> =
            m.into_iter().map(|(k, v)| (k.to_string(), v)).collect();
        v.sort_by_key(|(k, _)| (k == "Others", k.to_lowercase()));
        v
    }
}

/// The sets a ReBOX release added: the latest list's sets missing from the
/// newest older release whose list differs.
pub struct NewSets {
    /// The release that added them ("v1.1.5").
    pub added_in: String,
    pub names: std::collections::HashSet<String>,
}

#[derive(Deserialize)]
struct NamesOnly {
    games: Vec<NameOnly>,
}
#[derive(Deserialize)]
struct NameOnly {
    name: String,
}

fn names_of(path: &Path) -> Option<std::collections::HashSet<String>> {
    let data = fs::read(path).ok()?;
    let l: NamesOnly = serde_json::from_slice(&data).ok()?;
    Some(l.games.into_iter().map(|g| g.name).collect())
}

/// Compares the list of `version` (its set names `cur`) with the older ReBOX
/// releases' lists, newest first (each kept in the cache once downloaded; at
/// most six looked at). Offline: the cached older lists only.
pub fn new_sets(
    version: &str,
    cur: &std::collections::HashSet<String>,
    offline: bool,
) -> Option<NewSets> {
    let mine = version_tuple(version);
    let dir = cache_dir();
    // (tag, download url) of the older releases, newest first
    let mut older: Vec<(String, Option<String>)> = Vec::new();
    let online = if offline { None } else { releases(&agent()).ok() };
    if let Some(rels) = &online {
        for r in rels {
            if r.draft || r.prerelease || r.tag_name.starts_with("romcopy-") {
                continue;
            }
            if let Some(a) = r.assets.iter().find(|a| a.name == ASSET) {
                if version_tuple(&r.tag_name) < mine {
                    older.push((r.tag_name.clone(), Some(a.browser_download_url.clone())));
                }
            }
        }
    } else if let Ok(rd) = fs::read_dir(&dir) {
        for e in rd.flatten() {
            let n = e.file_name().to_string_lossy().to_string();
            if let Some(tag) = n.strip_prefix("romlist_").and_then(|t| t.strip_suffix(".json")) {
                if tag.starts_with('v') && version_tuple(tag) < mine {
                    older.push((tag.to_string(), None));
                }
            }
        }
    }
    older.sort_by(|a, b| version_tuple(&b.0).cmp(&version_tuple(&a.0)));
    let mut added_in = version.to_string();
    for (tag, url) in older.into_iter().take(6) {
        let path = dir.join(format!("romlist_{tag}.json"));
        if !path.exists() {
            let url = url?;
            let r = agent().get(&url).call().ok()?;
            let mut v = Vec::new();
            std::io::Read::read_to_end(&mut r.into_reader(), &mut v).ok()?;
            fs::create_dir_all(&dir).ok()?;
            let tmp = dir.join(format!("romlist_{tag}.json.tmp"));
            fs::write(&tmp, &v).ok()?;
            names_of(&tmp)?;
            fs::rename(&tmp, &path).ok()?;
        }
        let old = names_of(&path)?;
        let names: std::collections::HashSet<String> = cur.difference(&old).cloned().collect();
        if !names.is_empty() {
            return Some(NewSets { added_in, names });
        }
        added_in = tag;
    }
    None
}
