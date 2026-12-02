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
    pub roms: Vec<Rom>,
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

fn cache_dir() -> PathBuf {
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
    /// A newer rebox-romcopy release: (tag, page URL).
    pub newer: Option<(String, String)>,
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

    let fallback = |why: String, newer: Option<(String, String)>| -> Result<Loaded, String> {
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
    let url = format!("https://api.github.com/repos/{REPO}/releases?per_page=40");
    let releases: Vec<Release> = match ag
        .get(&url)
        .set("Accept", "application/vnd.github+json")
        .call()
    {
        Ok(r) => match r.into_json() {
            Ok(v) => v,
            Err(e) => return fallback(e.to_string(), None),
        },
        Err(e) => return fallback(e.to_string(), None),
    };

    // A newer rebox-romcopy release is only a notice.
    let mine = version_tuple(env!("CARGO_PKG_VERSION"));
    let newer = releases
        .iter()
        .filter(|r| !r.draft && !r.prerelease && r.tag_name.starts_with("romcopy-v"))
        .max_by(|a, b| {
            version_tuple(&a.tag_name["romcopy-".len()..])
                .cmp(&version_tuple(&b.tag_name["romcopy-".len()..]))
        })
        .filter(|r| version_tuple(&r.tag_name["romcopy-".len()..]) > mine)
        .map(|r| (r.tag_name.clone(), r.html_url.clone()));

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
