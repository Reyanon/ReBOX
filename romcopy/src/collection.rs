// This file is part of ReBOX. GPL-3.0-or-later.
//
// Collections: the ticked sets saved under a name (a small JSON file the user picks), with the folders and
// options they were copied with, to open again or share. Opening one never copies anything by itself.

use serde::{Deserialize, Serialize};
use std::fs;
use std::path::{Path, PathBuf};

/// The file extension of a collection.
pub const EXT: &str = "rbxcol";
/// The recent collections kept in the settings.
pub const RECENT: usize = 8;
/// The largest collection read (a list of set names: far below this).
const MAX_BYTES: u64 = 4 << 20;

/// The folders and options of a collection.
#[derive(Serialize, Deserialize, Clone, Default, PartialEq, Debug)]
pub struct Setup {
    #[serde(default)]
    pub sources: Vec<PathBuf>,
    #[serde(default)]
    pub target: Option<PathBuf>,
    #[serde(default)]
    pub snap_dir: Option<PathBuf>,
    #[serde(default)]
    pub boxart_dir: Option<PathBuf>,
    #[serde(default)]
    pub marquee_dir: Option<PathBuf>,
    #[serde(default)]
    pub art_snap: bool,
    #[serde(default)]
    pub art_boxart: bool,
    #[serde(default)]
    pub art_marquee: bool,
    #[serde(default)]
    pub art_off: bool,
    #[serde(default)]
    pub no_clones: bool,
    #[serde(default)]
    pub partial: bool,
    #[serde(default)]
    pub verify: bool,
    #[serde(default)]
    pub format: crate::engine::Format,
}

#[derive(Serialize, Deserialize)]
struct File {
    /// The format version.
    rebox_collection: u32,
    sets: Vec<String>,
    /// (collections from before the folders were saved have none)
    #[serde(default)]
    setup: Option<Setup>,
}

/// A collection read: its sets and, when saved with them, its folders and options.
pub struct Collection {
    pub sets: Vec<String>,
    pub setup: Option<Setup>,
}

/// The name of a collection file, without folder and extension.
pub fn name(p: &Path) -> String {
    p.file_stem().map(|s| s.to_string_lossy().to_string()).unwrap_or_default()
}

/// Reads a collection: its set names (only names that can be ROM sets: letters, digits, "_", up to 32) and its
/// folders and options (up to 64 sources).
pub fn read(p: &Path) -> Result<Collection, String> {
    let what = |e: String| format!("Collection {}: {e}", p.display());
    let len = fs::metadata(p).map_err(|e| what(e.to_string()))?.len();
    if len > MAX_BYTES {
        return Err(what("too large for a collection".into()));
    }
    let d = fs::read(p).map_err(|e| what(e.to_string()))?;
    let f: File = serde_json::from_slice(&d).map_err(|e| what(format!("not a collection ({e})")))?;
    if f.rebox_collection != 1 {
        return Err(what(format!("format {} is newer than this tool", f.rebox_collection)));
    }
    let sets = f
        .sets
        .into_iter()
        .filter(|s| !s.is_empty() && s.len() <= 32 && s.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_'))
        .collect();
    let setup = f.setup.map(|mut s| {
        s.sources.truncate(64);
        s
    });
    Ok(Collection { sets, setup })
}

/// Writes a collection (through a temporary file, so a failed write keeps the old one).
pub fn write(p: &Path, sets: &[String], setup: &Setup) -> Result<(), String> {
    let f = File { rebox_collection: 1, sets: sets.to_vec(), setup: Some(setup.clone()) };
    let s = serde_json::to_string_pretty(&f).map_err(|e| e.to_string())?;
    let tmp = p.with_extension(format!("{EXT}.tmp"));
    fs::write(&tmp, s).map_err(|e| format!("Cannot save {}: {e}", p.display()))?;
    fs::rename(&tmp, p).map_err(|e| {
        let _ = fs::remove_file(&tmp);
        format!("Cannot save {}: {e}", p.display())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn write_read() {
        let d = std::env::temp_dir().join(format!("rbxcol_test_{}", std::process::id()));
        fs::create_dir_all(&d).unwrap();
        let p = d.join("mine.rbxcol");
        let su = Setup { sources: vec![PathBuf::from("D:/mame/roms")], target: Some(PathBuf::from("F:/data/rebox/roms")), art_snap: true, verify: true, ..Default::default() };
        write(&p, &["kof98".into(), "sf2".into()], &su).unwrap();
        let c = read(&p).unwrap();
        assert_eq!(c.sets, vec!["kof98".to_string(), "sf2".to_string()]);
        assert_eq!(c.setup, Some(su));
        assert_eq!(name(&p), "mine");
        fs::write(&p, r#"{"rebox_collection":1,"sets":["ok_1","../x","a b",""]}"#).unwrap();
        let c = read(&p).unwrap();
        assert_eq!(c.sets, vec!["ok_1".to_string()]);
        assert!(c.setup.is_none());
        fs::write(&p, "not json").unwrap();
        assert!(read(&p).is_err());
        let _ = fs::remove_file(&p);
        let _ = fs::remove_dir(&d);
    }
}
